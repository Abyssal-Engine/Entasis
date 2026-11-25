package destruction

import math "entasis:math"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:slice"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

// ingestion admits live cooked hull references, not arbitrary raw topology.
// cooking owns topology correctness. finiteness is checked once here because
// caller-owned prepared data can have changed since cooking. do not recheck
// this data in damage or adjacency traversal. it is immutable after admission
asset_validate_shape_slots :: proc "contextless" (slots: []^cooking.Cooked_Hull) -> Asset_Status
{
	for slot: int = 0; slot < len(slots); slot += 1
	{
		cooked: ^cooking.Cooked_Hull = slots[slot];
		if cooking.cooked_hull_validate(cooked) != .Ok ||
			simulation.constraint_vector3_finite(cooked.center) == .Missing
		{
			return .Invalid_Shape;
		}
		hull: ^simulation.Convex_Hull = &cooked.hull;
		point_bundles: int = (int(hull.point_count) + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT;
		face_bundles: int = (int(hull.face_start_indices.length) + wide.PRODUCTION_LANE_COUNT - 1) / wide.PRODUCTION_LANE_COUNT;
		if int(hull.points.length) != point_bundles || int(hull.bounding_planes.length) != face_bundles
		{
			return .Invalid_Shape;
		}
		for point: int = 0; point < point_bundles * wide.PRODUCTION_LANE_COUNT; point += 1
		{
			if simulation.constraint_vector3_finite(simulation.convex_hull_get_point(hull, point)) == .Missing
			{
				return .Invalid_Shape;
			}
		}
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			normal: math.Vector3;
			offset: f32;
			normal, offset = simulation.convex_hull_get_face_plane(hull, face);
			if simulation.constraint_unit_vector3(normal) == .Missing || simulation.constraint_finite(offset) == .Missing
			{
				return .Invalid_Shape;
			}
		}
	}
	return .Ok;
}

// offsets are scratch until publication: bit 0 = covered, bit 1 = has child.
// parent-before-child order makes exact path coverage linear and nonrecursive.
// this is hierarchy coverage, not an expensive spatial overlap/mass proof
asset_validate_chunks :: proc "contextless" (asset: ^Asset) -> Asset_Status
{
	asset.support_chunk_count = 0;
	for index: int = 0; index < len(asset.chunks); index += 1
	{
		chunk: Chunk = asset.chunks[index];
		if simulation.constraint_positive_finite(chunk.mass) == .Missing ||
			simulation.constraint_vector3_finite(chunk.local_pose.position) == .Missing ||
			simulation.constraint_unit_quaternion(chunk.local_pose.orientation) == .Missing ||
			chunk.shape_slot < 0 || int(chunk.shape_slot) >= len(asset.shape_slots) ||
			(chunk.support != .None && chunk.support != .Support) ||
			(chunk.anchor != .Free && chunk.anchor != .World)
		{
			return .Invalid_Chunk;
		}
		if physics.material_validate(chunk.material) != .Ok
		{
			return .Invalid_Material;
		}
		if chunk.parent < CHUNK_ID_NONE || int(chunk.parent) >= index
		{
			return .Invalid_Hierarchy;
		}
		coverage: i32 = 0;
		if chunk.parent != CHUNK_ID_NONE
		{
			coverage = asset.adjacency_offsets[int(chunk.parent)] & 1;
			asset.adjacency_offsets[int(chunk.parent)] |= 2;
		}
		if chunk.support == .Support
		{
			if coverage != 0
			{
				return .Invalid_Hierarchy;
			}
			coverage = 1;
			asset.support_chunk_count += 1;
		}
		else if chunk.anchor != .Free
		{
			return .Invalid_Hierarchy;
		}
		asset.adjacency_offsets[index] = coverage;
	}
	for index: int = 0; index < len(asset.chunks); index += 1
	{
		if asset.adjacency_offsets[index] == 0
		{
			// a leaf without coverage. uncovered interior nodes have bit 1 set
			return .Invalid_Hierarchy;
		}
	}
	return .Ok;
}

asset_neighbor_order :: proc (a, b: Adjacency_Entry) -> slice.Ordering
{
	if a.neighbor < b.neighbor
	{
		return .Less;
	}
	if a.neighbor > b.neighbor
	{
		return .Greater;
	}
	return .Equal;
}

// build once into private output. degree counts become prefix starts, then
// insertion cursors, then are shifted back to immutable CSR offsets. existing
// slice smoothsort uses bounded stack scratch, not heap or another graph copy
asset_build_adjacency :: proc (asset: ^Asset) -> Asset_Status
{
	for index: int = 0; index < len(asset.adjacency_offsets); index += 1
	{
		asset.adjacency_offsets[index] = 0;
	}
	for index: int = 0; index < len(asset.bonds); index += 1
	{
		bond: ^Bond = &asset.bonds[index];
		if bond.a < 0 || int(bond.a) >= len(asset.chunks) ||
			bond.b < 0 || int(bond.b) >= len(asset.chunks) || bond.a == bond.b ||
			simulation.constraint_positive_finite(bond.area) == .Missing ||
			simulation.constraint_positive_finite(bond.strength) == .Missing ||
			simulation.constraint_vector3_finite(bond.centroid) == .Missing ||
			simulation.constraint_vector3_finite(bond.normal) == .Missing
		{
			return .Invalid_Bond;
		}
		if asset.chunks[int(bond.a)].support != .Support || asset.chunks[int(bond.b)].support != .Support
		{
			return .Invalid_Bond;
		}
		x: f64 = f64(bond.normal.x);
		y: f64 = f64(bond.normal.y);
		z: f64 = f64(bond.normal.z);
		length_squared: f64 = x * x + y * y + z * z;
		if length_squared == 0
		{
			return .Invalid_Bond;
		}
		scale: f64 = 1 / core_math.sqrt(length_squared);
		if bond.a > bond.b
		{
			bond.a, bond.b = bond.b, bond.a;
			scale = -scale;
		}
		bond.normal = {f32(x * scale), f32(y * scale), f32(z * scale)};
		asset.adjacency_offsets[int(bond.a) + 1] += 1;
		asset.adjacency_offsets[int(bond.b) + 1] += 1;
	}
	for index: int = 1; index < len(asset.adjacency_offsets); index += 1
	{
		asset.adjacency_offsets[index] += asset.adjacency_offsets[index - 1];
	}
	for index: int = 0; index < len(asset.bonds); index += 1
	{
		bond: Bond = asset.bonds[index];
		asset.adjacency[int(asset.adjacency_offsets[int(bond.a)])] = {neighbor=bond.b, bond=Bond_ID(index)};
		asset.adjacency[int(asset.adjacency_offsets[int(bond.b)])] = {neighbor=bond.a, bond=Bond_ID(index)};
		asset.adjacency_offsets[int(bond.a)] += 1;
		asset.adjacency_offsets[int(bond.b)] += 1;
	}
	for index: int = len(asset.chunks); index > 0; index -= 1
	{
		asset.adjacency_offsets[index] = asset.adjacency_offsets[index - 1];
	}
	asset.adjacency_offsets[0] = 0;
	for index: int = 0; index < len(asset.chunks); index += 1
	{
		neighbors: []Adjacency_Entry = asset_neighbors(asset, Chunk_ID(index));
		slice.sort_by_cmp(neighbors, asset_neighbor_order);
		for edge: int = 1; edge < len(neighbors); edge += 1
		{
			if neighbors[edge - 1].neighbor == neighbors[edge].neighbor
			{
				return .Duplicate_Bond;
			}
		}
	}
	return .Ok;
}
