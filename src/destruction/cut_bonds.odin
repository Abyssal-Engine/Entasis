// bounded convex planar interfaces in the immutable asset frame
package destruction

import "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"

Cut_Bonds_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_Source,
	Invalid_Plane,
	Invalid_Interface,
	Nonplanar_Interface,
	Nonconvex_Interface,
	Ambiguous_Cut,
	Sliver,
	Narrowing_Failure,
	Capacity_Missing,
}

// one convex ring per Bond_ID, either winding, without a repeated closing point
// vertices are authored geometry, never reconstructed from a bond centroid
Bond_Interface :: struct
{
	vertices: []physics.Vector3,
	// retained through revision copies so unrelated cuts can transfer the ring
	numerics: Cut_Bond_Numerics,
}

Cut_Bonds_Layout :: struct
{
	edits, bonds, interfaces, vertices, chunk_backs: int,
	clip_vertices, cap_words: int,
}

Cut_Bonds_Workspace :: struct
{
	edits: []Asset_Bond_Edit,
	bonds: []Bond,
	interfaces: []Bond_Interface,
	vertices: []physics.Vector3,
	chunk_backs: []Chunk_ID,
}

Cut_Bonds_Result :: struct
{
	edits: []Asset_Bond_Edit,
	cohesive_bonds: []Bond,
	// complete next revision Bond_ID order, including unchanged interfaces
	interfaces: []Bond_Interface,
}

// conservative admission independent of which chunks actually split. each
// convex clipped half has at most n + 1 vertices. no storage is allocated
cut_bonds_storage_layout :: proc "contextless" (
	asset: ^Asset, interfaces: []Bond_Interface,
) -> (Cut_Bonds_Layout, Cut_Bonds_Status)
{
	if asset == nil || asset.state != .Ready
	{
		return {}, .Invalid_Source;
	}
	if len(interfaces) != len(asset.bonds)
	{
		return {}, .Invalid_Interface;
	}
	if len(asset.bonds) > max(int) / (2 * size_of(Bond)) || len(asset.chunks) > int(max(i32))
	{
		return {}, .Capacity_Missing;
	}
	layout: Cut_Bonds_Layout = {edits=len(asset.bonds), bonds=2 * len(asset.bonds),
		interfaces=2 * len(asset.bonds), chunk_backs=len(asset.chunks)};
	for interface in interfaces
	{
		count: int = len(interface.vertices);
		if count < 3
		{
			return {}, .Invalid_Interface;
		}
		if count > (max(int) / size_of(physics.Vector3) - layout.vertices) / 2 - 1
		{
			return {}, .Capacity_Missing;
		}
		layout.vertices += 2 * (count + 1);
	}
	return layout, .Ok;
}

// cuts are the sorted successful chunk cuts in exact asset_revision_create
// order. front IDs stay unchanged, backs append in this order. all input and
// workspace spans must be disjoint and stable until consumers finish. failure
// returns no views, may overwrite scratch and never mutates the source
//
// each edited bond only connects descendants of its original endpoints on the
// same side. coplanar affected interfaces are ambiguous and rejected. untouched
// bonds and polygons remain exact. use Conserve_By_Area during instance migration
// to preserve residual health. optional current health removes incident broken
// bonds instead of demanding cuts in their already disconnected neighbours
cut_bonds_prepare :: proc "contextless" (
	asset: ^Asset, plane: cooking.Convex_Clip_Plane, cuts: []Chunk_ID,
	interfaces: []Bond_Interface, workspace: Cut_Bonds_Workspace, bond_health: []f32 = nil,
) -> (Cut_Bonds_Result, Cut_Bonds_Status)
{
	layout: Cut_Bonds_Layout;
	status: Cut_Bonds_Status;
	layout, status = cut_bonds_storage_layout(asset, interfaces);
	if status != .Ok
	{
		return {}, status;
	}
	if len(bond_health) != 0 && len(bond_health) != len(asset.bonds)
	{
		return {}, .Invalid_Argument;
	}
	for health, id in bond_health
	{
		if !(health >= 0 && health <= asset.bonds[id].strength)
		{
			return {}, .Invalid_Argument;
		}
	}
	if len(cuts) > int(max(i32)) - len(asset.chunks) || len(workspace.edits) < layout.edits ||
		len(workspace.bonds) < layout.bonds || len(workspace.interfaces) < layout.interfaces ||
		len(workspace.vertices) < layout.vertices || len(workspace.chunk_backs) < layout.chunk_backs
	{
		return {}, .Capacity_Missing;
	}
	normal: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
	length: f64 = math.sqrt(cooking.convex_clip_dot64(normal, normal));
	if !(length > 0 && length <= math.F64_MAX) || !(abs(plane.offset) <= math.F64_MAX)
	{
		return {}, .Invalid_Plane;
	}
	normal /= length;
	offset: f64 = plane.offset / length;
	if !(abs(offset) <= math.F64_MAX)
	{
		return {}, .Invalid_Plane;
	}
	for &back in workspace.chunk_backs[:layout.chunk_backs]
	{
		back = CHUNK_ID_NONE;
	}
	for chunk, index in cuts
	{
		if chunk < 0 || int(chunk) >= len(asset.chunks) || (index > 0 && chunk <= cuts[index - 1])
		{
			return {}, .Invalid_Argument;
		}
		workspace.chunk_backs[int(chunk)] = Chunk_ID(len(asset.chunks) + index);
	}
	edit_count, bond_count, interface_count, vertex_count: int;
	for original, id in asset.bonds
	{
		a_back: Chunk_ID = workspace.chunk_backs[int(original.a)];
		b_back: Chunk_ID = workspace.chunk_backs[int(original.b)];
		if len(bond_health) > 0 && bond_health[id] == 0 &&
			(a_back != CHUNK_ID_NONE || b_back != CHUNK_ID_NONE)
		{
			// an empty edit removes this ancestor without constructing another
			// connection to its detached neighbour or consuming interface output
			workspace.edits[edit_count] = {bond=Bond_ID(id)};
			edit_count += 1;
			continue;
		}
		interface: Bond_Interface = interfaces[id];
		vertices: []physics.Vector3 = interface.vertices;
		unchanged := a_back == CHUNK_ID_NONE && b_back == CHUNK_ID_NONE;
		measure: Cut_Bond_Measure;
		// the partition producer already admitted its stored polygons. an
		// unrelated loose cut transfers those rings without remeasuring them
		// against the whole-plane limits. authored and affected rings still
		// take the original binary validation path
		if !unchanged || interface.numerics != .Partition
		{
			measure, status = cut_bond_measure(vertices, original.normal);
			if status != .Ok
			{
				return {}, status;
			}
			if abs(measure.area - f64(original.area)) > 64 * f64(math.F32_EPSILON) * measure.area
			{
				return {}, .Invalid_Interface;
			}
		}
		if unchanged
		{
			output: []physics.Vector3 = workspace.vertices[vertex_count:vertex_count + len(vertices)];
			for point, index in vertices
			{
				output[index] = point;
			}
			workspace.interfaces[interface_count] = {vertices=output, numerics=interface.numerics};
			interface_count += 1;
			vertex_count += len(vertices);
			continue;
		}
		origin_dot: [3]f64 = normal * measure.origin;
		local_offset: f64 = ((offset - origin_dot[0]) - origin_dot[1]) - origin_dot[2];
		tolerance: f64 = 8 * f64(math.F32_EPSILON) * measure.scale +
			16 * math.F64_EPSILON * (abs(offset) + abs(origin_dot[0]) + abs(origin_dot[1]) + abs(origin_dot[2]));
		if !(abs(local_offset) <= math.F64_MAX && tolerance <= math.F64_MAX)
		{
			return {}, .Invalid_Plane;
		}
		sides: u8;
		for point in vertices
		{
			distance: f64 = cut_bond_distance(point, measure.origin, normal, local_offset);
			if distance > tolerance
			{
				sides |= 1;
			}
			else if distance < -tolerance
			{
				sides |= 2;
			}
		}
		if sides == 0
		{
			return {}, .Ambiguous_Cut;
		}
		// a spanning interface proves both endpoint solids cross the plane. an
		// omitted endpoint cut would connect the two new sides through that solid
		if sides == 3 && (a_back == CHUNK_ID_NONE || b_back == CHUNK_ID_NONE)
		{
			return {}, .Ambiguous_Cut;
		}
		start: int = bond_count;
		areas: [2]f64;
		total_area: f64;
		for side_index: int = 0; side_index < 2; side_index += 1
		{
			if sides & (u8(1) << uint(side_index)) == 0
			{
				continue;
			}
			output: []physics.Vector3 = workspace.vertices[vertex_count:vertex_count + len(vertices) + 1];
			count: int = len(vertices);
			if sides == 3
			{
				side: cooking.Convex_Plane_Side = .Front;
				if side_index == 1
				{
					side = .Back;
				}
				count, status = cut_bond_half(vertices, output, measure, normal, local_offset, tolerance, side);
				if status != .Ok
				{
					return {}, status;
				}
			}
			else
			{
				for point, index in vertices
				{
					output[index] = point;
				}
			}
			output = output[:count];
			half: Cut_Bond_Measure;
			half, status = cut_bond_measure(output, original.normal);
			if status != .Ok
			{
				return {}, status;
			}
			if half.area > measure.area * (1 + 8 * f64(math.F32_EPSILON))
			{
				return {}, .Narrowing_Failure;
			}
			replacement: Bond = original;
			if side_index == 1
			{
				if a_back != CHUNK_ID_NONE
				{
					replacement.a = a_back;
				}
				if b_back != CHUNK_ID_NONE
				{
					replacement.b = b_back;
				}
			}
			replacement.centroid = {f32(half.centroid[0]), f32(half.centroid[1]), f32(half.centroid[2])};
			actual: [3]f64 = {f64(replacement.centroid.x), f64(replacement.centroid.y), f64(replacement.centroid.z)};
			for axis: int = 0; axis < 3; axis += 1
			{
				if !(abs(actual[axis] - half.centroid[axis]) <= 8 * f64(math.F32_EPSILON) * half.scale)
				{
					return {}, .Narrowing_Failure;
				}
			}
			areas[bond_count - start] = half.area;
			total_area += half.area;
			workspace.bonds[bond_count] = replacement;
			bond_count += 1;
			workspace.interfaces[interface_count] = {vertices=output};
			interface_count += 1;
			vertex_count += count;
		}
		if abs(total_area - measure.area) > 4 * tolerance * measure.scale +
			64 * math.F64_EPSILON * f64(len(vertices)) * measure.scale * measure.scale
		{
			return {}, .Narrowing_Failure;
		}
		// share rounding loss proportionally before narrowing. an arbitrary
		// last-child correction could consume a small descendant's whole area
		denominator: f64 = max(measure.area, total_area);
		remaining_area: f64 = f64(original.area);
		remaining_strength: f64 = f64(original.strength);
		for &replacement, index in workspace.bonds[start:bond_count]
		{
			replacement.area = revision_health_narrow(min(remaining_area, f64(original.area) * areas[index] / denominator));
			replacement.strength = revision_health_narrow(min(remaining_strength,
				f64(original.strength) * f64(replacement.area) / f64(original.area)));
			if !(replacement.area > 0 && replacement.strength > 0)
			{
				return {}, .Sliver;
			}
			remaining_area -= f64(replacement.area);
			remaining_strength -= f64(replacement.strength);
		}
		workspace.edits[edit_count] = {bond=Bond_ID(id), replacements=workspace.bonds[start:bond_count]};
		edit_count += 1;
	}
	return {edits=workspace.edits[:edit_count], interfaces=workspace.interfaces[:interface_count]}, .Ok;
}
