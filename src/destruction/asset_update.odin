// immutable compound revisions. geometry jobs and World registrations keep their owners
package destruction

import collections "entasis:collections"
import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"

import "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Asset_Update_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_Plane,
	Invalid_Source,
	Unsupported_Hierarchy,
	Stale,
	Invalid_Cut,
	Invalid_Bond_Map,
	Physical_Rejected,
	Capacity_Missing,
	Cleanup_Blocked,
}

// the source chunk index stays the front child ID. the back child is appended.
// explicit anchor assignments are required for a World-rooted source. Free
// sources cannot acquire an anchor. there is no guessed spatial anchor transfer
Asset_Chunk_Cut :: struct
{
	chunk: Chunk_ID,
	publication: Fracture_Publication,
	anchors: [2]Chunk_Anchor,
}

// sorted by original Bond_ID. every bond incident to a changed chunk needs one
// edit. empty replacements detach it. one-to-many replacements are allowed only
// between descendants of the same original endpoints, with no extra total area.
// centroids/normals/strengths are explicit author input, not automatic geometry
Asset_Bond_Edit :: struct
{
	bond: Bond_ID,
	replacements: []Bond,
}

// pointer-free operation identity. front retains source. back is the appended ID
Asset_Cut_Lineage :: struct
{
	source, back: Chunk_ID,
	sequence, plane_id: u64,
	source_depth: u32,
}

ASSET_BOND_PARENT_NONE :: Bond_ID(-1);

// outer planes split a chain of bonded outside leaves. the inside subtree
// contains only released leaves. each leaf names its actual recipe node
Asset_Member_Partition :: struct
{
	source: Chunk_ID,
	publications: []Fracture_Publication,
	sequence, plane_id: u64,
	geometry: Asset_Partition_Geometry,
	leaves: []i32,
	outside_count: int,
}

Asset_Partition_Lineage :: struct
{
	source, chip: Chunk_ID,
	sequence, plane_id: u64,
	jobs: []^Fracture_Job,
	chips: []Chunk_ID,
	// the Session borrows this complete tree until the publication is acknowledged
	geometry: Asset_Partition_Geometry,
	leaves: []i32,
	outside_count: int,
}

Asset_Partition_Geometry :: struct
{
	nodes: []cooking.Fracture_Recipe_Node,
	steps: []cooking.Fracture_Recipe_Step,
	cuts: []^cooking.Cooked_Cut,
}

Asset_Revision_Workspace :: struct
{
	revision_storage: Session_Revision_Storage,
	chunks: []Chunk,
	bonds: []Bond,
	shape_slots: []^cooking.Cooked_Hull,
	chunk_parents: []Chunk_ID,
	bond_parents: []Bond_ID,
}

Asset_Revision_Limits :: struct
{
	chunks, bonds, shape_slots: int,
	live_bytes: u64,
	other_live_bytes: u64,
}

// two owned metadata blocks, no owned geometry. stable hull objects/contexts in
// the old slot table and completed jobs must outlive this revision and readers.
// old asset metadata, edit descriptions and scratch may be released after create.
// slot prefix is preserved exactly, enabling an explicit shared-registration
// transfer in revision_commit_apply. this is not itself a World cache or deletion lease
Asset_Revision :: struct
{
	asset: Asset,
	// association only. never dereferenced after the old metadata is released.
	// mutable-state migration requires this exact still-live source asset
	source_asset: ^Asset,
	parent_token, token: Fracture_Token,
	chunk_parents: []Chunk_ID,
	bond_parents: []Bond_ID,
	inherited_shape_slots: int,
	shape_slot_parents, new_leaf_by_slot: []i32,
	component_parents, component_successors: []Component_ID,
	chunk_successors: []Chunk_ID,
	cuts: []Asset_Cut_Lineage,
	partition: Asset_Partition_Lineage,
	admitted_live_bytes: u64,
	storage: memory.Buffer(u64),
	owner: ^cooking.Cooking_Context,
}

// ordered equality associates a completed job's snapshot with a specific asset
// child. only changed hulls are inspected. no approximate equivalence or hashes
asset_update_source_matches :: proc "contextless" (
	a, b: ^simulation.Convex_Hull,
) -> collections.Presence_Status
{
	if a.point_count != b.point_count || a.face_start_indices.length != b.face_start_indices.length ||
		a.face_vertex_indices.length != b.face_vertex_indices.length
	{
		return .Missing;
	}
	for index: int = 0; index < int(a.point_count); index += 1
	{
		if simulation.convex_hull_get_point(a, index) != simulation.convex_hull_get_point(b, index)
		{
			return .Missing;
		}
	}
	for index: int = 0; index < int(a.face_start_indices.length); index += 1
	{
		na, nb: physics.Vector3;
		da, db: f32;
		na, da = simulation.convex_hull_get_face_plane(a, index);
		nb, db = simulation.convex_hull_get_face_plane(b, index);
		if a.face_start_indices.memory[index] != b.face_start_indices.memory[index] || na != nb || da != db
		{
			return .Missing;
		}
	}
	for index: int = 0; index < int(a.face_vertex_indices.length); index += 1
	{
		if a.face_vertex_indices.memory[index] != b.face_vertex_indices.memory[index]
		{
			return .Missing;
		}
	}
	return .Present;
}

// logical rounded live spans, conservatively counted per slot even when two
// slots alias one hull. this does not claim retained pool bytes or process RSS
asset_update_hull_bytes :: proc (hull: ^simulation.Convex_Hull) -> u64
{
	return fracture_span_bytes(int(hull.points.length) * size_of(wide.Vector3_Wide)) +
		fracture_span_bytes(int(hull.bounding_planes.length) * size_of(simulation.Hull_Bounding_Plane_Bundle)) +
		fracture_span_bytes(int(hull.face_start_indices.length) * size_of(i32)) +
		fracture_span_bytes(int(hull.face_vertex_indices.length) * size_of(i32));
}

// joined publications keep every intermediate snapshot and half alive. check
// each split against the specific parent that produced its two descendants
asset_partition_geometry :: proc "contextless" (
	asset: ^Asset, current: Fracture_Token, partition: Asset_Member_Partition,
) -> Asset_Update_Status
{
	stages: int = len(partition.publications);
	geometry: Asset_Partition_Geometry = partition.geometry;
	if partition.source < 0 || int(partition.source) >= len(asset.chunks) ||
		len(geometry.nodes) != 2 * stages + 1 || len(geometry.steps) != stages || len(geometry.cuts) != stages ||
		len(partition.leaves) != stages + 1 || partition.outside_count < 0 || partition.outside_count > stages
	{
		return .Invalid_Cut;
	}
	source: Chunk = asset.chunks[int(partition.source)];
	root: cooking.Fracture_Recipe_Node = geometry.nodes[0];
	if source.anchor != .Free || root.hull != &asset.shape_slots[int(source.shape_slot)].hull ||
		root.mass != source.mass || root.local_pose != source.local_pose || root.parent != -1
	{
		return .Invalid_Cut;
	}
	for publication, stage in partition.publications
	{
		parent_id: int = int(geometry.steps[stage].node);
		first: int = 2 * stage + 1;
		if parent_id < 0 || parent_id >= first || geometry.nodes[parent_id].first_child != i32(first) ||
			(stage < partition.outside_count && (parent_id != 2 * stage || partition.leaves[stage] != i32(first)))
		{
			return .Invalid_Cut;
		}
		parent: ^cooking.Fracture_Recipe_Node = &geometry.nodes[parent_id];
		job: ^Fracture_Job = publication.job;
		if runtime_cut_publication_status(publication, current) != .Ok || publication.sequence != partition.sequence ||
			job.request.plane_id != partition.plane_id || job.request.mass != parent.mass || job.result.kind != .Complete ||
			geometry.cuts[stage] != &job.result || geometry.steps[stage].plane != job.request.plane ||
			job.classification.kind != .Split || asset_update_source_matches(parent.hull, &job.snapshot) == .Missing
		{
			return .Invalid_Cut;
		}
		halves: [2]^cooking.Cooked_Cut_Half = {&job.result.front, &job.result.back};
		for half, side in halves
		{
			pose: physics.Rigid_Pose;
			status: cooking.Fracture_Recipe_Status;
			pose, status = cooking.fracture_child_pose(parent.hull, parent.local_pose, half.cooked.center);
			if status != .Ok
			{
				return .Physical_Rejected;
			}
			child: cooking.Fracture_Recipe_Node = geometry.nodes[first + side];
			if child.hull != &half.cooked.hull || child.local_pose != pose || child.mass != half.mass ||
				child.parent != i32(parent_id) || child.created_by != i32(stage)
			{
				return .Invalid_Cut;
			}
		}
	}
	// the final covers are in front-before-back tree order, which proves that
	// every leaf appears once, including both sides of an interior split
	node, ordinal: int;
	for
	{
		if geometry.nodes[node].first_child >= 0
		{
			first: int = int(geometry.nodes[node].first_child);
			if first <= node || first+1 >= len(geometry.nodes) || geometry.nodes[first].parent != i32(node)
			{
				return .Invalid_Cut;
			}
			node = first;
			continue;
		}
		if ordinal >= len(partition.leaves) || int(partition.leaves[ordinal]) != node
		{
			return .Invalid_Cut;
		}
		ordinal += 1;
		for node > 0 && node != int(geometry.nodes[int(geometry.nodes[node].parent)].first_child)
		{
			node = int(geometry.nodes[node].parent);
		}
		if node == 0
		{
			break;
		}
		node += 1;
	}
	if ordinal != len(partition.leaves)
	{
		return .Invalid_Cut;
	}
	return .Ok;
}

asset_partition_chunk :: proc "contextless" (base_count: int, source: Chunk_ID, leaf: int) -> Chunk_ID
{
	if leaf == 0
	{
		return source;
	}
	return Chunk_ID(base_count + leaf - 1);
}

@(private)
asset_partition_leaf :: proc "contextless" (
	partition: Asset_Member_Partition, leaf: int,
) -> (^cooking.Fracture_Recipe_Node, ^cooking.Cooked_Hull)
{
	id: int = int(partition.leaves[leaf]);
	node: ^cooking.Fracture_Recipe_Node = &partition.geometry.nodes[id];
	cut: ^cooking.Cooked_Cut = partition.geometry.cuts[int(node.created_by)];
	if id == int(partition.geometry.nodes[int(node.parent)].first_child)
	{
		return node, &cut.front.cooked;
	}
	return node, &cut.back.cooked;
}

asset_partition_released :: proc "contextless" (base_count: int, partition: ^Asset_Member_Partition, id: Chunk_ID) -> collections.Presence_Status
{
	if partition != nil && ((id == partition.source && partition.outside_count == 0) ||
		(int(id) >= base_count && int(id) - base_count + 1 >= partition.outside_count))
	{
		return .Present;
	}
	return .Missing;
}

asset_revision_chunk_changed :: proc "contextless" (
	revision: ^Asset_Revision, chunk: Chunk_ID,
) -> collections.Presence_Status
{
	child: Chunk_ID = revision.chunk_successors[int(chunk)] if revision.chunk_successors != nil else chunk;
	if child == CHUNK_ID_NONE
	{
		return .Missing;
	}
	if asset_revision_shape_new(revision, revision.asset.chunks[int(child)].shape_slot) == .Present ||
		(len(revision.cuts) == 0 && chunk == revision.partition.source)
	{
		return .Present;
	}
	return .Missing;
}

asset_revision_shape_new :: proc "contextless" (revision: ^Asset_Revision, slot: i32) -> collections.Presence_Status
{
	if revision.shape_slot_parents != nil
	{
		return .Present if revision.shape_slot_parents[int(slot)] < 0 else .Missing;
	}
	return .Present if int(slot) >= revision.inherited_shape_slots else .Missing;
}

// cold immutable metadata construction. no instance damage/membership migration
// and no World mutation. all inputs and scratch are disjoint/stable. inputs are
// validated before publication. scratch may change on failure. join workers and
// cancellation writers first. revision_commit_apply rechecks current identity at activation.
// no job ownership/cancellation lease is acquired by metadata creation. a next token is
// exactly the same object/generation with revision+1. exhaustion never wraps.
// flat support compounds only. authored hierarchy rewrites remain explicit work
asset_revision_create :: proc (
	ctx: ^cooking.Cooking_Context, view: Asset_Cut_View,
	current, next: Fracture_Token, cuts: []Asset_Chunk_Cut, edits: []Asset_Bond_Edit,
	limits: Asset_Revision_Limits, workspace: Asset_Revision_Workspace,
	allocation: ^memory.Memory_Status = nil,
) -> (Asset_Revision, Asset_Update_Status)
{
	return asset_revision_construct(ctx, view, current, next, cuts, nil, edits, nil, limits, workspace, allocation);
}

asset_revision_create_partition :: proc (
	ctx: ^cooking.Cooking_Context, view: Asset_Cut_View,
	current, next: Fracture_Token, partition: Asset_Member_Partition, edits: []Asset_Bond_Edit,
	cohesive_bonds: []Bond, limits: Asset_Revision_Limits, workspace: Asset_Revision_Workspace,
	allocation: ^memory.Memory_Status = nil,
) -> (Asset_Revision, Asset_Update_Status)
{
	description: Asset_Member_Partition = partition;
	return asset_revision_construct(ctx, view, current, next, nil, &description, edits, cohesive_bonds, limits, workspace, allocation);
}

asset_revision_construct :: proc (
	ctx: ^cooking.Cooking_Context, view: Asset_Cut_View,
	current, next: Fracture_Token, cuts: []Asset_Chunk_Cut, partition: ^Asset_Member_Partition,
	edits: []Asset_Bond_Edit, cohesive_bonds: []Bond, limits: Asset_Revision_Limits, workspace: Asset_Revision_Workspace,
	allocation: ^memory.Memory_Status,
) -> (Asset_Revision, Asset_Update_Status)
{
	base: ^Asset = view.asset;
	if base == nil || base.state != .Ready || ctx == nil || ctx.state != .Ready || ctx.pool.allocation_scope != .All_Owned
	{
		return {}, .Invalid_Source;
	}
	if fracture_token_matches(view.token, current) == .Missing || next.object != current.object ||
		next.generation != current.generation || current.revision == max(u64) || next.revision != current.revision + 1
	{
		return {}, .Stale;
	}
	if ctx.live_assets > max(int) - 2
	{
		return {}, .Capacity_Missing;
	}
	if (partition == nil && len(cuts) == 0) || len(cuts) > len(base.chunks) || len(edits) > len(base.bonds)
	{
		return {}, .Invalid_Argument;
	}
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if len(cuts) > span / size_of(Chunk)
	{
		return {}, .Capacity_Missing;
	}
	chunk_count: int = len(base.chunks) + len(cuts);
	slot_count: int = len(base.shape_slots) + 2 * len(cuts);
	bond_count: int = len(base.bonds) - len(edits) + len(cohesive_bonds);
	stage_count: int;
	released_count: int;
	if partition != nil
	{
		geometry_status: Asset_Update_Status = asset_partition_geometry(base, current, partition^);
		if geometry_status != .Ok
		{
			return {}, geometry_status;
		}
		stage_count = len(partition.publications);
		released_count = len(partition.leaves) - partition.outside_count;
		if len(cohesive_bonds) > partition.outside_count * (partition.outside_count - 1) / 2 || (stage_count == 0 && len(edits) == 0)
		{
			return {}, .Invalid_Bond_Map;
		}
		chunk_count += stage_count;
		if stage_count > 0
		{
			slot_count += stage_count + 1;
		}
	}
	for edit, index in edits
	{
		if edit.bond < 0 || int(edit.bond) >= len(base.bonds) || (index > 0 && edit.bond <= edits[index - 1].bond)
		{
			return {}, .Invalid_Bond_Map;
		}
		if len(edit.replacements) > span / size_of(Bond) - bond_count
		{
			return {}, .Capacity_Missing;
		}
		bond_count += len(edit.replacements);
	}
	layout: Asset_Layout;
	asset_status: Asset_Status;
	layout, asset_status = asset_storage_layout(chunk_count, bond_count, slot_count);
	if asset_status != .Ok || chunk_count > limits.chunks || bond_count > limits.bonds || slot_count > limits.shape_slots ||
		chunk_count > len(workspace.chunks) || bond_count > len(workspace.bonds) || slot_count > len(workspace.shape_slots) ||
		chunk_count > len(workspace.chunk_parents) || bond_count > len(workspace.bond_parents)
	{
		return {}, .Capacity_Missing;
	}
	lineage_offset: int = (chunk_count * size_of(Chunk_ID) + bond_count * size_of(Bond_ID) + 7) & ~int(7);
	chip_offset: int = lineage_offset + len(cuts) * size_of(Asset_Cut_Lineage) + stage_count * size_of(^Fracture_Job);
	provenance_bytes: int = (chip_offset + released_count * size_of(Chunk_ID) + 7) & ~int(7);
	slot_map_offset: int = provenance_bytes;
	if workspace.revision_storage == .Current_Material
	{
		if slot_count > (span - provenance_bytes - 7) / (3 * size_of(i32))
		{
			return {}, .Capacity_Missing;
		}
		provenance_bytes = (provenance_bytes + 3 * slot_count * size_of(i32) + 7) & ~int(7);
	}
	// the asset layout bounds the smaller provenance block and all products.
	// partition preparation may reserve more bond slots than it publishes
	workspace_bytes: int = chunk_count * (size_of(Chunk) + size_of(Chunk_ID)) +
		bond_count * (size_of(Bond) + size_of(Bond_ID)) + slot_count * size_of(^cooking.Cooked_Hull);
	if partition != nil
	{
		workspace_bytes = len(workspace.chunks) * size_of(Chunk) + len(workspace.chunk_parents) * size_of(Chunk_ID) +
			len(workspace.bonds) * size_of(Bond) + len(workspace.bond_parents) * size_of(Bond_ID) +
			len(workspace.shape_slots) * size_of(^cooking.Cooked_Hull);
	}
	bytes: u64 = fracture_span_bytes(layout.byte_count) + fracture_span_bytes(provenance_bytes) +
		fracture_span_bytes(int(base.storage.length)) + u64(workspace_bytes);
	for hull in base.shape_slots
	{
		bytes += asset_update_hull_bytes(&hull.hull);
	}
	// each full job reservation already includes its copied source, scratch and
	// native pair. count it even if a worker has retained unused reserved spans
	for cut, index in cuts
	{
		if cut.chunk < 0 || int(cut.chunk) >= len(base.chunks) || (index > 0 && cut.chunk <= cuts[index - 1].chunk)
		{
			return {}, .Invalid_Cut;
		}
		if runtime_cut_publication_status(cut.publication, current) != .Ok
		{
			return {}, .Invalid_Cut;
		}
		job: ^Fracture_Job = cut.publication.job;
		if job.layout.working_bytes > max(u64) - bytes
		{
			return {}, .Capacity_Missing;
		}
		bytes += job.layout.working_bytes;
	}
	if partition != nil
	{
		for stage in partition.publications
		{
			job: ^Fracture_Job = stage.job;
			if job.layout.working_bytes > max(u64) - bytes
			{
				return {}, .Capacity_Missing;
			}
			bytes += job.layout.working_bytes;
		}
	}
	if bytes > limits.live_bytes || limits.other_live_bytes > limits.live_bytes - bytes
	{
		return {}, .Capacity_Missing;
	}
	bytes += limits.other_live_bytes;
	for child in base.chunks
	{
		if child.parent != CHUNK_ID_NONE || child.support != .Support
		{
			return {}, .Unsupported_Hierarchy;
		}
	}
	intrinsics.mem_copy_non_overlapping(raw_data(workspace.chunks), raw_data(base.chunks), min(len(workspace.chunks), len(base.chunks)) * size_of((base.chunks)[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(workspace.shape_slots), raw_data(base.shape_slots), min(len(workspace.shape_slots), len(base.shape_slots)) * size_of((base.shape_slots)[0]));
	for index: int = 0; index < len(base.chunks); index += 1
	{
		workspace.chunk_parents[index] = Chunk_ID(index);
	}
	for cut, index in cuts
	{
		source: Chunk = base.chunks[int(cut.chunk)];
		job: ^Fracture_Job = cut.publication.job;
		if job.result.kind != .Complete || job.request.mass != source.mass ||
			asset_update_source_matches(&base.shape_slots[int(source.shape_slot)].hull, &job.snapshot) == .Missing
		{
			return {}, .Invalid_Cut;
		}
		if (cut.anchors[0] != .Free && cut.anchors[0] != .World) || (cut.anchors[1] != .Free && cut.anchors[1] != .World) ||
			(source.anchor == .Free && (cut.anchors[0] != .Free || cut.anchors[1] != .Free)) ||
			(source.anchor == .World && cut.anchors[0] != .World && cut.anchors[1] != .World)
		{
			return {}, .Invalid_Cut;
		}
		rotation: [3][3]f64 = asset_cut_rotation(source.local_pose.orientation);
		bounds: Asset_Cut_Bounds = view.bounds[int(source.shape_slot)];
		span64: [3]f64 = {f64(bounds.upper.x) - f64(bounds.lower.x), f64(bounds.upper.y) - f64(bounds.lower.y),
			f64(bounds.upper.z) - f64(bounds.lower.z)};
		position: [3]f64 = {f64(source.local_pose.position.x), f64(source.local_pose.position.y), f64(source.local_pose.position.z)};
		halves: [2]^cooking.Cooked_Cut_Half = {&job.result.front, &job.result.back};
		for half, side in halves
		{
			child: Chunk = source;
			center: [3]f64 = {f64(half.cooked.center.x), f64(half.cooked.center.y), f64(half.cooked.center.z)};
			translated: [3]f64;
			for axis: int = 0; axis < 3; axis += 1
			{
				exact: f64 = position[axis] + cooking.convex_clip_dot64(rotation[axis], center);
				translated[axis] = f64(f32(exact));
				error: f64 = 8 * f64(math.F32_EPSILON) * (abs(rotation[axis][0]) * span64[0] +
					abs(rotation[axis][1]) * span64[1] + abs(rotation[axis][2]) * span64[2]);
				if !(abs(translated[axis] - exact) <= error)
				{
					return {}, .Physical_Rejected;
				}
			}
			child.local_pose.position = {f32(translated[0]), f32(translated[1]), f32(translated[2])};
			child.mass = half.mass;
			child.shape_slot = i32(len(base.shape_slots) + 2 * index + side);
			child.anchor = cut.anchors[side];
			id: int = int(cut.chunk);
			if side == 1
			{
				id = len(base.chunks) + index;
			}
			workspace.chunks[id] = child;
			workspace.chunk_parents[id] = cut.chunk;
			workspace.shape_slots[int(child.shape_slot)] = &half.cooked;
		}
	}
	partition_source, chip: Chunk_ID = CHUNK_ID_NONE, CHUNK_ID_NONE;
	if partition != nil
	{
		partition_source = partition.source;
		if released_count == 1
		{
			chip = asset_partition_chunk(len(base.chunks), partition_source, partition.outside_count);
		}
		if stage_count > 0
		{
			source: Chunk = base.chunks[int(partition_source)];
			for leaf: int = 0; leaf <= stage_count; leaf += 1
			{
				node: ^cooking.Fracture_Recipe_Node;
				hull: ^cooking.Cooked_Hull;
				node, hull = asset_partition_leaf(partition^, leaf);
				child: Chunk = source;
				child.local_pose = node.local_pose;
				child.mass = node.mass;
				child.shape_slot = i32(len(base.shape_slots) + leaf);
				id: int = int(asset_partition_chunk(len(base.chunks), partition_source, leaf));
				workspace.chunks[id] = child;
				workspace.chunk_parents[id] = partition_source;
				workspace.shape_slots[int(child.shape_slot)] = hull;
			}
		}
	}
	edit_index: int;
	written: int;
	for original, id in base.bonds
	{
		affected: collections.Presence_Status = .Missing;
		if workspace.chunks[int(original.a)].shape_slot >= i32(len(base.shape_slots)) ||
			workspace.chunks[int(original.b)].shape_slot >= i32(len(base.shape_slots)) ||
			original.a == partition_source || original.b == partition_source
		{
			affected = .Present;
		}
		if edit_index < len(edits) && int(edits[edit_index].bond) == id
		{
			if affected == .Missing
			{
				return {}, .Invalid_Bond_Map;
			}
			area: f64;
			for replacement in edits[edit_index].replacements
			{
				if replacement.a < 0 || replacement.b < 0 || int(replacement.a) >= chunk_count || int(replacement.b) >= chunk_count
				{
					return {}, .Invalid_Bond_Map;
				}
				a: Chunk_ID = workspace.chunk_parents[int(replacement.a)];
				b: Chunk_ID = workspace.chunk_parents[int(replacement.b)];
				if asset_partition_released(len(base.chunks), partition, replacement.a) == .Present ||
					asset_partition_released(len(base.chunks), partition, replacement.b) == .Present ||
					!((a == original.a && b == original.b) || (a == original.b && b == original.a))
				{
					return {}, .Invalid_Bond_Map;
				}
				area += f64(replacement.area);
				workspace.bonds[written] = replacement;
				workspace.bond_parents[written] = Bond_ID(id);
				written += 1;
			}
			if !(area >= 0 && area <= f64(original.area) * (1 + 4 * f64(math.F32_EPSILON)))
			{
				return {}, .Invalid_Bond_Map;
			}
			edit_index += 1;
		}
		else
		{
			if affected == .Present
			{
				return {}, .Invalid_Bond_Map;
			}
			workspace.bonds[written] = original;
			workspace.bond_parents[written] = Bond_ID(id);
			written += 1;
		}
	}
	for bond in cohesive_bonds
	{
		if bond.a < 0 || bond.b < 0 || int(bond.a) >= chunk_count || int(bond.b) >= chunk_count ||
			asset_partition_released(len(base.chunks), partition, bond.a) == .Present ||
			asset_partition_released(len(base.chunks), partition, bond.b) == .Present || workspace.chunk_parents[int(bond.a)] != partition_source ||
			workspace.chunk_parents[int(bond.b)] != partition_source
		{
			return {}, .Invalid_Bond_Map;
		}
		workspace.bonds[written] = bond;
		workspace.bond_parents[written] = ASSET_BOND_PARENT_NONE;
		written += 1;
	}
	storage: memory.Buffer(u64);
	memory_status: memory.Memory_Status;
	storage, memory_status = memory.buffer_pool_take(&ctx.pool, u64, provenance_bytes / 8);
	if memory_status != .Ok
	{
		memory.record_allocator_refusal(memory_status, allocation);
		return {}, .Capacity_Missing;
	}
	asset: Asset;
	old_slots, new_leaves: []i32;
	if workspace.revision_storage == .Current_Material
	{
		maps := ([^]i32)(&(([^]u8)(storage.memory))[slot_map_offset])[:3 * slot_count];
		dense_slots: []i32 = maps[:slot_count];
		old_slots, new_leaves = maps[slot_count:2 * slot_count], maps[2 * slot_count:];
		for &slot in dense_slots
		{
			slot = -1;
		}
		for chunk in workspace.chunks[:chunk_count]
		{
			dense_slots[int(chunk.shape_slot)] = 0;
		}
		dense: int;
		for &slot, index in dense_slots
		{
			if slot < 0
			{
				continue;
			}
			slot = i32(dense);
			workspace.shape_slots[dense] = workspace.shape_slots[index];
			old_slots[dense] = i32(index) if index < len(base.shape_slots) else -1;
			new_leaves[dense] = i32(index - len(base.shape_slots)) if index >= len(base.shape_slots) else -1;
			dense += 1;
		}
		for &chunk in workspace.chunks[:chunk_count]
		{
			chunk.shape_slot = dense_slots[int(chunk.shape_slot)];
		}
		old_slots, new_leaves = old_slots[:dense], new_leaves[:dense];
		slot_count = dense;
	}
	asset, asset_status = asset_create(ctx, {chunks=workspace.chunks[:chunk_count], bonds=workspace.bonds[:bond_count],
		shape_slots=workspace.shape_slots[:slot_count]}, allocation);
	if asset_status != .Ok
	{
		_ = memory.buffer_pool_return(&ctx.pool, &storage);
		if asset_status == .Capacity_Missing
		{
			return {}, .Capacity_Missing;
		}
		return {}, .Invalid_Bond_Map;
	}
	parents: []Chunk_ID = ([^]Chunk_ID)(storage.memory)[:chunk_count];
	bond_parents: []Bond_ID = ([^]Bond_ID)(&(([^]u8)(storage.memory))[chunk_count * size_of(Chunk_ID)])[:bond_count];
	intrinsics.mem_copy_non_overlapping(raw_data(parents), raw_data(workspace.chunk_parents[:chunk_count]), min(len(parents), len(workspace.chunk_parents[:chunk_count])) * size_of((workspace.chunk_parents[:chunk_count])[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(bond_parents), raw_data(workspace.bond_parents[:bond_count]), min(len(bond_parents), len(workspace.bond_parents[:bond_count])) * size_of((workspace.bond_parents[:bond_count])[0]));
	lineage: []Asset_Cut_Lineage = ([^]Asset_Cut_Lineage)(&(([^]u8)(storage.memory))[lineage_offset])[:len(cuts)];
	for cut, index in cuts
	{
		request: Fracture_Request = cut.publication.job.request;
		lineage[index] = {source=cut.chunk, back=Chunk_ID(len(base.chunks) + index), sequence=request.sequence,
			plane_id=request.plane_id, source_depth=request.source_depth};
	}
	partition_lineage: Asset_Partition_Lineage;
	if partition != nil
	{
		jobs: []^Fracture_Job = ([^]^Fracture_Job)(&(([^]u8)(storage.memory))[lineage_offset])[:stage_count];
		for stage, index in partition.publications
		{
			jobs[index] = stage.job;
		}
		chips: []Chunk_ID = ([^]Chunk_ID)(&(([^]u8)(storage.memory))[chip_offset])[:released_count];
		for &child, index in chips
		{
			child = asset_partition_chunk(len(base.chunks), partition_source, partition.outside_count + index);
		}
		partition_lineage = {source=partition_source, chip=chip, sequence=partition.sequence, plane_id=partition.plane_id, jobs=jobs, chips=chips};
	}
	// asset_create normalizes caller bonds. restore already canonical unchanged
	// records exactly, preventing repeated revisions from renormalizing normals
	for parent, id in bond_parents
	{
		if parent == ASSET_BOND_PARENT_NONE
		{
			continue;
		}
		original: Bond = base.bonds[int(parent)];
		if asset.shape_slots[int(asset.chunks[int(original.a)].shape_slot)] == base.shape_slots[int(base.chunks[int(original.a)].shape_slot)] &&
			asset.shape_slots[int(asset.chunks[int(original.b)].shape_slot)] == base.shape_slots[int(base.chunks[int(original.b)].shape_slot)] &&
			original.a != partition_source && original.b != partition_source
		{
			asset.bonds[id] = original;
		}
	}
	ctx.live_assets += 1;
	return {asset=asset, source_asset=base, parent_token=current, token=next, chunk_parents=parents, bond_parents=bond_parents,
		inherited_shape_slots=len(base.shape_slots), shape_slot_parents=old_slots, new_leaf_by_slot=new_leaves,
		cuts=lineage, partition=partition_lineage,
		admitted_live_bytes=bytes, storage=storage, owner=ctx}, .Ok;
}

// join revision readers and release instances/caches first. borrowed cooked
// shapes and their jobs are untouched. a partial native return retains the owner
asset_revision_destroy :: proc (revision: ^Asset_Revision) -> Asset_Update_Status
{
	if revision == nil || revision.owner == nil || revision.owner.state != .Ready
	{
		return .Invalid_Argument;
	}
	if revision.asset.state == .Ready && asset_destroy(&revision.asset) != .Ok
	{
		return .Cleanup_Blocked;
	}
	if memory.buffer_pool_return(&revision.owner.pool, &revision.storage) != .Ok
	{
		return .Cleanup_Blocked;
	}
	revision.owner.live_assets -= 1;
	revision^ = {};
	return .Ok;
}
