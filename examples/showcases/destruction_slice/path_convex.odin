// exact graph partitions retain native convex owners in the original root frame
package destruction_slice

import linalg "core:math/linalg"
import collections "entasis:collections"
import cooking "entasis:cooking"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import mesh_cut "mesh_cut"

Convex_Cell :: struct
{
	cooked: cooking.Cooked_Hull,
	root_center: physics.Vector3,
	volume: f64,
	mass: f32,
	tensor: physics.Symmetric3x3,
}

// sources are borrowed until the transaction commits or staging is discarded
Convex_Partition_Source :: struct
{
	hull: ^physics.Convex_Hull,
	root_center: physics.Vector3,
	volume: f64,
	mass: f32,
	tensor: physics.Symmetric3x3,
}

Convex_Partition_Row :: struct
{
	cell: Convex_Cell,
	source_index, parent, left, right: int,
	sides: mesh_cut.Sides,
	selection: collections.Presence_Status,
}

Convex_Partition_Output :: struct
{
	row_index: int,
	side: mesh_cut.Side,
}

Convex_Partition_Rejection_Reason :: enum u8
{
	None,
	Root_Center_Not_Representable,
}

Convex_Partition_Workspace :: struct
{
	sources: memory.Buffer(Convex_Partition_Source),
	rows: memory.Buffer(Convex_Partition_Row),
	outputs: memory.Buffer(Convex_Partition_Output),
	topology, clip, halves: memory.Buffer(u64),
	row_count, output_count, op_count: int,
	last_clip_status: cooking.Convex_Clip_Status,
	last_rejection: Convex_Partition_Rejection_Reason,
	last_cooking_rejection: cooking.Cooked_Cut_Rejection_Reason,
}

Convex_Partition_Extent :: enum u8
{
	Perspective,
	Plane,
}

Convex_Partition_Counts :: struct
{
	rows, outputs, operations: int,
}

convex_partition_requirements :: proc "contextless" (sources, segments: int) -> (Convex_Partition_Counts, physics.Status)
{
	span: int = 1<<memory.MAXIMUM_SPAN_SIZE_POWER;
	if sources <= 0 || segments <= 0
	{
		return {}, .Invalid_Argument;
	}
	if segments > (max(int)-1)/4 || sources > span/size_of(Convex_Partition_Source) ||
		sources > span/size_of(Convex_Partition_Row)/(4*segments-1) ||
		sources > span/size_of(Convex_Partition_Output)/2/segments
	{
		return {}, .Capacity_Missing;
	}
	return {rows=sources*(4*segments-1), outputs=2*sources*segments, operations=sources*(2*segments-1)}, .Ok;
}

// charge new blocks rather than rounded live spans, retaining prior rollback costs
convex_partition_admit_slots :: proc(pool, other: ^memory.Buffer_Pool,
	slots: []int, limit: u64, admission: ^Case_Admission = nil) -> physics.Status
{
	if limit == max(u64)
	{
		return .Ok;
	}
	retained: u64 = memory.buffer_pool_total_allocated_byte_count(pool)+
		memory.buffer_pool_total_allocated_byte_count(other);
	if retained > limit
	{
		case_admission_bytes(admission, retained, limit);
		return .Capacity_Missing;
	}
	required, status := memory.buffer_pool_additional_backing_bytes(pool, slots);
	if status != .Ok
	{
		return .Capacity_Missing;
	}
	available: u64 = limit-retained;
	if required > available
	{
		case_admission_bytes(admission, required, available);
		return .Capacity_Missing;
	}
	return .Ok;
}

// descriptor admission completes before any row or source view is borrowed
convex_partition_workspace_reserve :: proc(workspace: ^Convex_Partition_Workspace,
	pool: ^memory.Buffer_Pool, source_count, segments: int, limit: u64,
	ctx: ^cooking.Cooking_Context, admission: ^Case_Admission = nil) -> physics.Status
{
	if workspace.row_count != 0
	{
		return .Invalid_Argument;
	}
	counts: Convex_Partition_Counts;
	status: physics.Status;
	counts, status = convex_partition_requirements(source_count, segments);
	if status != .Ok
	{
		return status;
	}
	slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	if case_path_scratch_slot(workspace.sources, source_count, slots[:]) != .Ok ||
		case_path_scratch_slot(workspace.rows, counts.rows, slots[:]) != .Ok ||
		case_path_scratch_slot(workspace.outputs, counts.outputs, slots[:]) != .Ok ||
		convex_partition_admit_slots(pool, &ctx.pool, slots[:], limit, admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if source_count > int(workspace.sources.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(pool, &workspace.sources, source_count, 0), admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if counts.rows > int(workspace.rows.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(pool, &workspace.rows, counts.rows, 0), admission) != .Ok
	{
		return .Capacity_Missing;
	}
	if counts.outputs > int(workspace.outputs.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(pool, &workspace.outputs, counts.outputs, 0), admission) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

// ancestors own their complete hull until restoration or successful transfer
convex_partition_workspace_reset :: proc(workspace: ^Convex_Partition_Workspace) -> physics.Status
{
	for index: int = workspace.row_count-1; index >= 0; index -= 1
	{
		row: ^Convex_Partition_Row = &workspace.rows.memory[index];
		if row.cell.cooked.state == .Ready
		{
			status: physics.Status = cooking.cooked_hull_destroy(&row.cell.cooked);
			if status != .Ok
			{
				return status;
			}
		}
		row^ = {};
	}
	workspace.row_count, workspace.output_count, workspace.op_count = 0, 0, 0;
	return .Ok;
}

convex_partition_workspace_destroy :: proc(workspace: ^Convex_Partition_Workspace,
	pool: ^memory.Buffer_Pool) -> physics.Status
{
	status: physics.Status = convex_partition_workspace_reset(workspace);
	if status != .Ok
	{
		return status;
	}
	if workspace.halves.memory != nil
	{
		_ = memory.buffer_pool_return(pool, &workspace.halves);
	}
	if workspace.clip.memory != nil
	{
		_ = memory.buffer_pool_return(pool, &workspace.clip);
	}
	if workspace.topology.memory != nil
	{
		_ = memory.buffer_pool_return(pool, &workspace.topology);
	}
	if workspace.outputs.memory != nil
	{
		_ = memory.buffer_pool_return(pool, &workspace.outputs);
	}
	if workspace.rows.memory != nil
	{
		_ = memory.buffer_pool_return(pool, &workspace.rows);
	}
	if workspace.sources.memory != nil
	{
		_ = memory.buffer_pool_return(pool, &workspace.sources);
	}
	workspace^ = {};
	return .Ok;
}

convex_cell_tensor :: proc "contextless" (inverse: physics.Symmetric3x3) -> (physics.Symmetric3x3, physics.Status)
{
	if physics.compound_mass_tensor_validate(inverse) != .Ok
	{
		return {}, .Invalid_Description;
	}
	// reconstruct in f64 before narrowing, preserving thin valid inertia axes
	inverse64: matrix[3, 3]f64;
	inverse64[0, 0], inverse64[1, 1], inverse64[2, 2] = f64(inverse.xx), f64(inverse.yy), f64(inverse.zz);
	inverse64[0, 1], inverse64[1, 0] = f64(inverse.yx), f64(inverse.yx);
	inverse64[0, 2], inverse64[2, 0] = f64(inverse.zx), f64(inverse.zx);
	inverse64[1, 2], inverse64[2, 1] = f64(inverse.zy), f64(inverse.zy);
	ordinary: matrix[3, 3]f64 = linalg.inverse(inverse64);
	tensor: physics.Symmetric3x3 = {f32(ordinary[0, 0]), f32(ordinary[1, 0]), f32(ordinary[1, 1]),
		f32(ordinary[2, 0]), f32(ordinary[2, 1]), f32(ordinary[2, 2])};
	if physics.compound_mass_tensor_validate(tensor) != .Ok || physics.compound_mass_inverse_validate(tensor, inverse) != .Ok
	{
		return {}, .Invalid_Description;
	}
	return tensor, .Ok;
}

// common root axes make this the identity-orientation recipe pose check
// a valid centered half still needs a representable accumulated f32 root center
convex_partition_clip_status :: proc "contextless" (status: cooking.Convex_Clip_Status) -> physics.Status
{
	switch status
	{
		case .Ok:
			return .Ok;
		case .Capacity_Missing:
			return .Capacity_Missing;
		case .Invalid_Argument, .Invalid_Plane:
			return .Invalid_Argument;
		case .Invalid_Hull, .Numerical_Failure, .Ambiguous_Cut:
			return .Invalid_Description;
	}
	return .Invalid_Description;
}

convex_partition_hull :: proc "contextless" (workspace: ^Convex_Partition_Workspace,
	sources: []Convex_Partition_Source, index: int) -> ^physics.Convex_Hull
{
	row: ^Convex_Partition_Row = &workspace.rows.memory[index];
	if row.source_index >= 0
	{
		return sources[row.source_index].hull;
	}
	return &row.cell.cooked.hull;
}

// one clipping call owns all transient native views until both halves are cooked
convex_partition_split :: proc(workspace: ^Convex_Partition_Workspace,
	sources: []Convex_Partition_Source, index: int, normal: [3]f64, origin: [3]f64,
	ctx: ^cooking.Cooking_Context, pool: ^memory.Buffer_Pool, limit: u64,
	admission: ^Case_Admission) -> (cooking.Convex_Cut_Kind, physics.Status)
{
	workspace.op_count += 1;
	hull: ^physics.Convex_Hull = convex_partition_hull(workspace, sources, index);
	vertices, faces, incidences: int = int(hull.point_count), int(hull.face_start_indices.length), int(hull.face_vertex_indices.length);
	split_layout: cooking.Convex_Split_Workspace_Layout;
	clip_status: cooking.Convex_Clip_Status;
	split_layout, clip_status = cooking.convex_split_workspace_layout(vertices, faces, incidences);
	if clip_status != .Ok
	{
		return .Unspecified, convex_partition_clip_status(clip_status);
	}
	slots: [memory.BUFFER_POOL_POWER_COUNT]int;
	if case_path_scratch_slot(workspace.topology, split_layout.topology_words, slots[:]) != .Ok ||
		case_path_scratch_slot(workspace.clip, split_layout.clip_words, slots[:]) != .Ok ||
		case_path_scratch_slot(workspace.halves, split_layout.halves_words, slots[:]) != .Ok ||
		convex_partition_admit_slots(pool, &ctx.pool, slots[:], limit, admission) != .Ok
	{
		return .Unspecified, .Capacity_Missing;
	}
	if split_layout.topology_words > int(workspace.topology.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(pool, &workspace.topology, split_layout.topology_words, 0), admission) != .Ok
	{
		return .Unspecified, .Capacity_Missing;
	}
	if split_layout.clip_words > int(workspace.clip.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(pool, &workspace.clip, split_layout.clip_words, 0), admission) != .Ok
	{
		return .Unspecified, .Capacity_Missing;
	}
	if split_layout.halves_words > int(workspace.halves.length) &&
		case_allocation_status(memory.buffer_pool_resize_to_at_least(pool, &workspace.halves, split_layout.halves_words, 0), admission) != .Ok
	{
		return .Unspecified, .Capacity_Missing;
	}
	topology: cooking.Convex_Clip_Topology;
	topology, clip_status = cooking.convex_clip_topology_prepare(hull, workspace.topology.memory[:workspace.topology.length]);
	if clip_status != .Ok
	{
		workspace.last_clip_status = clip_status;
		return .Unspecified, convex_partition_clip_status(clip_status);
	}
	clip: cooking.Convex_Clip_Workspace;
	clip, clip_status = cooking.convex_clip_workspace_bind(workspace.clip.memory[:workspace.clip.length], vertices, incidences/2, incidences/2);
	if clip_status != .Ok
	{
		return .Unspecified, convex_partition_clip_status(clip_status);
	}
	row: ^Convex_Partition_Row = &workspace.rows.memory[index];
	plane: cooking.Convex_Clip_Plane = {normal={f32(normal.x), f32(normal.y), f32(normal.z)}};
	plane.offset = f64(plane.normal.x)*(origin.x-f64(row.cell.root_center.x))+
		f64(plane.normal.y)*(origin.y-f64(row.cell.root_center.y))+f64(plane.normal.z)*(origin.z-f64(row.cell.root_center.z));
	classification: cooking.Convex_Clip_Result;
	classification, clip_status = cooking.convex_clip_prepare(&topology, plane, &clip);
	workspace.last_clip_status = clip_status;
	if clip_status != .Ok || classification.kind != .Split
	{
		return classification.kind, convex_partition_clip_status(clip_status);
	}
	halves_workspace: cooking.Convex_Clip_Halves_Workspace;
	halves_workspace, clip_status = cooking.convex_clip_halves_bind(workspace.halves.memory[:workspace.halves.length],
		split_layout.points_per_half, split_layout.faces_per_half, split_layout.indices_per_half);
	if clip_status != .Ok
	{
		return .Unspecified, convex_partition_clip_status(clip_status);
	}
	halves: cooking.Convex_Clip_Halves;
	halves, clip_status = cooking.convex_clip_halves_prepare(&classification, u64(workspace.op_count), &halves_workspace);
	workspace.last_clip_status = clip_status;
	if clip_status != .Ok
	{
		return .Unspecified, convex_partition_clip_status(clip_status);
	}
	layout: cooking.Cooked_Cut_Layout;
	status: physics.Status;
	layout, status = cooking.cooked_cut_storage_layout(
		{len(halves.front.vertices), len(halves.back.vertices)}, {len(halves.front.faces), len(halves.back.faces)},
		{len(halves.front.indices), len(halves.back.indices)}, int(halves.front.faces[len(halves.front.faces)-1].count));
	if status != .Ok || convex_partition_admit_slots(&ctx.pool, pool, layout.allocation_counts[:], limit, admission) != .Ok
	{
		return .Split, .Capacity_Missing;
	}
	cut: cooking.Cooked_Cut;
	allocation: memory.Memory_Status;
	cut, status = cooking.cook_convex_cut(ctx, &halves, row.cell.mass, &workspace.last_cooking_rejection, &allocation, &workspace.last_clip_status);
	if status != .Ok
	{
		if allocation == .Out_Of_Memory
		{
			return .Split, case_allocation_status(allocation, admission);
		}
		if workspace.last_clip_status == .Numerical_Failure ||
			cooking.cooked_cut_outcome(cut.kind, status, workspace.last_cooking_rejection) == .Numerical_Refusal
		{
			return .Split, .Not_Found;
		}
		return .Split, status;
	}
	defer cooking.cooked_cut_destroy(&cut);
	if workspace.row_count > int(workspace.rows.length)-2
	{
		return .Split, .Capacity_Missing;
	}
	child_start: int = workspace.row_count;
	for half in ([2]^cooking.Cooked_Cut_Half{&cut.front, &cut.back})
	{
		tensor: physics.Symmetric3x3 = half.inertia_tensor;
		pose: physics.Rigid_Pose;
		pose_status: cooking.Fracture_Recipe_Status;
		pose, pose_status = cooking.fracture_child_pose(hull, physics.pose(row.cell.root_center), half.cooked.center);
		if pose_status != .Ok
		{
			workspace.last_rejection = .Root_Center_Not_Representable;
			return .Split, .Not_Found;
		}
		child: ^Convex_Partition_Row = &workspace.rows.memory[workspace.row_count];
		child^ = {cell={root_center=pose.position,
			volume=half.volume, mass=half.mass, tensor=tensor}, source_index=-1, parent=index, left=-1, right=-1};
		child.cell.cooked = half.cooked;
		half.cooked = {};
		workspace.row_count += 1;
	}
	row.left, row.right = child_start, child_start+1;
	return .Split, .Ok;
}

// only exact ancestry, never a floating-volume heuristic, restores an ancestor
convex_partition_select :: proc(workspace: ^Convex_Partition_Workspace, root: int) -> physics.Status
{
	row: ^Convex_Partition_Row = &workspace.rows.memory[root];
	if row.sides == {.Front} || row.sides == {.Back}
	{
		if workspace.output_count >= int(workspace.outputs.length)
		{
			return .Capacity_Missing;
		}
		workspace.outputs.memory[workspace.output_count] = {row_index=root, side=.Front if .Front in row.sides else .Back};
		workspace.output_count += 1;
		row.selection = .Present;
		return .Ok;
	}
	if row.left < 0 || row.right < 0
	{
		return .Invalid_Description;
	}
	status: physics.Status = convex_partition_select(workspace, row.left);
	if status == .Ok
	{
		status = convex_partition_select(workspace, row.right);
	}
	return status;
}

// each source remainder is slabbed once, then each completed slab is cut once
convex_partition_prepare :: proc(workspace: ^Convex_Partition_Workspace,
	sources: []Convex_Partition_Source, frame: ^mesh_cut.Path_Frame,
	ctx: ^cooking.Cooking_Context, pool: ^memory.Buffer_Pool, limit: u64,
	extent: Convex_Partition_Extent = .Perspective, admission: ^Case_Admission = nil) -> (cooking.Convex_Cut_Kind, physics.Status)
{
	workspace.last_rejection = .None;
	workspace.last_cooking_rejection = .None;
	if workspace.row_count != 0 || len(sources) == 0 || len(frame.points) < 2
	{
		return .Unspecified, .Invalid_Argument;
	}
	counts: Convex_Partition_Counts;
	status: physics.Status;
	counts, status = convex_partition_requirements(len(sources), len(frame.points)-1);
	if status != .Ok || counts.rows > int(workspace.rows.length) || counts.outputs > int(workspace.outputs.length)
	{
		return .Unspecified, .Capacity_Missing;
	}
	complete: collections.Presence_Status = .Missing;
	defer if complete == .Missing
	{
		_ = convex_partition_workspace_reset(workspace);
	}
	for source, source_index in sources
	{
		for vertex: int = 0; extent == .Perspective && vertex < int(source.hull.point_count); vertex += 1
		{
			point: physics.Vector3 = math.vector3_add(source.root_center, physics.convex_hull_get_point(source.hull, vertex));
			if mesh_cut.path_coordinates(frame, {point.x, point.y, point.z}).z <= 0
			{
				return .Unspecified, .Not_Found;
			}
		}
		root: int = workspace.row_count;
		workspace.rows.memory[root] = {cell={root_center=source.root_center, volume=source.volume,
			mass=source.mass, tensor=source.tensor}, source_index=source_index, parent=-1, left=-1, right=-1};
		workspace.row_count += 1;
		remainder: int = root;
		for sector: int = 0; sector+1 < len(frame.points) && remainder >= 0; sector += 1
		{
			slab: int = remainder;
			if sector+2 < len(frame.points)
			{
				normal: [3]f64 = frame.u-frame.forward*frame.points[sector+1].u;
				kind: cooking.Convex_Cut_Kind;
				kind, status = convex_partition_split(workspace, sources, remainder, normal, frame.origin, ctx, pool, limit, admission);
				if status != .Ok
				{
					return kind, status;
				}
				switch kind
				{
					case .Split:
						slab, remainder = workspace.rows.memory[remainder].right, workspace.rows.memory[remainder].left;
					case .Front:
						continue;
					case .Back:
						remainder = -1;
					case .Coplanar:
						return .Coplanar, .Not_Found;
					case .Unspecified:
						return kind, .Invalid_Description;
				}
			}
			else
			{
				remainder = -1;
			}
			slope, intercept: f64 = mesh_cut.path_coefficients(frame, sector);
			normal: [3]f64 = frame.v-frame.u*slope-frame.forward*intercept;
			kind: cooking.Convex_Cut_Kind;
			kind, status = convex_partition_split(workspace, sources, slab, normal, frame.origin, ctx, pool, limit, admission);
			if status != .Ok
			{
				return kind, status;
			}
			switch kind
			{
				case .Split:
					workspace.rows.memory[workspace.rows.memory[slab].left].sides = {.Front};
					workspace.rows.memory[workspace.rows.memory[slab].right].sides = {.Back};
				case .Front:
					workspace.rows.memory[slab].sides = {.Front};
				case .Back:
					workspace.rows.memory[slab].sides = {.Back};
				case .Coplanar:
					return .Coplanar, .Not_Found;
				case .Unspecified:
					return kind, .Invalid_Description;
			}
		}
		for index: int = workspace.row_count-1; index >= root; index -= 1
		{
			row: ^Convex_Partition_Row = &workspace.rows.memory[index];
			if row.left >= 0
			{
				row.sides = workspace.rows.memory[row.left].sides+workspace.rows.memory[row.right].sides;
			}
		}
		status = convex_partition_select(workspace, root);
		if status != .Ok
		{
			return .Unspecified, status;
		}
	}
	sides: mesh_cut.Sides;
	for output in workspace.outputs.memory[:workspace.output_count]
	{
		sides += {output.side};
	}
	if sides != {.Front, .Back}
	{
		return .Front if .Front in sides else .Back, .Not_Found;
	}
	for index: int = 0; index < workspace.row_count; index += 1
	{
		row: ^Convex_Partition_Row = &workspace.rows.memory[index];
		if row.selection == .Missing && row.cell.cooked.state == .Ready
		{
			status = cooking.cooked_hull_destroy(&row.cell.cooked);
			if status != .Ok
			{
				return .Split, status;
			}
		}
	}
	complete = .Present;
	return .Split, .Ok;
}
