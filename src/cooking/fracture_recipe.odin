// offline explicit-plane forests. geometry stays in the existing clipping and cut cooker owners
package cooking

import memory "entasis:memory"
import wide "entasis:internal/wide"

import "base:intrinsics"
import "core:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Fracture_Recipe_Numerics :: enum u8
{
	Unspecified,
	Native_Clip_V1,
}

Fracture_Recipe_State :: enum u8
{
	Empty,
	Building,
	Ready,
	Faulted,
}

Fracture_Recipe_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_Source,
	Invalid_Recipe,
	Budget_Exceeded,
	Not_Split,
	Geometry_Rejected,
	Allocation_Failed,
	Cleanup_Failed,
}

// local_pose locates the already centered source hull in the common asset frame.
// do not add source.center again. several roots represent an authored convex-only
// compound. their non-overlap is an authoring contract, not proved by this cooker
Fracture_Recipe_Root :: struct
{
	source: ^Cooked_Hull,
	local_pose: physics.Rigid_Pose,
	mass: f32,
}

// node IDs: roots first. step i creates front=root_count+2*i and back=front+1.
// only a current leaf may be targeted. planes use that node's centered hull frame,
// not the asset frame or the original input point-cloud frame. no implicit random
// seed, all-leaves broadcast, no-cut skip, retry, or tolerance adjustment occurs
Fracture_Recipe_Step :: struct
{
	node: i32,
	plane: Convex_Clip_Plane,
	plane_id: u64,
}

// conservative per-operation geometry bounds match the clipper's real storage:
// V' <= V+H/2, F' <= F+1, H' <= 2H+V'. byte bounds cover this recipe's rounded
// live pool spans, including its transient clip/native scratch, not allocator
// metadata, previously retained free blocks, other assets or process memory
Fracture_Recipe_Limits :: struct
{
	points, faces, indices, leaves: int,
	depth: u32,
	output_bytes, working_bytes: u64,
}

// persistent face ancestry. cut == -1 names a root's original source_face.
// otherwise cut indexes the retained recipe step, with the originating cap side.
// descendants inherit this record even after several recuts. plane IDs need not
// be unique: (cut index, explicit plane_id) is the exact interface identity
Fracture_Recipe_Face :: struct
{
	root, source_face, cut: i32,
	side: Convex_Plane_Side,
}

// read-only after publication. a leaf has first_child == -1. internal geometry
// is retained for hierarchy/provenance consumers, but is not also active material.
// only an exact leaf cover contributes total mass. all views belong to the recipe
Fracture_Recipe_Node :: struct
{
	hull: ^simulation.Convex_Hull,
	local_pose: physics.Rigid_Pose,
	mass: f32,
	volume: f64,
	inertia: physics.Body_Inertia,
	parent, first_child, root, created_by: i32,
	depth: u32,
	face_capacity: i32,
	faces: []Fracture_Recipe_Face,
}

// do not shallow-copy ownership, move the cooking context, or free node hulls
// independently. sources and input recipes may be destroyed after success. roots
// are exact snapshots, not rebuilt point clouds. cuts own ordinary native halves.
// import leaves with shape_import_convex_hull. imported copies outlive this owner
Cooked_Fracture_Recipe :: struct
{
	state: Fracture_Recipe_State,
	numerics: Fracture_Recipe_Numerics,
	owner: ^Cooking_Context,
	storage, source_storage, face_storage: memory.Buffer(u64),
	nodes: []Fracture_Recipe_Node,
	steps: []Fracture_Recipe_Step,
	cuts: []Cooked_Cut,
	roots: []simulation.Convex_Hull,
	leaf_count: int,
	output_span_bytes, peak_span_bound: u64,
}

Fracture_Recipe_Report :: struct
{
	status: Fracture_Recipe_Status,
	// -1 for recipe-wide admission. otherwise the root or step being processed
	root, step: int,
	clip_status: Convex_Clip_Status,
	cooking_status: physics.Status,
	cooking_rejection: Cooked_Cut_Rejection_Reason,
}

Fracture_Recipe_Cut_Layout :: struct
{
	cut, halves, words: int,
	points, faces, indices: int,
	output_bytes, working_bytes: u64,
}

// count-only operations below receive bounded positive native spans
fracture_recipe_span :: proc (bytes: int) -> u64
{
	if bytes == 0
	{
		return 0;
	}
	power: int;
	power, _ = memory.containing_power_of_two(bytes);
	return u64(1) << uint(power);
}

fracture_recipe_cut_layout :: proc (
	points, faces, indices: int, limits: Fracture_Recipe_Limits,
) -> (Fracture_Recipe_Cut_Layout, Fracture_Recipe_Status)
{
	workspace: Convex_Split_Workspace_Layout;
	status: Convex_Clip_Status;
	workspace, status = convex_split_workspace_layout(points, faces, indices);
	if status == .Invalid_Argument
	{
		return {}, .Invalid_Source;
	}
	layout: Fracture_Recipe_Cut_Layout = {
		points=workspace.points_per_half, faces=workspace.faces_per_half, indices=workspace.indices_per_half,
	};
	if status != .Ok || layout.points > limits.points || layout.faces > limits.faces || layout.indices > limits.indices
	{
		return {}, .Budget_Exceeded;
	}
	layout.cut = workspace.topology_words;
	layout.halves = layout.cut + workspace.clip_words;
	layout.words = layout.halves + workspace.halves_words;
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	cooking_layout: Cooked_Cut_Layout;
	cooking_status: physics.Status;
	cooking_layout, cooking_status = cooked_cut_storage_layout(
		{layout.points, layout.points}, {layout.faces, layout.faces},
		{layout.indices, layout.indices}, layout.points);
	if layout.words > span/size_of(u64) || cooking_status != .Ok
	{
		return {}, .Budget_Exceeded;
	}
	layout.output_bytes = cooking_layout.output_span_bytes;
	layout.working_bytes = cooking_layout.working_span_bytes+fracture_recipe_span(layout.words*size_of(u64));
	return layout, .Ok;
}

// counts and storage already admitted by cooking. native buffer IDs encode the
// actual retained pool powers. logical lengths can be smaller than those spans
fracture_recipe_cut_bytes :: proc "contextless" (cut: ^Cooked_Cut) -> u64
{
	bytes: u64 = u64(1) << uint(cut.storage.id >> memory.BUFFER_POOL_ID_POWER_SHIFT);
	for half in ([2]^Cooked_Cut_Half{&cut.front, &cut.back})
	{
		hull: ^simulation.Convex_Hull = &half.cooked.hull;
		for id in ([4]i32{hull.points.id, hull.bounding_planes.id, hull.face_start_indices.id, hull.face_vertex_indices.id})
		{
			bytes += u64(1) << uint(id >> memory.BUFFER_POOL_ID_POWER_SHIFT);
		}
	}
	return bytes;
}

// local f64 volume integration is scale-normalized. the input is an immutable
// cooked convex solid, not an arbitrary mesh ingestion or a hull reconstruction
fracture_recipe_volume :: proc "contextless" (hull: ^simulation.Convex_Hull) -> f64
{
	origin: physics.Vector3 = simulation.convex_hull_get_point(hull, 0);
	scale: f64;
	for index: int = 0; index < int(hull.point_count); index += 1
	{
		p: [3]f64 = convex_clip_relative64(simulation.convex_hull_get_point(hull, index), origin, 1);
		scale = max(scale, max(abs(p[0]), max(abs(p[1]), abs(p[2]))));
	}
	if !(scale > 0 && scale <= math.F64_MAX)
	{
		return 0;
	}
	volume: f64;
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_vertex_indices.length);
		if face + 1 < int(hull.face_start_indices.length)
		{
			end = int(hull.face_start_indices.memory[face + 1]);
		}
		a: [3]f64 = convex_clip_relative64(simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start])), origin, scale);
		for index: int = start + 1; index + 1 < end; index += 1
		{
			b: [3]f64 = convex_clip_relative64(simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index])), origin, scale);
			c: [3]f64 = convex_clip_relative64(simulation.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index + 1])), origin, scale);
			volume += convex_clip_dot64(a, convex_clip_cross64(b, c)) / 6;
		}
	}
	return volume * scale * scale * scale;
}

// adding the new COM can be unrepresentable even though each hull is valid.
// reject that new pose rather than merging distinct COMs at a large translation
fracture_recipe_child_pose :: proc "contextless" (
	parent: ^Fracture_Recipe_Node, center: physics.Vector3,
) -> (physics.Rigid_Pose, Fracture_Recipe_Status)
{
	return fracture_child_pose(parent.hull, parent.local_pose, center);
}

// place a centered hull's local child center in the parent frame and reject
// rounding that exceeds the projected hull-width tolerance
fracture_child_pose :: proc "contextless" (
	hull: ^physics.Convex_Hull, parent_pose: physics.Rigid_Pose, center: physics.Vector3,
) -> (physics.Rigid_Pose, Fracture_Recipe_Status)
{
	q: physics.Quaternion = parent_pose.orientation;
	x, y, z, w: f64 = f64(q.x), f64(q.y), f64(q.z), f64(q.w);
	r: [3][3]f64 = {
		{1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)},
		{2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)},
		{2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)},
	};
	lower: [3]f64 = {math.F64_MAX, math.F64_MAX, math.F64_MAX};
	upper: [3]f64 = {-math.F64_MAX, -math.F64_MAX, -math.F64_MAX};
	for index: int = 0; index < int(hull.point_count); index += 1
	{
		p: physics.Vector3 = physics.convex_hull_get_point(hull, index);
		v: [3]f64 = {f64(p.x), f64(p.y), f64(p.z)};
		for axis: int = 0; axis < 3; axis += 1
		{
			lower[axis] = min(lower[axis], v[axis]);
			upper[axis] = max(upper[axis], v[axis]);
		}
	}
	extent: [3]f64 = upper - lower;
	origin: [3]f64 = {f64(parent_pose.position.x), f64(parent_pose.position.y), f64(parent_pose.position.z)};
	c: [3]f64 = {f64(center.x), f64(center.y), f64(center.z)};
	position: [3]f32;
	for axis: int = 0; axis < 3; axis += 1
	{
		displacement: f64 = convex_clip_dot64(r[axis], c);
		target: f64 = origin[axis] + displacement;
		position[axis] = f32(target);
		width: f64 = abs(r[axis][0])*extent[0] + abs(r[axis][1])*extent[1] + abs(r[axis][2])*extent[2];
		if !(abs((f64(position[axis]) - origin[axis]) - displacement) <= 16 * math.F32_EPSILON * width)
		{
			return {}, .Geometry_Rejected;
		}
	}
	return {position={position[0], position[1], position[2]}, orientation=q}, .Ok;
}

// geometry kernel orchestration only. the already admitted layout bounds both
// clipped halves and every cook_convex_cut transient/output span before any cut allocation
fracture_recipe_split :: proc (
	ctx: ^Cooking_Context, node: ^Fracture_Recipe_Node, step: Fracture_Recipe_Step,
	layout: Fracture_Recipe_Cut_Layout,
) -> (Cooked_Cut, Fracture_Recipe_Report)
{
	storage: memory.Buffer(u64);
	memory_status: memory.Memory_Status;
	storage, memory_status = memory.buffer_pool_take_at_least(&ctx.pool, u64, layout.words);
	if memory_status != .Ok
	{
		return {}, {status=.Allocation_Failed, cooking_status=cooking_status(memory_status)};
	}
	defer memory.buffer_pool_return(&ctx.pool, &storage);
	topology: Convex_Clip_Topology;
	clip_status: Convex_Clip_Status;
	topology, clip_status = convex_clip_topology_prepare(node.hull, storage.memory[:layout.cut]);
	if clip_status != .Ok
	{
		return {}, {status=.Geometry_Rejected, clip_status=clip_status};
	}
	workspace: Convex_Clip_Workspace;
	workspace, _ = convex_clip_workspace_bind(storage.memory[layout.cut:layout.halves], int(node.hull.point_count),
		len(topology.edges), len(topology.edges));
	cut: Convex_Clip_Result;
	cut, clip_status = convex_clip_prepare(&topology, step.plane, &workspace);
	if clip_status != .Ok
	{
		return {}, {status=.Geometry_Rejected, clip_status=clip_status};
	}
	if cut.kind != .Split
	{
		return {}, {status=.Not_Split};
	}
	half_workspace: Convex_Clip_Halves_Workspace;
	half_workspace, _ = convex_clip_halves_bind(storage.memory[layout.halves:layout.words], layout.points, layout.faces, layout.indices);
	halves: Convex_Clip_Halves;
	halves, clip_status = convex_clip_halves_prepare(&cut, step.plane_id, &half_workspace);
	if clip_status != .Ok
	{
		return {}, {status=.Geometry_Rejected, clip_status=clip_status};
	}
	result: Cooked_Cut;
	status: physics.Status;
	rejection: Cooked_Cut_Rejection_Reason;
	result, status = cook_convex_cut(ctx, &halves, node.mass, reason=&rejection, clip_status=&clip_status);
	if status != .Ok
	{
		return {}, {status=.Allocation_Failed if status == .Capacity_Missing else .Geometry_Rejected,
			clip_status=clip_status, cooking_status=status, cooking_rejection=rejection};
	}
	return result, {status=.Ok};
}

// also used for internally staged failures. no partial geometry is returned as
// Ready. a native cleanup failure returns Faulted ownership for explicit teardown,
// not a fabricated rollback or a cleared deletion obligation
cooked_fracture_recipe_destroy :: proc (recipe: ^Cooked_Fracture_Recipe) -> physics.Status
{
	if recipe == nil || recipe.owner == nil || recipe.owner.state != .Ready || recipe.state == .Empty
	{
		return .Disposed;
	}
	for &cut in recipe.cuts
	{
		if cut.kind == .Complete
		{
			status: physics.Status = cooked_cut_destroy(&cut);
			if status != .Ok
			{
				recipe.state = .Faulted;
				return status;
			}
		}
	}
	for buffer in ([3]^memory.Buffer(u64){&recipe.source_storage, &recipe.face_storage, &recipe.storage})
	{
		if buffer.memory != nil
		{
			status: physics.Status = cooking_status(memory.buffer_pool_return(&recipe.owner.pool, buffer));
			if status != .Ok
			{
				recipe.state = .Faulted;
				return status;
			}
		}
	}
	recipe.owner.live_assets -= 1;
	recipe^ = {};
	return .Ok;
}

// complete failure cleanup before evaluating the returned owner. deferred
// mutation of a named result does not replace the already evaluated return value
fracture_recipe_abort :: proc (
	recipe: ^Cooked_Fracture_Recipe, report: Fracture_Recipe_Report,
) -> (Cooked_Fracture_Recipe, Fracture_Recipe_Report)
{
	failure: Fracture_Recipe_Report = report;
	if recipe.owner != nil
	{
		cleanup: physics.Status = cooked_fracture_recipe_destroy(recipe);
		if cleanup != .Ok
		{
			failure.status = .Cleanup_Failed;
			failure.cooking_status = cleanup;
			return recipe^, failure;
		}
	}
	return {}, failure;
}

// synchronous cold owner. independent calls can use separate cooking contexts in
// the application's scheduler. inputs remain immutable for the call only. work
// is iterative and bounded by the explicit recipe/count limits. it is not a
// hard real-time wall-clock bound. use a bounded allocator for a physical cap.
// destination context requires All_Owned return bookkeeping before allocation
cook_fracture_recipe :: proc (
	ctx: ^Cooking_Context, roots: []Fracture_Recipe_Root, steps: []Fracture_Recipe_Step,
	numerics: Fracture_Recipe_Numerics, limits: Fracture_Recipe_Limits,
) -> (result: Cooked_Fracture_Recipe, report: Fracture_Recipe_Report)
{
	report = {root=-1, step=-1};
	if ctx == nil || ctx.state != .Ready || ctx.pool.allocation_scope != .All_Owned || len(roots) == 0 || numerics != .Native_Clip_V1 ||
		limits.points < 4 || limits.faces < 4 || limits.indices < 12 || limits.leaves < 1
	{
		report.status = .Invalid_Argument;
		return fracture_recipe_abort(&result, report);
	}
	span: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	// bound all products before reading input entries or narrowing node IDs
	unit_bytes: int = size_of(Fracture_Recipe_Node) + size_of(Cooked_Cut) + size_of(simulation.Convex_Hull) + size_of(Fracture_Recipe_Step);
	if len(roots) > span / unit_bytes || len(steps) > span / (2 * unit_bytes) ||
		len(roots) + len(steps) > limits.leaves || ctx.live_assets > max(int) - 1 - 3*len(steps)
	{
		report.status = .Budget_Exceeded;
		return fracture_recipe_abort(&result, report);
	}
	node_count: int = len(roots) + 2*len(steps);
	cut_offset: int = node_count * size_of(Fracture_Recipe_Node);
	root_offset: int = cut_offset + len(steps) * size_of(Cooked_Cut);
	step_offset: int = root_offset + len(roots) * size_of(simulation.Convex_Hull);
	metadata_bytes: int = (step_offset + len(steps)*size_of(Fracture_Recipe_Step) + 7) & ~int(7);
	if metadata_bytes > span || fracture_recipe_span(metadata_bytes) > limits.output_bytes ||
		fracture_recipe_span(metadata_bytes) > limits.working_bytes
	{
		report.status = .Budget_Exceeded;
		return fracture_recipe_abort(&result, report);
	}
	memory_status: memory.Memory_Status;
	result.storage, memory_status = memory.buffer_pool_take_at_least(&ctx.pool, u64, metadata_bytes / 8);
	if memory_status != .Ok
	{
		report = {status=.Allocation_Failed, root=-1, step=-1, cooking_status=cooking_status(memory_status)};
		return fracture_recipe_abort(&result, report);
	}
	result.owner = ctx;
	result.state = .Building;
	ctx.live_assets += 1;
	base: [^]byte = cast([^]byte)result.storage.memory;
	result.nodes = (cast([^]Fracture_Recipe_Node)base)[:node_count];
	result.cuts = (cast([^]Cooked_Cut)(&base[cut_offset]))[:len(steps)];
	result.roots = (cast([^]simulation.Convex_Hull)(&base[root_offset]))[:len(roots)];
	result.steps = (cast([^]Fracture_Recipe_Step)(&base[step_offset]))[:len(steps)];
	// pooled storage is not initialized. in particular cleanup must not inspect
	// stale Cooked_Cut owners on a failed admission after pool reuse
	for &cut in result.cuts
	{
		cut = {};
	}
	for &node in result.nodes
	{
		node = {parent=-1, first_child=-1, created_by=-1};
	}
	intrinsics.mem_copy_non_overlapping(raw_data(result.steps), raw_data(steps), len(steps) * size_of((steps)[0]));
	root_bytes: int;
	face_count: int;
	for root, index in roots
	{
		report.root = index;
		if cooked_hull_validate(root.source) != .Ok || simulation.constraint_positive_finite(root.mass) == .Missing ||
			simulation.constraint_vector3_finite(root.local_pose.position) == .Missing ||
			simulation.constraint_unit_quaternion(root.local_pose.orientation) == .Missing
		{
			report.status = .Invalid_Source;
			return fracture_recipe_abort(&result, report);
		}
		hull: ^simulation.Convex_Hull = &root.source.hull;
		v: int = int(hull.point_count);
		f: int = int(hull.face_start_indices.length);
		h: int = int(hull.face_vertex_indices.length);
		if v > span/64 || f > span/64 || h > span/64 || v > limits.points || f > limits.faces || h > limits.indices
		{
			report.status = .Budget_Exceeded;
			return fracture_recipe_abort(&result, report);
		}
		if hull.points.length < i32((v+7)/8) || hull.bounding_planes.length < i32((f+7)/8)
		{
			report.status = .Invalid_Source;
			return fracture_recipe_abort(&result, report);
		}
		bytes: int = (((v+7)/8)*size_of(wide.Vector3_Wide) + ((f+7)/8)*size_of(simulation.Hull_Bounding_Plane_Bundle) + (f+h)*4 + 31) & ~int(31);
		if bytes > span - root_bytes || f > (span/size_of(Fracture_Recipe_Face)) - face_count
		{
			report.status = .Budget_Exceeded;
			return fracture_recipe_abort(&result, report);
		}
		root_bytes += bytes;
		face_count += f;
		result.nodes[index].root = i32(index);
		// reservation is derived from the actual recipe, not configured maxima
		result.nodes[index].face_capacity = i32(f);
	}
	report.root = -1;
	for step, index in steps
	{
		report.step = index;
		if step.node < 0 || int(step.node) >= len(roots)+2*index || result.nodes[int(step.node)].first_child != -1 ||
			simulation.constraint_vector3_finite(step.plane.normal) == .Missing || !(abs(step.plane.offset) <= math.F64_MAX) ||
			(step.plane.normal.x == 0 && step.plane.normal.y == 0 && step.plane.normal.z == 0)
		{
			report.status = .Invalid_Recipe;
			return fracture_recipe_abort(&result, report);
		}
		parent: ^Fracture_Recipe_Node = &result.nodes[int(step.node)];
		if parent.depth >= limits.depth || int(parent.face_capacity) >= span/size_of(Fracture_Recipe_Face)
		{
			report.status = .Budget_Exceeded;
			return fracture_recipe_abort(&result, report);
		}
		f: int = int(parent.face_capacity) + 1;
		if 2*f > span/size_of(Fracture_Recipe_Face) - face_count
		{
			report.status = .Budget_Exceeded;
			return fracture_recipe_abort(&result, report);
		}
		face_count += 2*f;
		parent.first_child = i32(len(roots)+2*index);
		for half: int = 0; half < 2; half += 1
		{
			result.nodes[int(parent.first_child)+half] = {
				parent=step.node, first_child=-1, root=parent.root, created_by=i32(index), depth=parent.depth+1, face_capacity=i32(f),
			};
		}
	}
	report.step = -1;
	result.output_span_bytes = fracture_recipe_span(metadata_bytes) + fracture_recipe_span(root_bytes) +
		fracture_recipe_span(face_count*size_of(Fracture_Recipe_Face));
	if result.output_span_bytes > limits.output_bytes || result.output_span_bytes > limits.working_bytes
	{
		report.status = .Budget_Exceeded;
		return fracture_recipe_abort(&result, report);
	}
	result.source_storage, memory_status = memory.buffer_pool_take_at_least(&ctx.pool, u64, root_bytes/8);
	if memory_status == .Ok
	{
		result.face_storage, memory_status = memory.buffer_pool_take_at_least(&ctx.pool, u64, face_count*size_of(Fracture_Recipe_Face)/8);
	}
	if memory_status != .Ok
	{
		report.status = .Allocation_Failed;
		report.cooking_status = cooking_status(memory_status);
		return fracture_recipe_abort(&result, report);
	}
	face_base: [^]Fracture_Recipe_Face = cast([^]Fracture_Recipe_Face)result.face_storage.memory;
	offset: int;
	for &node in result.nodes
	{
		count: int = int(node.face_capacity);
		node.faces = face_base[offset:offset+count];
		offset += count;
	}
	base = cast([^]byte)result.source_storage.memory;
	offset = 0;
	for root, index in roots
	{
		report.root = index;
		source: ^simulation.Convex_Hull = &root.source.hull;
		v: int = (int(source.point_count)+7)/8;
		f: int = int(source.face_start_indices.length);
		h: int = int(source.face_vertex_indices.length);
		p: int = (f+7)/8;
		hull: ^simulation.Convex_Hull = &result.roots[index];
		hull^ = {point_count=source.point_count};
		hull.points = {memory=cast([^]wide.Vector3_Wide)(&base[offset]), length=i32(v), id=memory.BUFFER_CALLER_OWNED_ID};
		offset += v*size_of(wide.Vector3_Wide);
		hull.bounding_planes = {memory=cast([^]simulation.Hull_Bounding_Plane_Bundle)(&base[offset]), length=i32(p), id=memory.BUFFER_CALLER_OWNED_ID};
		offset += p*size_of(simulation.Hull_Bounding_Plane_Bundle);
		hull.face_start_indices = {memory=cast([^]i32)(&base[offset]), length=i32(f), id=memory.BUFFER_CALLER_OWNED_ID};
		offset += f*4;
		hull.face_vertex_indices = {memory=cast([^]i32)(&base[offset]), length=i32(h), id=memory.BUFFER_CALLER_OWNED_ID};
		offset = (offset + h*4 + 31) & ~int(31);
		intrinsics.mem_copy_non_overlapping(raw_data(hull.points.memory[:v]), raw_data(source.points.memory[:v]), len(source.points.memory[:v]) * size_of((source.points.memory[:v])[0]));
		intrinsics.mem_copy_non_overlapping(raw_data(hull.bounding_planes.memory[:p]), raw_data(source.bounding_planes.memory[:p]), len(source.bounding_planes.memory[:p]) * size_of((source.bounding_planes.memory[:p])[0]));
		intrinsics.mem_copy_non_overlapping(raw_data(hull.face_start_indices.memory[:f]), raw_data(source.face_start_indices.memory[:f]), len(source.face_start_indices.memory[:f]) * size_of((source.face_start_indices.memory[:f])[0]));
		intrinsics.mem_copy_non_overlapping(raw_data(hull.face_vertex_indices.memory[:h]), raw_data(source.face_vertex_indices.memory[:h]), len(source.face_vertex_indices.memory[:h]) * size_of((source.face_vertex_indices.memory[:h])[0]));
		node: ^Fracture_Recipe_Node = &result.nodes[index];
		node.hull = hull;
		node.local_pose = root.local_pose;
		node.mass = root.mass;
		node.volume = fracture_recipe_volume(hull);
		node.inertia, report.cooking_status = simulation.convex_hull_inertia(hull, root.mass);
		if report.cooking_status != .Ok || !(node.volume > 0 && node.volume <= math.F64_MAX) ||
			simulation.constraint_positive_finite(node.inertia.inverse_mass) == .Missing ||
			physics.compound_mass_tensor_validate(node.inertia.inverse_inertia_tensor) != .Ok
		{
			report.status = .Invalid_Source;
			return fracture_recipe_abort(&result, report);
		}
		for &face, face_index in node.faces
		{
			face = {root=i32(index), source_face=i32(face_index), cut=-1};
		}
	}
	report.root = -1;
	result.peak_span_bound = result.output_span_bytes;
	for step, index in result.steps
	{
		report.step = index;
		parent: ^Fracture_Recipe_Node = &result.nodes[int(step.node)];
		layout: Fracture_Recipe_Cut_Layout;
		layout, report.status = fracture_recipe_cut_layout(int(parent.hull.point_count), int(parent.hull.face_start_indices.length),
			int(parent.hull.face_vertex_indices.length), limits);
		if report.status != .Ok
		{
			return fracture_recipe_abort(&result, report);
		}
		if result.output_span_bytes > limits.output_bytes || layout.output_bytes > limits.output_bytes-result.output_span_bytes ||
			result.output_span_bytes > limits.working_bytes || layout.working_bytes > limits.working_bytes-result.output_span_bytes
		{
			report.status = .Budget_Exceeded;
			return fracture_recipe_abort(&result, report);
		}
		result.peak_span_bound = max(result.peak_span_bound, result.output_span_bytes+layout.working_bytes);
		result.cuts[index], report = fracture_recipe_split(ctx, parent, step, layout);
		report.root = -1;
		report.step = index;
		if report.status != .Ok
		{
			return fracture_recipe_abort(&result, report);
		}
		cut: ^Cooked_Cut = &result.cuts[index];
		result.output_span_bytes += fracture_recipe_cut_bytes(cut);
		for half, side in ([2]^Cooked_Cut_Half{&cut.front, &cut.back})
		{
			node: ^Fracture_Recipe_Node = &result.nodes[int(parent.first_child)+side];
			node.hull = &half.cooked.hull;
			node.local_pose, report.status = fracture_recipe_child_pose(parent, half.cooked.center);
			if report.status != .Ok
			{
				return fracture_recipe_abort(&result, report);
			}
			node.mass = half.mass;
			node.volume = half.volume;
			node.inertia = half.inertia;
			node.faces = node.faces[:len(cut.provenance.faces[side])];
			for face, face_index in cut.provenance.faces[side]
			{
				if face.source_face >= 0
				{
					node.faces[face_index] = parent.faces[int(face.source_face)];
				}
				else
				{
					cap_side: Convex_Plane_Side = .Front;
					if side == 1
					{
						cap_side = .Back;
					}
					node.faces[face_index] = {root=parent.root, source_face=-1, cut=i32(index), side=cap_side};
				}
			}
		}
	}
	result.numerics = numerics;
	result.leaf_count = len(roots)+len(steps);
	result.state = .Ready;
	report = {status=.Ok, root=-1, step=-1};
	return;
}

// native cooked flat-compound input adapter. reads actual ordered children and
// copies only root descriptors into caller backing. geometry validation/ownership
// remains the cooker above. failure publishes no slice. scratch may be overwritten
fracture_recipe_compound_roots :: proc "contextless" (
	compound: ^Cooked_Compound, slots: []^Cooked_Hull, masses: []f32, backing: []Fracture_Recipe_Root,
) -> ([]Fracture_Recipe_Root, Fracture_Recipe_Status)
{
	if compound == nil || compound.state != .Ready || compound.owner == nil || compound.owner.state != .Ready
	{
		return nil, .Invalid_Source;
	}
	count: int = int(compound.children.length);
	if len(masses) != count
	{
		return nil, .Invalid_Argument;
	}
	if len(backing) < count
	{
		return nil, .Budget_Exceeded;
	}
	for child, index in compound.children.memory[:count]
	{
		if child.shape_slot < 0 || int(child.shape_slot) >= len(slots)
		{
			return nil, .Invalid_Source;
		}
		backing[index] = {source=slots[int(child.shape_slot)], local_pose=child.local_pose, mass=masses[index]};
	}
	return backing[:count], .Ok;
}
