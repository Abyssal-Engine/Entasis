package physics

import simulation "entasis:internal/simulation"

// Collidable_Mask selects dynamic, kinematic, and static query targets.
// an empty Query_Filter.include mask is interpreted as COLLIDABLE_ALL so the
// zero value remains the ordinary unfiltered policy
Collidable_Mask :: distinct bit_set[Body_Mobility; u8];
// COLLIDABLE_DYNAMIC dynamic-body query targets
COLLIDABLE_DYNAMIC   :: Collidable_Mask{.Dynamic};
// COLLIDABLE_KINEMATIC kinematic-body query targets
COLLIDABLE_KINEMATIC :: Collidable_Mask{.Kinematic};
// COLLIDABLE_STATIC static query targets
COLLIDABLE_STATIC    :: Collidable_Mask{.Static};
// COLLIDABLE_BODIES dynamic and kinematic body query targets
COLLIDABLE_BODIES    :: Collidable_Mask{.Dynamic, .Kinematic};
// COLLIDABLE_ALL includes all dynamic, kinematic, and static query targets
COLLIDABLE_ALL       :: Collidable_Mask{.Dynamic, .Kinematic, .Static};
// Query_Allow_Proc optionally filters complete collidables after the mobility
// mask. the callback executes synchronously on the query caller thread
Query_Allow_Proc :: #type proc "contextless" (
	user_context: rawptr,
	collidable: Collidable_Reference,
) -> bool;
// Query_Allow_Child_Proc optionally filters compound children and mesh
// triangles. convex shapes use child index zero
Query_Allow_Child_Proc :: #type proc "contextless" (
	user_context: rawptr,
	collidable: Collidable_Reference,
	child_index: i32,
) -> bool;
// Query_Filter is allocation-free and caller owned. include={} means all
// mobilities. exclude is applied after include. custom callbacks are optional
Query_Filter :: struct
{
	include:      Collidable_Mask,
	exclude:      Collidable_Mask,
	allow:        Query_Allow_Proc,
	allow_child:  Query_Allow_Child_Proc,
	user_context: rawptr,
}

// Ray_Hit is layout-compatible with the low-level collector hit. the packed
// target ID is exposed directly as a Collidable_Reference without conversion
Ray_Hit :: struct
{
	t:           f32,
	location:    Vector3,
	normal:      Vector3,
	collidable:  Collidable_Reference,
	child_index: i32,
	ray_id:      i32,
}

// Sweep_Result is an alias for the low-level sweep result
Sweep_Result    :: simulation.Sweep_Result;
// Sweep_Hit_State classifies the impact state returned by the low-level sweep kernel
Sweep_Hit_State :: simulation.Sweep_Hit_State;
// Sweep_Hit is layout-compatible with the low-level sweep collector hit
Sweep_Hit :: struct
{
	collidable: Collidable_Reference,
	sweep:      Sweep_Result,
}

// Overlap_Hit includes the generated contact manifold for one collidable
Overlap_Hit :: struct
{
	collidable: Collidable_Reference,
	manifold:   Manifold_Result,
}

// Volume_Hit identifies one collidable whose broad-phase bounds overlap the
// requested axis-aligned volume. this is a broad-phase query, not a narrow-phase
// shape intersection
Volume_Hit :: struct
{
	collidable: Collidable_Reference,
}

// Sweep_Settings controls iterative sweep convergence. the zero value selects
// the scale-derived defaults
Sweep_Settings :: struct
{
	minimum_progression:     f32,
	convergence_threshold:   f32,
	maximum_iteration_count: i32,
}

// Query_Kind identifies one caller-owned batch query
Query_Kind :: enum u8
{
	Ray_Any,
	Ray_Closest,
	Ray_All,
	Sweep_Closest,
	Overlap_All,
	Volume_All,
}

// Query_Output selects a caller-owned subrange in Query_Scratch
Query_Output :: struct
{
	start:    i32,
	capacity: i32,
}

@(private)
query_ray_data :: struct
{
	ray:    Ray,
	filter: Query_Filter,
	output: Query_Output,
}

@(private)
query_sweep_data :: struct
{
	shape:     Shape_Handle,
	pose:      Rigid_Pose,
	velocity:  Body_Velocity,
	maximum_t: f32,
	settings:  Sweep_Settings,
	filter:    Query_Filter,
}

@(private)
query_overlap_data :: struct
{
	shape:  Shape_Handle,
	pose:   Rigid_Pose,
	filter: Query_Filter,
	output: Query_Output,
}

@(private)
query_volume_data :: struct
{
	bounds: Bounding_Box,
	filter: Query_Filter,
	output: Query_Output,
}

// Query is a caller-owned tagged query. construct it with the query_* helpers
Query :: struct
{
	kind: Query_Kind,
	using payload: struct #raw_union
	{
		ray_data:     query_ray_data,
		sweep_data:   query_sweep_data,
		overlap_data: query_overlap_data,
		volume_data:  query_volume_data,
	},
}

// Query_Result is written by query_batch in input order. all-hit results are
// stored in the selected Query_Scratch range in low-level traversal order.
// the collection order is not canonical
Query_Result :: struct
{
	status: Status,
	count:  i32,
	hit:    bool,
	using payload: struct #raw_union
	{
		ray_hit:   Ray_Hit,
		sweep_hit: Sweep_Hit,
	},
}

// Query_Scratch binds caller-owned all-hit output arrays. results stay within
// each query's selected range. internal query scratch may grow
Query_Scratch :: struct
{
	ray_hits:     []Ray_Hit,
	overlap_hits: []Overlap_Hit,
	volume_hits:  []Volume_Hit,
}

@(private)
query_filter_context :: struct
{
	filter:        Query_Filter,
	stop_on_first: bool,
}
#assert(size_of(Ray_Hit) == size_of(simulation.Ray_Query_Hit));
#assert(align_of(Ray_Hit) == align_of(simulation.Ray_Query_Hit));
#assert(offset_of(Ray_Hit, collidable) == offset_of(simulation.Ray_Query_Hit, target_id));
#assert(offset_of(Ray_Hit, child_index) == offset_of(simulation.Ray_Query_Hit, child_index));
#assert(size_of(Sweep_Hit) == size_of(simulation.Sweep_Query_Hit));
#assert(align_of(Sweep_Hit) == align_of(simulation.Sweep_Query_Hit));
#assert(offset_of(Sweep_Hit, collidable) == offset_of(simulation.Sweep_Query_Hit, target_id));
#assert(offset_of(Sweep_Hit, sweep) == offset_of(simulation.Sweep_Query_Hit, sweep));
#assert(size_of(Overlap_Hit) == size_of(simulation.Overlap_Query_Hit));
#assert(align_of(Overlap_Hit) == align_of(simulation.Overlap_Query_Hit));
#assert(offset_of(Overlap_Hit, collidable) == offset_of(simulation.Overlap_Query_Hit, target_id));
#assert(offset_of(Overlap_Hit, manifold) == offset_of(simulation.Overlap_Query_Hit, manifold));
#assert(size_of(Volume_Hit) == size_of(simulation.Volume_Query_Hit));
#assert(align_of(Volume_Hit) == align_of(simulation.Volume_Query_Hit));
// ray constructs a world-space ray. direction does not need to be normalized.
// t remains measured in units of direction length
ray :: #force_inline proc "contextless" (
	origin, direction: Vector3,
	maximum_t: f32,
) -> Ray
{
	return {origin=origin, direction=direction, maximum_t=maximum_t};
}

// query_filter_all returns the explicit unfiltered policy. Query_Filter{} is
// equivalent and remains the convenient default argument
query_filter_all :: #force_inline proc "contextless" () -> Query_Filter
{
	return {include=COLLIDABLE_ALL};
}

// query_filter_mobility selects one or more mobility classes without callbacks
query_filter_mobility :: #force_inline proc "contextless" (
	include: Collidable_Mask,
) -> Query_Filter
{
	return {include=include};
}

// collidable_mobility returns the packed reference mobility class
collidable_mobility :: #force_inline proc "contextless" (
	collidable: Collidable_Reference,
) -> Body_Mobility
{
	return simulation.collidable_reference_mobility(collidable);
}

// collidable_body_handle extracts a dynamic or kinematic body handle
collidable_body_handle :: #force_inline proc "contextless" (
	collidable: Collidable_Reference,
) -> (Body_Handle, Status)
{
	return simulation.collidable_reference_body_handle(collidable);
}

// collidable_static_handle extracts a static handle
collidable_static_handle :: #force_inline proc "contextless" (
	collidable: Collidable_Reference,
) -> (Static_Handle, Status)
{
	return simulation.collidable_reference_static_handle(collidable);
}

@(private)
query_filter_has_include :: #force_inline proc "contextless" (
	filter: Query_Filter,
) -> bool
{
	return filter.include != Collidable_Mask{};
}

@(private)
query_filter_is_empty :: #force_inline proc "contextless" (
	filter: Query_Filter,
) -> bool
{
	return filter.include == Collidable_Mask{} &&
	filter.exclude == Collidable_Mask{} &&
	filter.allow == nil && filter.allow_child == nil;
}

@(private)
query_filter_target_allowed :: #force_inline proc "contextless" (
	filter: Query_Filter,
	collidable: Collidable_Reference,
) -> bool
{
	mobility := collidable_mobility(collidable);
	if query_filter_has_include(filter) && mobility not_in filter.include
	{
		return false;
	}
	if mobility in filter.exclude
	{
		return false;
	}
	if filter.allow != nil && !filter.allow(filter.user_context, collidable)
	{
		return false;
	}
	return true;
}

@(private)
query_filter_target_bridge :: proc "contextless" (
	user_context: rawptr,
	target_id: i32,
) -> simulation.Query_Filter_Result
{
	ctx := (^query_filter_context)(user_context);
	if ctx == nil
	{
		return .Reject;
	}
	collidable := Collidable_Reference{packed=u32(target_id)};
	if query_filter_target_allowed(ctx.filter, collidable)
	{
		return .Allow;
	}
	return .Reject;
}

@(private)
query_filter_child_bridge :: proc "contextless" (
	user_context: rawptr,
	target_id, child_index: i32,
) -> simulation.Query_Filter_Result
{
	ctx := (^query_filter_context)(user_context);
	if ctx == nil
	{
		return .Reject;
	}
	if ctx.filter.allow_child == nil
	{
		return .Allow;
	}
	collidable := Collidable_Reference{packed=u32(target_id)};
	if ctx.filter.allow_child(ctx.filter.user_context, collidable, child_index)
	{
		return .Allow;
	}
	return .Reject;
}

@(private)
query_filter_low_level :: #force_inline proc "contextless" (
	filter: Query_Filter,
) -> simulation.Query_Filter_Procedures
{
	if query_filter_is_empty(filter)
	{
		return {};
	}
	return {
		allow_target=query_filter_target_bridge,
		allow_child=query_filter_child_bridge,
	};
}

@(private)
query_world_data :: #force_inline proc "contextless" (
	world: ^World,
) -> (^world_data, Status)
{
	data := world_data_get(world);
	if data == nil
	{
		return nil, .Disposed;
	}
	if data.simulation.state != .Ready
	{
		return nil, .Invalid_Argument;
	}
	if data.pool == nil || data.pool.state != .Ready
	{
		return nil, .Disposed;
	}
	return data, .Ok;
}

// query_output selects a subrange in one Query_Scratch output array
query_output :: #force_inline proc "contextless" (start, capacity: int) -> Query_Output
{
	return {start=i32(start), capacity=i32(capacity)};
}

// query_ray_any constructs one batched any-ray-hit query
query_ray_any :: #force_inline proc "contextless" (
	ray_value: Ray,
	filter: Query_Filter = {},
) -> Query
{
	return {kind=.Ray_Any, ray_data={ray=ray_value, filter=filter}};
}

// query_ray_closest constructs one batched closest-ray-hit query
query_ray_closest :: #force_inline proc "contextless" (
	ray_value: Ray,
	filter: Query_Filter = {},
) -> Query
{
	return {kind=.Ray_Closest, ray_data={ray=ray_value, filter=filter}};
}

// query_ray_all constructs one batched all-ray-hit query
query_ray_all :: #force_inline proc "contextless" (
	ray_value: Ray,
	output: Query_Output,
	filter: Query_Filter = {},
) -> Query
{
	return {kind=.Ray_All, ray_data={ray=ray_value, filter=filter, output=output}};
}

// query_sweep_closest constructs one batched closest-sweep query
query_sweep_closest :: #force_inline proc "contextless" (
	shape: Shape_Handle,
	pose_value: Rigid_Pose,
	velocity_value: Body_Velocity,
	maximum_t: f32,
	filter: Query_Filter = {},
	settings: Sweep_Settings = {},
) -> Query
{
	return {
		kind=.Sweep_Closest,
		sweep_data={
			shape=shape,
			pose=pose_value,
			velocity=velocity_value,
			maximum_t=maximum_t,
			settings=settings,
			filter=filter,
		},
	};
}

// query_overlap_all constructs one batched overlap-all query
query_overlap_all :: #force_inline proc "contextless" (
	shape: Shape_Handle,
	pose_value: Rigid_Pose,
	output: Query_Output,
	filter: Query_Filter = {},
) -> Query
{
	return {
		kind=.Overlap_All,
		overlap_data={shape=shape, pose=pose_value, filter=filter, output=output},
	};
}

// query_volume_all constructs one batched broad-phase volume query
query_volume_all :: #force_inline proc "contextless" (
	bounds: Bounding_Box,
	output: Query_Output,
	filter: Query_Filter = {},
) -> Query
{
	return {kind=.Volume_All, volume_data={bounds=bounds, filter=filter, output=output}};
}

// query_scratch binds caller-owned ray, overlap, and volume hit arrays for query_batch
query_scratch :: #force_inline proc "contextless" (
	ray_hits: []Ray_Hit = nil,
	overlap_hits: []Overlap_Hit = nil,
	volume_hits: []Volume_Hit = nil,
) -> Query_Scratch
{
	return {ray_hits=ray_hits, overlap_hits=overlap_hits, volume_hits=volume_hits};
}

// Sweep_Hit_Proc is the advanced synchronous sweep-hit callback. the callback
// may reduce maximum_t to prune later traversal. it executes on the query caller
Sweep_Hit_Proc :: simulation.Sweep_Query_Hit_Proc;
// Sweep_Zero_Hit_Proc handles an overlap at sweep time zero
Sweep_Zero_Hit_Proc :: simulation.Sweep_Query_Zero_Hit_Proc;
// Sweep_Callbacks is the advanced low-level sweep callback table
Sweep_Callbacks :: simulation.Sweep_Query_Callbacks;
// Sweep_Collector is the advanced caller-owned collector bridge
Sweep_Collector :: simulation.Sweep_Query_Collector;
// resolves current mobility without requiring callers to pack handle bits
body_collidable_reference :: proc "contextless" (world:^World, handle:Body_Handle) -> (Collidable_Reference, Status)
{
	sim: ^simulation.Simulation = world_simulation(world);
	if sim==nil
	{
		return {}, .Disposed;
	}
	loc: simulation.Body_Memory_Location;
	status: Status;
	loc, status = simulation.bodies_resolve(&sim.bodies, handle);
	if status!=.Ok
	{
		return {}, status;
	}
	mobility: Body_Mobility = simulation.body_inertia_mobility(sim.bodies.sets.memory[loc.set_index].dynamics_state.memory[loc.index].inertia.local);
	return simulation.collidable_reference_body(mobility, handle);
}

static_collidable_reference :: proc "contextless" (world:^World, handle:Static_Handle) -> (Collidable_Reference, Status)
{
	sim: ^simulation.Simulation = world_simulation(world);
	if sim==nil
	{
		return {}, .Disposed;
	}
	status: Status;
	_, status = simulation.statics_resolve(&sim.statics, handle);
	if status!=.Ok
	{
		return {}, status;
	}
	return simulation.collidable_reference_static(handle);
}

// a successful miss is Separated/Ok, not Not_Found. only nonnegative contact
// depths count. speculative contacts are excluded. no all-hit array is built
Overlap_State :: simulation.Overlap_Query_State;
