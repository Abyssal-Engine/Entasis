// derived from BEPUphysics2 by Ross Nordby.
// ported to Odin and substantially modified for Entasis.
// see LICENSE and NOTICE
package simulation

import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"


Query_Collection_Mode :: enum u8
{
	Earliest,
	All,
}

Query_Filter_Result :: enum u8
{
	Reject,
	Allow,
}

Query_Allow_Target_Proc :: #type proc "contextless" (
	user_context: rawptr, target_id: i32,
) -> Query_Filter_Result;
Query_Allow_Child_Proc :: #type proc "contextless" (
	user_context: rawptr, target_id, child_index: i32,
) -> Query_Filter_Result;
Query_Filter_Procedures :: struct
{
	allow_target: Query_Allow_Target_Proc,
	allow_child:  Query_Allow_Child_Proc,
}

Shape_Query_Target :: struct
{
	shape:     Typed_Index,
	pose:      Rigid_Pose,
	target_id: i32,
}

Query_Target_Resolve_Proc :: #type proc "contextless" (
	user_context: rawptr, leaf_index: int,
) -> (Shape_Query_Target, Physics_Status);
Query_Target_Resolver :: struct
{
	user_context: rawptr,
	resolve:      Query_Target_Resolve_Proc,
}

Query_Buffer_Target_Context :: struct
{
	targets: memory.Buffer(Shape_Query_Target),
}

query_buffer_target_resolve :: proc "contextless" (
	user_context: rawptr, leaf_index: int,
) -> (Shape_Query_Target, Physics_Status)
{
	resolver_context := (^Query_Buffer_Target_Context)(user_context);
	if resolver_context == nil || leaf_index < 0 || leaf_index >= int(resolver_context.targets.length)
	{
		return {}, .Invalid_Argument;
	}
	return resolver_context.targets.memory[leaf_index], .Ok;
}

query_target_resolver_valid :: proc "contextless" (resolver: Query_Target_Resolver) -> Reference_State
{
	if resolver.resolve == nil
	{
		return .Missing;
	}
	return .Present;
}

query_filter_target :: proc "contextless" (
	procedures: Query_Filter_Procedures, user_context: rawptr, target_id: i32,
) -> Query_Filter_Result
{
	if procedures.allow_target == nil
	{
		return .Allow;
	}
	return procedures.allow_target(user_context, target_id);
}

query_filter_child :: proc "contextless" (
	procedures: Query_Filter_Procedures, user_context: rawptr, target_id, child_index: i32,
) -> Query_Filter_Result
{
	if procedures.allow_child == nil
	{
		return .Allow;
	}
	return procedures.allow_child(user_context, target_id, child_index);
}

Ray_Query_Hit :: struct
{
	t:           f32,
	location:    math.Vector3,
	normal:      math.Vector3,
	target_id:   i32,
	child_index: i32,
	ray_id:      i32,
}

// each engine-owned ray request has its own completion. a failure ends that
// request without publishing an earlier hit or skipping later rays
Ray_Query_Batch_Completion :: struct
{
	hit: Ray_Query_Hit,
	status: Physics_Status,
	presence: Reference_State,
}

Ray_Query_Hit_Proc :: #type proc "contextless" (
	user_context: rawptr, ray: Tree_Ray, hit: ^Ray_Query_Hit, maximum_t: ^f32,
) -> Physics_Status;
Ray_Query_Callbacks :: struct
{
	filter:       Query_Filter_Procedures,
	hit:          Ray_Query_Hit_Proc,
	user_context: rawptr,
}

Ray_Query_Delivery :: enum u8
{
	Stored,
	Callback,
}

Ray_Query_Collector :: struct
{
	hits:      memory.Buffer(Ray_Query_Hit),
	count:     int,
	mode:      Query_Collection_Mode,
	delivery:  Ray_Query_Delivery,
	callbacks: Ray_Query_Callbacks,
}

Overlap_Query_Hit :: struct
{
	target_id: i32,
	manifold:  Manifold_Result,
}

Overlap_Query_Collector :: struct
{
	hits:         memory.Buffer(Overlap_Query_Hit),
	count:        int,
	filter:       Query_Filter_Procedures,
	user_context: rawptr,
}

Query_Overlap_Batcher_State :: enum u8
{
	Uninitialized,
	Ready,
	Disposed,
}

Query_Overlap_Batcher :: struct
{
	collision:        ^Collision_Batcher,
	narrow:           ^Narrow_Phase,
	collector:        ^Overlap_Query_Collector,
	current_target_id: i32,
	state:            Query_Overlap_Batcher_State,
}

Volume_Query_Hit :: struct
{
	target_id: i32,
}

Volume_Query_Collector :: struct
{
	hits:         memory.Buffer(Volume_Query_Hit),
	count:        int,
	filter:       Query_Filter_Procedures,
	user_context: rawptr,
}

Sweep_Query_Hit :: struct
{
	target_id: i32,
	sweep:     Sweep_Result,
}

Sweep_Query_Hit_Proc :: #type proc "contextless" (
	user_context: rawptr, hit: ^Sweep_Query_Hit, maximum_t: ^f32,
) -> Physics_Status;
Sweep_Query_Zero_Hit_Proc :: #type proc "contextless" (
	user_context: rawptr, target_id: i32, maximum_t: ^f32,
) -> Physics_Status;
Sweep_Query_Callbacks :: struct
{
	filter:       Query_Filter_Procedures,
	hit:          Sweep_Query_Hit_Proc,
	hit_at_zero:  Sweep_Query_Zero_Hit_Proc,
	user_context: rawptr,
}

Sweep_Query_Collector :: struct
{
	hits:      memory.Buffer(Sweep_Query_Hit),
	count:     int,
	mode:      Query_Collection_Mode,
	callbacks: Sweep_Query_Callbacks,
}

Wide_Ray_Query :: struct
{
	rays:       [wide.PRODUCTION_LANE_COUNT]Tree_Ray,
	lane_count: int,
}

Wide_Ray_Result :: struct
{
	hits:   [wide.PRODUCTION_LANE_COUNT]Shape_Ray_Hit,
	status: [wide.PRODUCTION_LANE_COUNT]Physics_Status,
}

Ray_Batcher_State :: enum u8
{
	Uninitialized,
	Ready,
}

Ray_Batcher_Request :: struct
{
	target: Shape_Query_Target,
	ray:    Tree_Ray,
	ray_id: i32,
}

Ray_Batcher :: struct
{
	requests: memory.Buffer(Ray_Batcher_Request),
	pool:     ^memory.Buffer_Pool,
	count:    int,
	state:    Ray_Batcher_State,
}
