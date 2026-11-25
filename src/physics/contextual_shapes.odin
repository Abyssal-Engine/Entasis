package physics

import memory "entasis:memory"

import "base:intrinsics"
import "core:mem"
import simulation "entasis:internal/simulation"

// Shape_Access is a borrowed callback-local, read-only child access scope.
// it exposes no simulation storage, collector, scratch pool or mutation API
Shape_Access :: simulation.Shape_Access;
Shape_Access_Value :: simulation.Shape_Access_Value;
shape_access_resolve :: simulation.shape_access_resolve;
shape_access_compute_bounds :: simulation.shape_access_compute_bounds;
shape_access_compute_inertia :: simulation.shape_access_compute_inertia;
shape_access_ray_test :: simulation.shape_access_ray_test;
shape_access_support :: simulation.shape_access_support;
shape_access_sweep_support :: simulation.shape_access_sweep_support;
Contextual_Shape_Bounds_Proc :: simulation.Contextual_Shape_Bounds_Proc;
Contextual_Shape_Inertia_Proc :: simulation.Contextual_Shape_Inertia_Proc;
Contextual_Shape_Ray_Proc :: simulation.Contextual_Shape_Ray_Proc;
Contextual_Shape_Support_Proc :: simulation.Contextual_Shape_Support_Proc;
Contextual_Shape_Dispose_Proc :: simulation.Contextual_Shape_Dispose_Proc;
Contextual_Custom_Shape_Registration :: struct
{
	expected_type_id: Shape_Type_ID,
	size, alignment: int,
	batch_type: Shape_Batch_Type,
	user_context: rawptr,
	bounds: Contextual_Shape_Bounds_Proc,
	inertia: Contextual_Shape_Inertia_Proc,
	ray: Contextual_Shape_Ray_Proc,
	support: Contextual_Shape_Support_Proc,
	sweep_support: Contextual_Shape_Support_Proc,
	dispose: Contextual_Shape_Dispose_Proc,
}

custom_shape_registration_contextual :: #force_inline proc "contextless" (
	$T: typeid, batch_type: Shape_Batch_Type, user_context: rawptr,
	bounds: Contextual_Shape_Bounds_Proc, inertia: Contextual_Shape_Inertia_Proc,
	ray: Contextual_Shape_Ray_Proc, support: Contextual_Shape_Support_Proc,
	sweep_support: Contextual_Shape_Support_Proc = nil,
	dispose: Contextual_Shape_Dispose_Proc = simulation.shape_contextual_no_dispose,
	expected_type_id: Shape_Type_ID = SHAPE_TYPE_INVALID,
) -> Contextual_Custom_Shape_Registration
{
	resolved_sweep: Contextual_Shape_Support_Proc = sweep_support;
	if resolved_sweep == nil
	{
		resolved_sweep = support;
	}
	return {
		expected_type_id=expected_type_id, size=size_of(T), alignment=align_of(T),
		batch_type=batch_type, user_context=user_context, bounds=bounds,
		inertia=inertia, ray=ray, support=support, sweep_support=resolved_sweep, dispose=dispose,
	};
}

@(private)
contextual_shape_record :: struct
{
	next: ^contextual_shape_record,
	binding: simulation.Contextual_Shape_Binding,
}

@(private)
contextual_shape_records_release :: proc (data: ^world_data) -> Status
{
	result: Status = Status.Ok;
	record: ^contextual_shape_record = data.contextual_shapes;
	data.contextual_shapes = nil;
	for record != nil
	{
		next: ^contextual_shape_record = record.next;
		if memory.allocation_free(record, size_of(contextual_shape_record), align_of(contextual_shape_record), data.allocator, data.allocation_scope) != .None
		{
			result = .Invalid_Argument;
		}
		record = next;
	}
	return result;
}

// copies the table into stable world-owned storage. user_context stays borrowed
// through destruction. register before the first step. payloads are unmodified,
// with supported alignment up to the pool's 128-byte guarantee. native shapes
// retain their existing registration structures and callback signatures
custom_shape_register_contextual :: proc (
	world: ^World, registration: Contextual_Custom_Shape_Registration,
) -> (Shape_Type_ID, Status)
{
	data: ^world_data;
	simulation_value: ^simulation.Simulation;
	status: Status;
	data, simulation_value, status = extension_world_ready(world);
	if status != .Ok
	{
		return SHAPE_TYPE_INVALID, status;
	}
	if simulation_value.step_index != 0
	{
		return SHAPE_TYPE_INVALID, .Invalid_Argument;
	}
	registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(simulation_value);
	if registry == nil
	{
		return SHAPE_TYPE_INVALID, .Disposed;
	}
	if registration.expected_type_id != SHAPE_TYPE_INVALID &&
	registration.expected_type_id != Shape_Type_ID(registry.registered_type_count)
	{
		return SHAPE_TYPE_INVALID, .Invalid_Description;
	}
	binding: simulation.Contextual_Shape_Binding = simulation.Contextual_Shape_Binding{
		user_context=registration.user_context, bounds=registration.bounds,
		inertia=registration.inertia, ray=registration.ray, support=registration.support,
		sweep_support=registration.sweep_support, dispose=registration.dispose,
	};
	metadata: simulation.Contextual_Shape_Type_Metadata = simulation.Contextual_Shape_Type_Metadata{
		size=registration.size, alignment=registration.alignment,
		batch_type=registration.batch_type, binding=&binding,
	};
	status = simulation.shape_registry_validate_contextual(registry, metadata);
	if status != .Ok
	{
		return SHAPE_TYPE_INVALID, status;
	}
	memory_value: rawptr;
	error: mem.Allocator_Error;
	memory_value, error = mem.alloc(size_of(contextual_shape_record), align_of(contextual_shape_record), data.allocator);
	if error != .None || memory_value == nil
	{
		return SHAPE_TYPE_INVALID, .Capacity_Missing;
	}
	record: ^contextual_shape_record = (^contextual_shape_record)(memory_value);
	intrinsics.mem_zero(record, size_of(contextual_shape_record));
	record.binding = binding;
	metadata.binding = &record.binding;
	type_id: i32;
	register_status: simulation.Physics_Status;
	type_id, register_status = simulation.shape_registry_register_contextual(registry, metadata);
	if register_status != .Ok
	{
		_ = memory.allocation_free(record, size_of(contextual_shape_record), align_of(contextual_shape_record), data.allocator, data.allocation_scope);
		return SHAPE_TYPE_INVALID, register_status;
	}
	record.next = data.contextual_shapes;
	data.contextual_shapes = record;
	return Shape_Type_ID(type_id), .Ok;
}
