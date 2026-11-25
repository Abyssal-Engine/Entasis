package destruction_tests

import "base:runtime"
import "core:mem"
import destruction "entasis:destruction"
import "core:testing"
import physics "entasis:physics"
import cooking "entasis:cooking"
import memory "entasis:memory"
import simulation "entasis:internal/simulation"

Revision_World_Growth_Probe :: struct
{
	backing: mem.Allocator,
	denied_block, denials: int,
}

revision_world_growth_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int, old_memory: rawptr, old_size: int,
	location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	probe: ^Revision_World_Growth_Probe = (^Revision_World_Growth_Probe)(data);
	if (mode == .Alloc || mode == .Alloc_Non_Zeroed) && alignment == memory.BUFFER_POOL_BLOCK_ALIGNMENT &&
		probe.denied_block > 0 && size == probe.denied_block
	{
		probe.denials += 1;
		return nil, .Out_Of_Memory;
	}
	return probe.backing.procedure(probe.backing.data, mode, size, alignment, old_memory, old_size, location);
}

// hold only already-backed free spans. leave the admitted spans available
// when the witness must fail on the next acquisition within a batch
member_fracture_hold_pool_slots :: proc (
	t: ^testing.T, pool: ^memory.Buffer_Pool, power, leave: int,
) -> []memory.Buffer(u8)
{
	available, status := memory.buffer_pool_available_slot_count(pool, power);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok) || !testing.expect(t, available >= leave)
	{
		return nil;
	}
	held: []memory.Buffer(u8) = make([]memory.Buffer(u8), available - leave);
	for &buffer in held
	{
		buffer, status = memory.buffer_pool_take_for_power(pool, power);
		if !testing.expect_value(t, status, memory.Memory_Status.Ok)
		{
			break;
		}
	}
	return held;
}

member_fracture_return_pool_slots :: proc (t: ^testing.T, pool: ^memory.Buffer_Pool, held: []memory.Buffer(u8))
{
	for &buffer in held
	{
		if buffer.memory != nil
		{
			testing.expect_value(t, memory.buffer_pool_return(pool, &buffer), memory.Memory_Status.Ok);
		}
	}
	delete(held);
}

member_fracture_expect_sleeping_source :: proc (
	t: ^testing.T, f: ^Revision_Lifecycle_Fixture, body: physics.Body_Handle, before: physics.Body_State, active_count: int,
)
{
	sleeping, sleep_status := physics.body_is_sleeping(&f.world, body);
	testing.expect_value(t, sleep_status, physics.Status.Ok);
	testing.expect(t, sleeping);
	after, body_status := physics.body_get(&f.world, body);
	testing.expect_value(t, body_status, physics.Status.Ok);
	testing.expect_value(t, after, before);
	route, route_status := destruction.session_body_identity(&f.session, body);
	testing.expect_value(t, route_status, destruction.Session_Status.Ok);
	testing.expect_value(t, route, f.root);
	object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
	testing.expect_value(t, object.cluster.instances[0].asset, &f.asset);
	testing.expect_value(t, object.cluster.instances[0].bond_health[0], f.asset.bonds[0].strength);
	testing.expect_value(t, len(destruction.session_changes(&f.session)), 0);
	view, view_status := physics.active_body_view(&f.world);
	testing.expect_value(t, view_status, physics.Status.Ok);
	testing.expect_value(t, view.count, active_count);
}

member_fracture_test_registered_box_core :: proc (
	t: ^testing.T, world: ^physics.World, shape: physics.Shape_Handle,
) -> f64
{
	hull, status := physics.shape_borrow_typed(world, shape, physics.Convex_Hull);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return -1;
	}
	minimum: [3]f64 = {max(f64), max(f64), max(f64)};
	maximum: [3]f64 = -minimum;
	for index in 0 ..< int(hull.point_count)
	{
		point: physics.Vector3 = physics.convex_hull_get_point(hull, index);
		coordinates: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
		for axis in 0 ..< 3
		{
			minimum[axis] = min(minimum[axis], coordinates[axis]);
			maximum[axis] = max(maximum[axis], coordinates[axis]);
		}
	}
	// the axis-aligned fixture makes its vertex extrema the six face offsets
	return min(-minimum.x, -minimum.y, -minimum.z, maximum.x, maximum.y, maximum.z);
}

member_fracture_test_sleeping_native_refusals :: proc (t: ^testing.T)
{
	// a real hull import and a later per-body constraint-list allocation
	// exercise distinct refusals on sleeping parents
	for added_prefix in 0 ..< 2
	{
		probe: Asset_Allocation_Probe = {backing=context.allocator};
		world_allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
		world_pool: memory.Buffer_Pool;
		if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&world_pool, world_allocator, 128), memory.Memory_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, memory.buffer_pool_dispose(&world_pool), memory.Memory_Status.Ok);
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, world_pool=&world_pool), destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&f.session, f.root);
		bodies: [1]physics.Body_Handle = {body};
		if !testing.expect_value(t, physics.bodies_sleep_group(&f.world, bodies[:]), physics.Status.Ok)
		{
			return;
		}
		before, _ := physics.body_get(&f.world, body);
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=10}, {normal={-1, 0, 0}, offset=10},
			{normal={0, 1, 0}, offset=10}, {normal={0, -1, 0}, offset=10},
		};
		held: []memory.Buffer(u8);
		defer member_fracture_return_pool_slots(t, &world_pool, held);
		if added_prefix == 0
		{
			planes[0].offset = 0.53;
		}
		else
		{
			native, status := physics.world_borrow_simulation(&f.world);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			native.bodies.minimum_constraint_capacity_per_body = 4097;
			power, power_status := memory.buffer_pool_power_for_count(simulation.Body_Constraint_Reference, 4097);
			if !testing.expect_value(t, power_status, memory.Memory_Status.Ok) ||
				!testing.expect_value(t, memory.buffer_pool_ensure_available_slot_count(&world_pool, power, 1), memory.Memory_Status.Ok)
			{
				return;
			}
			held = member_fracture_hold_pool_slots(t, &world_pool, power, 1);
		}
		request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=45, cohesion_strength_per_area=4};
		sequence, status := destruction.session_submit_member_fracture(&f.session, f.root, request, member_fracture_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		probe.requests, probe.fail_at = 0, 1;
		count, commit_status := destruction.session_commit(&f.session, 1);
		probe.fail_at = 0;
		if !testing.expect(t, probe.requests > 0) || !testing.expect_value(t, count, 0) ||
			!testing.expect_value(t, commit_status, destruction.Session_Status.Capacity_Missing)
		{
			return;
		}
		result: destruction.Commit_Result = f.session.last_commit_result;
		if added_prefix == 0
		{
			testing.expect_value(t, result, destruction.Commit_Result{});
			object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
			revision: ^destruction.Session_Revision = object.revision.memory;
			testing.expect_value(t, revision.successor.memory[0].stage.cause, physics.Status.Capacity_Missing);
		}
		else
		{
			testing.expect_value(t, result.status, destruction.Commit_Status.Structural_Failure);
			testing.expect_value(t, result.cause, physics.Status.Capacity_Missing);
			testing.expect_value(t, result.added, i32(1));
		}
		member_fracture_expect_sleeping_source(t, &f, body, before, 0);
		count, commit_status = destruction.session_commit(&f.session, 1);
		changes: []destruction.Session_Change = destruction.session_changes(&f.session);
		if !testing.expect_value(t, commit_status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1) ||
			!testing.expect_value(t, len(changes), 1)
		{
			return;
		}
		testing.expect_value(t, changes[0].sequence, sequence);
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
	}
}

member_fracture_test_sleeping_commit :: proc (t: ^testing.T)
{
	probe: Revision_World_Growth_Probe = {backing=context.allocator};
	world_allocator: mem.Allocator = {procedure=revision_world_growth_allocator, data=&probe};
	world_pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&world_pool, world_allocator, 128), memory.Memory_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, memory.buffer_pool_dispose(&world_pool), memory.Memory_Status.Ok);
	f: Revision_Lifecycle_Fixture;
	defer revision_lifecycle_destroy(t, &f);
	if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, world_pool=&world_pool), destruction.Session_Status.Ok)
	{
		return;
	}
	body, _ := destruction.session_body(&f.session, f.root);
	sleeping: [1]physics.Body_Handle = {body};
	if !testing.expect_value(t, physics.bodies_sleep_group(&f.world, sleeping[:]), physics.Status.Ok)
	{
		return;
	}
	before, _ := physics.body_get(&f.world, body);
	blocker, physics_status := physics.body_add(&f.world, before);
	if !testing.expect_value(t, physics_status, physics.Status.Ok)
	{
		return;
	}
	defer if blocker != physics.body_handle_invalid()
	{
		testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok);
	}
	filler, filler_status := physics.body_add(&f.world, physics.body_shapeless(before.local_inertia, physics.pose({})));
	if !testing.expect_value(t, filler_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.body_remove(&f.world, filler), physics.Status.Ok);
	native, native_status := physics.world_borrow_simulation(&f.world);
	if !testing.expect_value(t, native_status, physics.Status.Ok) ||
		!testing.expect_value(t, simulation.body_set_resize_capacity(&native.bodies.sets.memory[0], 4,
			int(native.bodies.minimum_constraint_capacity_per_body), &world_pool), physics.Status.Ok)
	{
		return;
	}
	// four active rows fit both replacement bodies but exclude the parent
	power, power_status := memory.buffer_pool_power_for_count(physics.Body_Dynamics, 5);
	if !testing.expect_value(t, power_status, memory.Memory_Status.Ok)
	{
		return;
	}
	held := member_fracture_hold_pool_slots(t, &world_pool, power, 0);
	defer member_fracture_return_pool_slots(t, &world_pool, held);
	planes: [4]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}, offset=10}, {normal={-1, 0, 0}, offset=10},
		{normal={0, 1, 0}, offset=10}, {normal={0, -1, 0}, offset=10},
	};
	request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=43, cohesion_strength_per_area=4};
	_, status := destruction.session_submit_member_fracture(&f.session, f.root, request, member_fracture_test_limits());
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
	{
		return;
	}
	probe.denied_block = world_pool.pools[power].block_size;
	count: int;
	count, status = destruction.session_commit(&f.session, 1);
	probe.denied_block = 0;
	if !testing.expect(t, probe.denials > 0) || !testing.expect_value(t, count, 0) ||
		!testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing)
	{
		return;
	}
	testing.expect_value(t, f.session.last_commit_result.status, destruction.Commit_Status.Structural_Failure);
	testing.expect_value(t, f.session.last_commit_result.added, i32(2));
	member_fracture_expect_sleeping_source(t, &f, body, before, 2);
	count, status = destruction.session_commit(&f.session, 1);
	changes: []destruction.Session_Change = destruction.session_changes(&f.session);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1) ||
		!testing.expect_value(t, len(changes), 1)
	{
		return;
	}
	testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
	testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Cleanup_Blocked);
	for token in changes[0].children
	{
		successor, body_status := destruction.session_body(&f.session, token);
		routed, route_status := destruction.session_body_identity(&f.session, successor);
		testing.expect_value(t, body_status, destruction.Session_Status.Ok);
		testing.expect_value(t, route_status, destruction.Session_Status.Ok);
		testing.expect_value(t, routed, token);
	}
	testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok);
	blocker = physics.body_handle_invalid();
	testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
}

Fixed_Overlap_Growth :: enum
{
	Body_Dynamics,
	Leaf_Scratch,
}

member_fracture_test_sleeping_fixed_overlap :: proc (t: ^testing.T, growth: Fixed_Overlap_Growth)
{
	probe: Revision_World_Growth_Probe = {backing=context.allocator};
	allocator: mem.Allocator = {procedure=revision_world_growth_allocator, data=&probe};
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool, allocator, 128), memory.Memory_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
	f: Revision_Lifecycle_Fixture;
	defer revision_lifecycle_destroy(t, &f);
	if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, anchor=.World, world_pool=&pool),
		destruction.Session_Status.Ok)
	{
		return;
	}
	parent, _ := destruction.session_body(&f.session, f.root);
	sphere_value: physics.Sphere = physics.sphere(0.1);
	sphere, shape_status := physics.shape_add(&f.world, sphere_value);
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.shape_remove(&f.world, sphere), physics.Status.Ok);
	inertia, inertia_status := physics.shape_inertia(sphere_value, 1);
	if !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	pivot: physics.Vector3 = {1.08, 1.08, 0};
	partner, partner_status := physics.body_add(&f.world,
		physics.body_dynamic(sphere, inertia, physics.pose(pivot), activity=physics.body_activity(0.1, 1)));
	if !testing.expect_value(t, partner_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.body_remove(&f.world, partner), physics.Status.Ok);
	joint, joint_status := physics.constraint_add_2(&f.world, parent, partner,
		physics.Ball_Socket{local_offset_a=pivot, spring_settings=physics.spring_settings(30, 1)});
	if !testing.expect_value(t, joint_status, physics.Status.Ok)
	{
		return;
	}
	defer if joint != physics.constraint_handle_invalid()
	{
		testing.expect_value(t, physics.constraint_remove(&f.world, joint), physics.Status.Ok);
	}
	if !testing.expect_value(t, physics.body_set_activity(&f.world, parent, physics.body_activity(0.1, 1)), physics.Status.Ok)
	{
		return;
	}
	for _ in 0 ..< 8
	{
		if !testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok)
		{
			return;
		}
		sleeping, _ := physics.body_is_sleeping(&f.world, parent);
		if sleeping
		{
			break;
		}
	}
	parent_sleeping, parent_sleep_status := physics.body_is_sleeping(&f.world, parent);
	partner_sleeping, partner_sleep_status := physics.body_is_sleeping(&f.world, partner);
	joint_before, inspect_status := physics.constraint_inspect(&f.world, joint);
	if !testing.expect(t, parent_sleep_status == .Ok && parent_sleeping && partner_sleep_status == .Ok && partner_sleeping) ||
		!testing.expect_value(t, inspect_status, physics.Status.Ok) ||
		!testing.expect_value(t, joint_before.state, physics.Constraint_State.Inactive)
	{
		return;
	}
	before, _ := physics.body_get(&f.world, parent);
	parent_bounds, _ := physics.body_bounds(&f.world, parent);
	partner_bounds, _ := physics.body_bounds(&f.world, partner);
	testing.expect(t, partner_bounds.min.x < parent_bounds.max.x && partner_bounds.min.y < parent_bounds.max.y);

	// the body-column case uses one three-body island. the scratch case
	// needs two separate islands so an ID remains after the first wake
	other_positions: [3]physics.Vector3 = {{-1.08, 1.08, 0}, {-1.08, -1.08, 0}, {1.08, -1.08, 0}};
	invalid: physics.Body_Handle = physics.body_handle_invalid();
	others: [3]physics.Body_Handle = {invalid, invalid, invalid};
	neighbor_count: int = 2 if growth == .Leaf_Scratch else len(others);
	defer for other in others
	{
		if other != invalid
		{
			testing.expect_value(t, physics.body_remove(&f.world, other), physics.Status.Ok);
		}
	}
	for position, index in other_positions[:neighbor_count]
	{
		other, other_status := physics.body_add(&f.world, physics.body_dynamic(sphere, inertia, physics.pose(position)));
		if !testing.expect_value(t, other_status, physics.Status.Ok)
		{
			return;
		}
		others[index] = other;
	}
	if growth == .Leaf_Scratch
	{
		for index in 0 ..< neighbor_count
		{
			if !testing.expect_value(t, physics.bodies_sleep_group(&f.world, others[index:index + 1]), physics.Status.Ok)
			{
				return;
			}
		}
	}
	else if !testing.expect_value(t, physics.bodies_sleep_group(&f.world, others[:]), physics.Status.Ok)
	{
		return;
	}
	leaf_capacity :: 16;
	// leave room for two temporary children and the first neighboring island
	fillers: [leaf_capacity - 3]physics.Body_Handle;
	filler_count: int;
	defer for body in fillers[:filler_count]
	{
		testing.expect_value(t, physics.body_remove(&f.world, body), physics.Status.Ok);
	}
	if growth == .Leaf_Scratch
	{
		for index in 0 ..< len(fillers)
		{
			position: physics.Vector3 = {4 + f32(index), 0, 0};
			body, body_status := physics.body_add(&f.world, physics.body_dynamic(sphere, inertia, physics.pose(position)));
			if !testing.expect_value(t, body_status, physics.Status.Ok)
			{
				return;
			}
			fillers[index] = body;
			filler_count += 1;
		}
	}
	native, native_status := physics.world_borrow_simulation(&f.world);
	if !testing.expect_value(t, native_status, physics.Status.Ok)
	{
		return;
	}
	parent_location, _ := simulation.bodies_resolve(&native.bodies, parent);
	partner_location, _ := simulation.bodies_resolve(&native.bodies, partner);
	neighbor_location, _ := simulation.bodies_resolve(&native.bodies, others[0]);
	active_capacity: int = 32 if growth == .Leaf_Scratch else 4;
	if !testing.expect(t, parent_location.set_index > 0 && parent_location.set_index == partner_location.set_index &&
		parent_location.set_index < neighbor_location.set_index) ||
		!testing.expect_value(t, simulation.body_set_resize_capacity(&native.bodies.sets.memory[0], active_capacity,
			int(native.bodies.minimum_constraint_capacity_per_body), &pool), physics.Status.Ok)
	{
		return;
	}
	if growth == .Leaf_Scratch
	{
		second_location, _ := simulation.bodies_resolve(&native.bodies, others[1]);
		if !testing.expect(t, neighbor_location.set_index < second_location.set_index) ||
			!testing.expect_value(t, simulation.broad_phase_resize(&native.broad_phase, leaf_capacity, leaf_capacity,
				int(native.allocation_sizes.broad_phase_candidates)), physics.Status.Ok) ||
			!testing.expect_value(t, native.broad_phase.active_tree.leaf_count, len(fillers)) ||
			!testing.expect_value(t, int(native.broad_phase.leaf_scratch.length), int(leaf_capacity))
		{
			return;
		}
		// both child adds must fit their per-body lists before scratch growth
		list_power, list_status := memory.buffer_pool_power_for_count(simulation.Body_Constraint_Reference,
			int(native.bodies.minimum_constraint_capacity_per_body));
		if !testing.expect_value(t, list_status, memory.Memory_Status.Ok) ||
			!testing.expect_value(t, memory.buffer_pool_ensure_available_slot_count(&pool, list_power, 2), memory.Memory_Status.Ok)
		{
			return;
		}
	}
	planes: [4]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}, offset=10}, {normal={-1, 0, 0}, offset=10},
		{normal={0, 1, 0}, offset=10}, {normal={0, -1, 0}, offset=10},
	};
	request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=46, cohesion_strength_per_area=4};
	sequence, status := destruction.session_submit_member_fracture(&f.session, f.root, request, member_fracture_test_limits());
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
	{
		return;
	}
	count, commit_status := destruction.session_commit(&f.session, 1);
	testing.expect_value(t, commit_status, destruction.Session_Status.Pending);
	testing.expect_value(t, count, 0);
	testing.expect_value(t, f.session.last_commit_result.status, destruction.Commit_Status.External_Constraint);
	testing.expect_value(t, f.session.last_commit_result.added, i32(0));
	member_fracture_expect_sleeping_source(t, &f, parent, before, filler_count);
	power, power_status := memory.buffer_pool_power_for_count(physics.Body_Dynamics, 5);
	if growth == .Leaf_Scratch
	{
		power, power_status = memory.buffer_pool_power_for_count(i32, leaf_capacity + 1);
	}
	if !testing.expect_value(t, power_status, memory.Memory_Status.Ok)
	{
		return;
	}
	held := member_fracture_hold_pool_slots(t, &pool, power, 0);
	defer member_fracture_return_pool_slots(t, &pool, held);
	probe.denied_block = pool.pools[power].block_size;
	count, commit_status = destruction.session_commit(&f.session, 1, .Detach_And_Report);
	probe.denied_block = 0;
	if !testing.expect(t, probe.denials > 0) || !testing.expect_value(t, commit_status, destruction.Session_Status.Capacity_Missing) ||
		!testing.expect_value(t, count, 0)
	{
		return;
	}
	testing.expect_value(t, f.session.last_commit_result.status, destruction.Commit_Status.Structural_Failure);
	testing.expect_value(t, f.session.last_commit_result.added, i32(2));
	member_fracture_expect_sleeping_source(t, &f, parent, before, filler_count);
	for other in others[:neighbor_count]
	{
		neighbor_sleeping, neighbor_status := physics.body_is_sleeping(&f.world, other);
		testing.expect(t, neighbor_status == .Ok && neighbor_sleeping);
	}
	if growth == .Leaf_Scratch
	{
		testing.expect_value(t, int(native.broad_phase.leaf_scratch.length), int(leaf_capacity));
	}
	partner_sleeping, partner_sleep_status = physics.body_is_sleeping(&f.world, partner);
	testing.expect(t, partner_sleep_status == .Ok && partner_sleeping);
	joint_after, joint_after_status := physics.constraint_inspect(&f.world, joint);
	testing.expect_value(t, joint_after_status, physics.Status.Ok);
	testing.expect_value(t, joint_after, joint_before);
	count, commit_status = destruction.session_commit(&f.session, 1, .Detach_And_Report);
	changes: []destruction.Session_Change = destruction.session_changes(&f.session);
	if !testing.expect_value(t, commit_status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1) ||
		!testing.expect_value(t, len(changes), 1)
	{
		return;
	}
	testing.expect_value(t, changes[0].sequence, sequence);
	testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
	output: ^destruction.Replacement_Output = changes[0].output;
	if !testing.expect(t, output != nil) || !testing.expect_value(t, output.detached_count, i32(1))
	{
		return;
	}
	joint_before.state = .Active;
	testing.expect_value(t, output.detached[0], joint_before);
	_, joint_status = physics.constraint_inspect(&f.world, joint);
	testing.expect_value(t, joint_status, physics.Status.Not_Found);
	joint = physics.constraint_handle_invalid();
	partner_active, partner_active_status := physics.body_is_active(&f.world, partner);
	testing.expect(t, partner_active_status == .Ok && partner_active);
	for other in others[:neighbor_count]
	{
		neighbor_active, neighbor_status := physics.body_is_active(&f.world, other);
		testing.expect(t, neighbor_status == .Ok && neighbor_active);
	}
	if growth == .Leaf_Scratch
	{
		testing.expect(t, int(native.broad_phase.leaf_scratch.length) > leaf_capacity);
	}
	testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
}
