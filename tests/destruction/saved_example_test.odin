package destruction_tests

import "base:intrinsics"
import "core:mem"
import "core:testing"
import recipe_example "entasis_examples:api/destruction_cook"
import loaded_example "entasis_examples:api/destruction_prefractured"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

asset_load_test_recipe :: proc (t: ^testing.T) -> []byte
{
	fixture: recipe_example.Recipe_Example;
	testing.expect_value(t, recipe_example.recipe_example_build(&fixture), physics.Status.Ok);
	bytes: []byte;
	status: physics.Status;
	bytes, status = recipe_example.recipe_example_encode(&fixture.recipe);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, recipe_example.recipe_example_destroy(&fixture), physics.Status.Ok);
	return bytes;
}

@(test)
saved_destructible_loads_breaks_and_cleans_up :: proc (t: ^testing.T)
{
	bytes: []byte = asset_load_test_recipe(t);
	defer delete(bytes);
	for workers in ([3]i32{1, 2, 4})
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		copy_bytes: []byte = make([]byte, len(bytes));
		intrinsics.mem_copy_non_overlapping(raw_data(copy_bytes), raw_data(bytes), min(len(copy_bytes), len(bytes)) * size_of((bytes)[0]));
		c: loaded_example.Loaded_Case;
		status: physics.Status = loaded_example.loaded_case_create(&c, copy_bytes, workers, mem.tracking_allocator(&tracking));
		delete(copy_bytes);
		if !testing.expectf(t, status == .Ok, "create operation=%s status=%v", c.operation, status)
		{
			_ = loaded_example.loaded_case_destroy(&c);
			mem.tracking_allocator_destroy(&tracking);
			return;
		}
		testing.expect_value(t, c.initial_components, 2);
		testing.expect_value(t, len(c.bundle.hulls), 8);
		testing.expect_value(t, len(c.bundle.asset.bonds), 4);
		testing.expect_value(t, c.bundle.asset.support_chunk_count, i32(5));
		old: [2]physics.Body_State;
		for &body, index in old
		{
			body, status = physics.body_get(&c.world, c.mapping.entries[index].body);
			testing.expect_value(t, status, physics.Status.Ok);
		}
		status = loaded_example.loaded_case_break(&c);
		if !testing.expectf(t, status == .Ok, "break operation=%s status=%v", c.operation, status)
		{
			_ = loaded_example.loaded_case_destroy(&c);
			mem.tracking_allocator_destroy(&tracking);
			return;
		}
		testing.expect_value(t, c.replacements, 2);
		testing.expect_value(t, c.instances[0].component_count, i32(5));
		mass: f64;
		for component: int = 0; component < 5; component += 1
		{
			range: destruction.Component_Range = c.instances[0].components[component];
			testing.expect_value(t, range.count, i32(1));
			member: int = int(c.instances[0].component_members[int(range.start)]);
			chunk: destruction.Chunk = c.bundle.asset.chunks[member];
			body: physics.Body_State;
			body, status = physics.body_get(&c.world, c.mapping.entries[component].body);
			testing.expect_value(t, status, physics.Status.Ok);
			mass += 1 / f64(body.local_inertia.inverse_mass);
			testing.expect(t, abs(1 / f64(body.local_inertia.inverse_mass) - f64(chunk.mass)) < 1e-4);
			testing.expect(t, abs(f64(body.pose.position.x) - f64(chunk.local_pose.position.x)) < 1e-5);
			testing.expect(t, abs(f64(body.pose.position.y) - (5 + f64(chunk.local_pose.position.y))) < 1e-5);
			testing.expect(t, abs(f64(body.pose.position.z) - f64(chunk.local_pose.position.z)) < 1e-5);
			// two authored roots lie at x=-3/+3. independent rigid velocity field
			// from the captured parent, before another simulation step
			parent: physics.Body_State = old[0];
			if chunk.local_pose.position.x > 0
			{
				parent = old[1];
			}
			dx: f64 = f64(body.pose.position.x) - f64(parent.pose.position.x);
			dz: f64 = f64(body.pose.position.z) - f64(parent.pose.position.z);
			testing.expect(t, abs(f64(body.velocity.linear.x) - (f64(parent.velocity.linear.x) + f64(parent.velocity.angular.y)*dz)) < 1e-5);
			testing.expect(t, abs(f64(body.velocity.linear.z) - (f64(parent.velocity.linear.z) - f64(parent.velocity.angular.y)*dx)) < 1e-5);
			testing.expect_value(t, body.velocity.angular, parent.velocity.angular);
		}
		testing.expect(t, abs(mass - 24) < 1e-4);
		for step: int = 0; step < 240; step += 1
		{
			if !testing.expect_value(t, loaded_example.loaded_case_step(&c), physics.Status.Ok)
			{
				break;
			}
		}
		for entry in c.mapping.entries
		{
			if entry.body == physics.body_handle_invalid()
			{
				continue;
			}
			body: physics.Body_State;
			body, status = physics.body_get(&c.world, entry.body);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect(t, simulation.constraint_vector3_finite(body.pose.position) != .Missing);
			testing.expect(t, body.pose.position.y > -2 && body.pose.position.y < 3);
		}
		testing.expect_value(t, loaded_example.loaded_case_destroy(&c), physics.Status.Ok);
		testing.expect_value(t, tracking.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracking.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracking);
	}
}

@(test)
saved_destructible_fixed_support_and_independent_world_import_lifetimes :: proc (t: ^testing.T)
{
	bytes: [1500]byte;
	asset_load_test_record(t, bytes[:]);
	c: loaded_example.Loaded_Case;
	status: physics.Status = loaded_example.loaded_case_create(&c, bytes[:]);
	if !testing.expectf(t, status == .Ok, "operation=%s status=%v", c.operation, status)
	{
		_ = loaded_example.loaded_case_destroy(&c);
		return;
	}
	defer loaded_example.loaded_case_destroy(&c);
	status = loaded_example.loaded_case_break(&c);
	testing.expectf(t, status == .Ok, "operation=%s status=%v", c.operation, status);
	anchored: destruction.Component_ID = c.instances[0].component_by_chunk[1];
	body: physics.Body_State;
	body, status = physics.body_get(&c.world, c.mapping.entries[int(anchored)].body);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, body.local_inertia.inverse_mass, f32(0));
	position: physics.Vector3 = body.pose.position;
	for step: int = 0; step < 120; step += 1
	{
		testing.expect_value(t, loaded_example.loaded_case_step(&c), physics.Status.Ok);
	}
	body, status = physics.body_get(&c.world, c.mapping.entries[int(anchored)].body);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, body.pose.position, position);
	// independent import: a second World retains ordinary copied hull data even
	// when its bundle/context and file bytes are gone. no cache borrows this one
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok);
	shape: physics.Shape_Handle;
	shape, status = physics.shape_import_convex_hull(&world, &c.bundle.hulls[0].hull);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, loaded_example.loaded_case_destroy(&c), physics.Status.Ok);
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_registered_inertia(&world, shape, 2);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, inertia.inverse_mass, f32(0.5));
	testing.expect_value(t, physics.shape_remove(&world, shape), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
}

@(test)
saved_destructible_partial_setup_failures_release_owned_prefixes :: proc (t: ^testing.T)
{
	bytes: []byte = asset_load_test_recipe(t);
	defer delete(bytes);
	request_limit: int;
	for failure: int = 0; failure <= request_limit; failure += 1
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracking), fail_at=failure};
		c: loaded_example.Loaded_Case;
		status: physics.Status = loaded_example.loaded_case_create(&c, bytes, 1, {procedure=asset_test_allocator, data=&probe});
		if failure == 0
		{
			testing.expect_value(t, status, physics.Status.Ok);
			request_limit = probe.requests;
			testing.expect(t, request_limit > 0);
		}
		else
		{
			testing.expectf(t, status != .Ok, "failure=%d operation=%s", failure, c.operation);
		}
		testing.expectf(t, loaded_example.loaded_case_destroy(&c) == .Ok, "cleanup failure=%d operation=%s", failure, c.operation);
		testing.expect_value(t, tracking.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracking.allocation_map), 0);
		mem.tracking_allocator_destroy(&tracking);
	}
}

@(test)
saved_destructible_blocked_cleanup_preserves_world_and_bundle_for_retry :: proc (t: ^testing.T)
{
	bytes: []byte = asset_load_test_recipe(t);
	defer delete(bytes);
	c: loaded_example.Loaded_Case;
	status: physics.Status = loaded_example.loaded_case_create(&c, bytes);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		_ = loaded_example.loaded_case_destroy(&c);
		return;
	}
	body: physics.Body_State;
	body, status = physics.body_get(&c.world, c.mapping.entries[0].body);
	testing.expect_value(t, status, physics.Status.Ok);
	body.pose.position.y += 100;
	external: physics.Body_Handle;
	external, status = physics.body_add(&c.world, body);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, loaded_example.loaded_case_break(&c), physics.Status.Ok);
	testing.expect_value(t, loaded_example.loaded_case_destroy(&c), physics.Status.Shape_In_Use);
	testing.expect(t, c.world != nil);
	testing.expect_value(t, c.bundle.state, destruction.Asset_State.Ready);
	testing.expect_value(t, c.ctx.state, cooking.Cooking_Context_State.Ready);
	testing.expect_value(t, physics.body_remove(&c.world, external), physics.Status.Ok);
	testing.expect_value(t, loaded_example.loaded_case_destroy(&c), physics.Status.Ok);
	testing.expect_value(t, c.world, nil);
	testing.expect_value(t, c.bundle.state, destruction.Asset_State.Disposed);
}
