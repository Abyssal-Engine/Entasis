package precision_mutations_tests

import "core:math"
import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
precision_global_authoring_publishes_correct_tree_bounds_and_shape_pose :: proc(t: ^testing.T)
{
	for origin in ([4]f64{0, 1e4, 1e6, 1e9})
	{
		scene: Scene;
		scene_initialize(t, &scene);
		position: physics.Global_Position = {origin + 0.001953125, -origin + 0.125, origin + 0.25};
		body: physics.Body_Handle = add_body(t, &scene, position, scene.box);
		static_position: physics.Global_Position = {position.x, position.y + 10, position.z};
		fixed: physics.Static_Handle = add_static(t, &scene, static_position);
		testing.expect_value(t, physics.static_set_shape(&scene.world, fixed, scene.box, .None), physics.Status.Ok);
		query: physics.Query_Context;
		testing.expect_value(t, physics.query_context_init(&query, &scene.world), physics.Status.Ok);
		stack: [128]i32;
		for _ in 0 ..< 3
		{
			for kind in 0 ..< 2
			{
				center: physics.Global_Position = position if kind == 0 else static_position;
				for gap in ([2]f64{-0.002, 0.002})
				{
					segment: simulation.World_Precision_Segment = {{center.x - 2, center.y + 0.5 + gap, center.z}, {center.x + 2, center.y + 0.5 + gap, center.z}};
					hit: physics.Global_Ray_Hit;
					status: physics.Status;
					hit, status = physics.ray_cast_global_closest_with_context(&query, segment, stack[:]);
					if gap > 0
					{
						testing.expect_value(t, status, physics.Status.Not_Found);
					}
					else
					{
						testing.expect_value(t, status, physics.Status.Ok);
						testing.expect_value(t, simulation.collidable_reference_raw_handle(hit.collidable), body.value if kind == 0 else fixed.value);
						testing.expect(t, abs(hit.location.x - (center.x - 0.5)) < 1.3e-7);
					}
				}
			}
			position.x += 0.001953125;
			static_position.x -= 0.001953125;
			testing.expect_value(t, physics.body_set_global_pose(&scene.world, body, {position, {w=1}}), physics.Status.Ok);
			testing.expect_value(t, physics.static_set_global_pose(&scene.world, fixed, {static_position, {w=1}}, .None), physics.Status.Ok);
			expect_body_position(t, &scene, body, position);
			expect_static_position(t, &scene, fixed, static_position);
		}
		testing.expect_value(t, physics.query_context_destroy(&query), physics.Status.Ok);
		scene_dispose(t, &scene);
	}
}

@(test)
precision_global_mutation_invalid_coordinates_reject_before_publishing :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	position: physics.Global_Position = {1e9 + 0.125, -1e9, 1e9};
	body: physics.Body_Handle = add_body(t, &scene, position, scene.sphere);
	fixed: physics.Static_Handle = add_static(t, &scene, position);
	sleep_body(t, &scene, body);
	set_index: i32 = scene.simulation.bodies.handle_to_location.memory[body.value].set_index;
	body_count: int = scene.simulation.bodies.sets.memory[0].count;
	static_count: int = scene.simulation.statics.count;
	for invalid in ([4]physics.Global_Position{{math.nan_f64(), 0, 0}, {0, math.inf_f64(1), 0}, {0, 0, math.inf_f64(-1)}, {1e40, 0, 0}})
	{
		status: physics.Status;
		_, status = physics.body_add_global(&scene.world, body_description(scene.sphere), invalid);
		testing.expect(t, status != .Ok);
		_, status = physics.static_add_global(&scene.world, physics.static_body(scene.sphere, physics.pose()), invalid);
		testing.expect(t, status != .Ok);
		testing.expect(t, physics.body_set_global_pose(&scene.world, body, {invalid, {w=1}}) != .Ok);
		testing.expect(t, physics.static_set_global_pose(&scene.world, fixed, {invalid, {w=1}}) != .Ok);
		expect_body_position(t, &scene, body, position);
		expect_static_position(t, &scene, fixed, position);
		testing.expect_value(t, scene.simulation.bodies.handle_to_location.memory[body.value].set_index, set_index);
		testing.expect_value(t, scene.simulation.bodies.sets.memory[0].count, body_count);
		testing.expect_value(t, scene.simulation.statics.count, static_count);
	}
	// largest finite f32 is allowed for a shapeless high position. a shape
	// extending beyond that range must be rejected by the bounds owner
	limit: f64 = f64(f32(math.F32_MAX));
	remote: physics.Body_Handle;
	status: physics.Status;
	remote, status = physics.body_add_global(&scene.world, body_description(physics.Shape_Handle{}), {limit, 0, 0});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.body_set_shape(&scene.world, remote, scene.sphere), physics.Status.Invalid_Argument);
	expect_body_position(t, &scene, remote, {limit, 0, 0});
	scene_dispose(t, &scene);
}

@(test)
precision_global_static_edits_honor_awakening_policy :: proc(t: ^testing.T)
{
	for wake in ([2]physics.Awakening_Policy{.None, .Overlaps})
	{
		scene: Scene;
		scene_initialize(t, &scene);
		position: physics.Global_Position = {1e9 + 0.125, -1e9 + 0.25, 1e9};
		body: physics.Body_Handle = add_body(t, &scene, position, scene.box);
		fixed: physics.Static_Handle = add_static(t, &scene, {position.x + 256, position.y, position.z});
		sleep_body(t, &scene, body);
		testing.expect_value(t, physics.static_set_global_pose(&scene.world, fixed, {position, {w=1}}, wake), physics.Status.Ok);
		set_index: i32 = scene.simulation.bodies.handle_to_location.memory[body.value].set_index;
		testing.expect(t, (set_index == 0) == (wake == .Overlaps));
		expect_body_position(t, &scene, body, position);
		expect_static_position(t, &scene, fixed, position);
		scene_dispose(t, &scene);
	}
}
