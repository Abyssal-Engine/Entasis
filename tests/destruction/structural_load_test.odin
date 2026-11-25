package destruction_tests

import "core:testing"
import "core:math"
import destruction "entasis:destruction"
import physics "entasis:physics"

@(test)
structural_load_separates_tension_compression_and_shear :: proc (t: ^testing.T)
{
	connection: destruction.Structural_Connection = {endpoints={{value=4}, {value=7}}, local_normal={1, 0, 0},
		area=2, tensile_strength=20, compressive_strength=50, shear_strength=30};
	reaction: physics.Joint_Reaction = {state=.Solved, step=19};
	reaction.sample.body_count = 2;
	reaction.sample.bodies = {{value=7}, {value=4}, {}, {}};
	reaction.sample.substep_duration = 1.0 / 60.0;
	forces: [6]physics.Vector3 = {{40, 0, 0}, {60, 0, 0}, {-80, 0, 0}, {-120, 0, 0}, {0, 70, 0}, {60, 0, 70}};
	expected: [6]bit_set[destruction.Structural_Load_Mode; u8] = {{}, {.Tension}, {}, {.Compression}, {.Shear}, {.Tension, .Shear}};
	for force, index in forces
	{
		reaction.sample.forces[1].linear = force;
		result: destruction.Structural_Load = destruction.structural_load_evaluate(connection, reaction, 19, {1, 0, 0});
		testing.expect_value(t, result.status, destruction.Structural_Load_Status.Ok);
		testing.expect_value(t, result.exceeded, expected[index]);
		testing.expect_value(t, result.axial_stress, f64(force.x) / 2);
	}
	testing.expect_value(t, destruction.structural_load_evaluate(connection, reaction, 20, {1, 0, 0}).status, destruction.Structural_Load_Status.Stale);
	reaction.state = .Unsolved;
	testing.expect_value(t, destruction.structural_load_evaluate(connection, reaction, 19, {1, 0, 0}).status, destruction.Structural_Load_Status.Unsolved);
	reaction.state = .Solved;
	connection.area = 0;
	testing.expect_value(t, destruction.structural_load_evaluate(connection, reaction, 19, {1, 0, 0}).status, destruction.Structural_Load_Status.Invalid_Argument);
}

// the actual weld reaction on endpoint a opposes its separating velocity.
// probe both signs before evaluating the directional load criterion
structural_native_weld_sign :: proc (t: ^testing.T, separating_speed: f32)
{
	world: physics.World;
	defer physics.world_destroy(&world);
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.solve.substeps = 1;
	description.solve.velocity_iterations = 8;
	if !testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok)
	{
		return;
	}
	connection: destruction.Structural_Connection = {area=1, local_normal={1, 0, 0},
		tensile_strength=1, compressive_strength=1, shear_strength=1000};
	inertia: physics.Body_Inertia = {inverse_mass=1, inverse_inertia_tensor={xx=1, yy=1, zz=1}};
	status: physics.Status;
	connection.endpoints[0], status = physics.body_add(&world, physics.body_shapeless(inertia,
		physics.pose({-1, 0, 0}), physics.velocity({-separating_speed, 0, 0}), physics.body_activity(-1, 255)));
	testing.expect_value(t, status, physics.Status.Ok);
	connection.endpoints[1], status = physics.body_add(&world, physics.body_shapeless(inertia,
		physics.pose({1, 0, 0}), physics.velocity({separating_speed, 0, 0}), physics.body_activity(-1, 255)));
	testing.expect_value(t, status, physics.Status.Ok);
	connection.constraint, status = physics.constraint_add_2(&world, connection.endpoints[0], connection.endpoints[1],
		physics.Weld{local_offset={2, 0, 0}, local_orientation={w=1}, spring_settings=physics.spring_settings(20, 1)});
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, physics.world_enable_joint_breaks(&world, 1), physics.Status.Ok);
	testing.expect_value(t, physics.constraint_set_break_limits(&world, connection.constraint,
		{metrics={.Force}, force=math.F32_MAX}), physics.Status.Ok);
	if !testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok)
	{
		return;
	}
	reaction: physics.Joint_Reaction;
	reaction, status = physics.constraint_reaction(&world, connection.constraint);
	testing.expect_value(t, status, physics.Status.Ok);
	load: destruction.Structural_Load = destruction.structural_load_evaluate(connection, reaction, 1, {1, 0, 0});
	testing.expect_value(t, load.status, destruction.Structural_Load_Status.Ok);
	testing.expect(t, load.axial_stress * f64(separating_speed) > 1);
	testing.expect_value(t, load.exceeded,
		bit_set[destruction.Structural_Load_Mode; u8]{.Tension} if separating_speed > 0 else {.Compression});
}

@(test)
structural_load_native_weld_preserves_axial_sign :: proc (t: ^testing.T)
{
	structural_native_weld_sign(t, 1);
	structural_native_weld_sign(t, -1);
}
