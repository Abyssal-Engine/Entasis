package precision_constraints_tests

import math "entasis:math"

import "core:testing"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
precision_custom_public_registration_frame_admission_and_provider_match :: proc(t: ^testing.T)
{
	world: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {};
	description.damping = {};
	testing.expect_value(t, physics.world_init(&world, description), physics.Status.Ok);
	defer physics.world_destroy(&world);
	access: [4]physics.Body_Access_Mask = {physics.BODY_ACCESS_ALL, physics.BODY_ACCESS_ALL, {}, {}};
	registration: physics.Custom_Constraint_Registration = physics.custom_constraint_registration(
		Relative_Probe_Description, Relative_Probe_Prestep, Relative_Probe_Impulses,
		physics.FIRST_CUSTOM_CONSTRAINT_TYPE_ID, 2, access, access, relative_probe_validate, relative_probe_kernel,
		position_space=.Body_A_Relative,
	);
	registration.position_space = physics.Constraint_Position_Space(255);
	testing.expect_value(t, physics.custom_constraint_register(&world, registration), physics.Status.Invalid_Description);
	registration.position_space = .Body_A_Relative;
	testing.expect_value(t, physics.custom_constraint_register(&world, registration), physics.Status.Ok);
	probe_context: Relative_Probe_Context = {marker=7};
	contextual: physics.Contextual_Custom_Constraint_Registration = physics.custom_constraint_registration_contextual(
		Relative_Probe_Description, Relative_Probe_Prestep, Relative_Probe_Impulses,
		physics.FIRST_CUSTOM_CONSTRAINT_TYPE_ID + 1, 2, access, access, &probe_context,
		relative_probe_validate_contextual, relative_probe_kernel_contextual, position_space=.Body_A_Relative,
	);
	contextual.position_space = physics.Constraint_Position_Space(254);
	testing.expect_value(t, physics.custom_constraint_register_contextual(&world, contextual), physics.Status.Invalid_Description);
	contextual.position_space = .Body_A_Relative;
	testing.expect_value(t, physics.custom_constraint_register_contextual(&world, contextual), physics.Status.Ok);
	simulation_value: ^simulation.Simulation;
	status: physics.Status;
	simulation_value, status = physics.world_borrow_simulation(&world);
	testing.expect_value(t, status, physics.Status.Ok);
	for id in int(physics.FIRST_CUSTOM_CONSTRAINT_TYPE_ID) ..= int(physics.FIRST_CUSTOM_CONSTRAINT_TYPE_ID + 1)
	{
		testing.expect_value(t, simulation_value.solver.registry.records[id].position_space, simulation.Constraint_Position_Space.Body_A_Relative);
	}
	testing.expect_value(t, physics.world_enable_joint_breaks(&world, 16), physics.Status.Ok);
	probe: Relative_Reaction_Probe;
	provider: physics.Joint_Reaction_Provider = {read=relative_reaction_provider, user_context=&probe};
	testing.expect_value(t, physics.constraint_set_reaction_provider(&world, registration.type_id, provider), physics.Status.Invalid_Argument);
	provider.position_space = .Body_A_Relative;
	testing.expect_value(t, physics.constraint_set_reaction_provider(&world, registration.type_id, provider), physics.Status.Ok);
	testing.expect_value(t, physics.constraint_set_reaction_provider(&world, contextual.type_id, provider), physics.Status.Ok);
	for kind in 0 ..< 2
	{
		handles: [2]physics.Body_Handle;
		for body in 0 ..< 2
		{
			body_description: physics.Body_Description = physics.body_dynamic({}, {inverse_mass=1, inverse_inertia_tensor={1, 0, 1, 0, 0, 1}},
				physics.pose(), {}, physics.body_activity(-1, 255));
			handles[body], status = physics.body_add_global(&world, body_description, {1e9 + f64(kind) * 16 + f64(body) / 512, -1e9, 1e9});
			testing.expect_value(t, status, physics.Status.Ok);
		}
		joint: physics.Constraint_Handle;
		joint_description: Relative_Probe_Description = {2, 3, 3};
		joint, status = physics.custom_constraint_add_typed(&world, handles[:], physics.FIRST_CUSTOM_CONSTRAINT_TYPE_ID + physics.Constraint_Type_ID(kind), &joint_description);
		testing.expect_value(t, status, physics.Status.Ok);
		output: simulation.Constraint_Reaction_Sample;
		testing.expect_value(t, simulation.constraint_capture_reaction(&simulation_value.solver, joint, 1, provider, &output), simulation.Physics_Status.Ok);
		testing.expect_value(t, output.forces[1].linear, math.Vector3{1.0 / 512, 0, 0});
	}
	testing.expect_value(t, physics.world_step(&world, 1.0 / 64), physics.Status.Ok);
	// provider removal remains possible without inventing a second frame owner
	testing.expect_value(t, physics.constraint_set_reaction_provider(&world, registration.type_id, {}), physics.Status.Ok);
}

@(test)
precision_custom_low_level_invalid_frame_rejected_before_registration :: proc(t: ^testing.T)
{
	scene: Scene;
	scene_initialize(t, &scene);
	defer scene_dispose(t, &scene);
	before: i32 = scene.simulation.solver.registry.registered_count;
	record: simulation.Constraint_Type_Record = relative_probe_record(2, 3, 3);
	record.position_space = simulation.Constraint_Position_Space(99);
	testing.expect_value(t, simulation.solver_register_constraint_type(&scene.simulation.solver, record), simulation.Physics_Status.Invalid_Argument);
	testing.expect_value(t, scene.simulation.solver.registry.registered_count, before);
	testing.expect_value(t, scene.simulation.solver.registry.records[record.type_id].registration, simulation.Reference_State.Missing);
	record.position_space = .Body_A_Relative;
	testing.expect_value(t, simulation.solver_register_constraint_type(&scene.simulation.solver, record), simulation.Physics_Status.Ok);
}
