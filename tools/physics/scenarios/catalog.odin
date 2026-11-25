package scenarios

import scene "entasis_tools:physics/scene"

Scenario :: enum
{
	Falling_Box,
	Minimal_World,
	Fixed_Step_Loop,
	Sleep_And_Awaken,
	Box_Pile_Batch,
	Bulk_Body_Update,
	Planetary_Gravity,
	Compounds,
	Constraints,
	Kinematic_Platform,
	Per_Body_Gravity,
	Continuous_Collision,
	Substepping,
	Gyroscope,
	Convex_Hulls,
	Ray_Queries,
	Sweep_Queries,
	Batched_Queries,
	Meshes,
	Background_Cooking,
	Cloth,
	Rope,
	External_Dispatcher,
	Profiling_And_State_Export,
	Materials_And_Filtering,
	Ragdoll,
	Direct_Collision_Queries,
	Impulses_Solver_Contacts,
	Overlap_And_Events,
	Custom_Shape,
	Custom_Constraint,
	Character_Controller,
	Vehicle,
	Tank_Controller,
	Triggers,
	Destruction_Citadel,
	Destruction_Slice,
	Destruction_Slice_Fruits_Mesh,
	Destruction_Slice_Fruits_Convex_Compound,
	Destruction_Connectivity,
	Destruction_Blast_Cover,
	Destruction_Moving_Front,
	Destruction_Precision_Breach,
}
Capability :: enum
{
	Physics, Operations, Input, Queries, Events, Workers, Extended, Keyboard_Input, Visualization, Configurable_Workers,
}
Capabilities :: bit_set[Capability];
Presentation :: enum
{
	Motion, Diagnostic, Correctness,
}
Case_Purpose :: enum
{
	API_Example, Showcase,
}
Descriptor :: struct
{
	id, title: string,
	capabilities: Capabilities,
	presentation: Presentation,
	purpose: Case_Purpose,
}
CATALOG :: [Scenario]Descriptor{
	.Falling_Box = {"example/falling_box", "Falling box", {.Physics, .Visualization}, .Motion, .API_Example},
	.Minimal_World = {"example/minimal_world", "Minimal world", {.Physics}, .Correctness, .API_Example},
	.Fixed_Step_Loop = {"example/fixed_step_loop", "Fixed step loop", {.Operations}, .Correctness, .API_Example},
	.Sleep_And_Awaken = {"example/sleep_and_awaken", "Sleep and awaken", {.Operations}, .Correctness, .API_Example},
	.Box_Pile_Batch = {"example/box_pile_batch", "Box pile batch", {.Physics, .Visualization}, .Motion, .API_Example},
	.Bulk_Body_Update = {"example/bulk_body_update", "Bulk body update", {.Operations}, .Correctness, .API_Example},
	.Planetary_Gravity = {"example/planetary_gravity", "Planetary gravity", {.Physics}, .Correctness, .API_Example},
	.Compounds = {"example/compounds", "Compounds", {.Physics, .Visualization}, .Motion, .API_Example},
	.Constraints = {"example/constraints", "Constraints", {.Physics, .Visualization}, .Motion, .API_Example},
	.Kinematic_Platform = {"example/kinematic_platform", "Kinematic platform", {.Physics, .Visualization}, .Motion, .API_Example},
	.Per_Body_Gravity = {"example/per_body_gravity", "Per-body gravity", {.Physics, .Visualization}, .Motion, .API_Example},
	.Continuous_Collision = {"example/continuous_collision", "Continuous collision", {.Physics, .Visualization}, .Diagnostic, .API_Example},
	.Substepping = {"example/substepping", "Substepping", {.Physics, .Visualization}, .Diagnostic, .API_Example},
	.Gyroscope = {"example/gyroscope", "Gyroscope", {.Physics, .Visualization}, .Diagnostic, .API_Example},
	.Convex_Hulls = {"example/convex_hulls", "Convex hulls", {.Operations, .Visualization}, .Diagnostic, .API_Example},
	.Ray_Queries = {"example/ray_queries", "Ray queries", {.Operations, .Queries, .Visualization}, .Diagnostic, .API_Example},
	.Sweep_Queries = {"example/sweep_queries", "Sweep queries", {.Operations, .Queries, .Visualization}, .Diagnostic, .API_Example},
	.Batched_Queries = {"example/batched_queries", "Batched queries", {.Operations, .Queries, .Visualization}, .Diagnostic, .API_Example},
	.Meshes = {"example/meshes", "Meshes", {.Physics, .Queries, .Visualization}, .Motion, .API_Example},
	.Background_Cooking = {"example/background_cooking", "Background cooking", {.Operations, .Queries}, .Correctness, .API_Example},
	.Cloth = {"example/cloth", "Cloth", {.Physics, .Visualization}, .Motion, .API_Example},
	.Rope = {"example/rope", "Rope", {.Physics, .Visualization}, .Motion, .API_Example},
	.External_Dispatcher = {"example/external_dispatcher", "External dispatcher", {.Physics, .Workers}, .Correctness, .API_Example},
	.Profiling_And_State_Export = {"example/profiling_and_state_export", "Profiling / state", {.Physics}, .Correctness, .API_Example},
	.Materials_And_Filtering = {"example/materials_and_filtering", "Materials and filtering", {.Physics, .Visualization}, .Diagnostic, .API_Example},
	.Ragdoll = {"example/ragdoll", "Ragdoll", {.Physics, .Visualization}, .Motion, .API_Example},
	.Direct_Collision_Queries = {"example/direct_collision_queries", "Direct collision queries", {.Operations, .Queries, .Visualization}, .Diagnostic, .API_Example},
	.Impulses_Solver_Contacts = {"example/impulses_solver_contacts", "Impulses / solver contacts", {.Operations, .Events, .Visualization}, .Diagnostic, .API_Example},
	.Overlap_And_Events = {"example/overlap_and_events", "Overlap and events", {.Physics, .Queries, .Events, .Visualization}, .Diagnostic, .API_Example},
	.Custom_Shape = {"example/custom_shape", "Custom shape", {.Operations, .Queries, .Visualization}, .Diagnostic, .API_Example},
	.Custom_Constraint = {"example/custom_constraint", "Custom constraint", {.Physics}, .Correctness, .API_Example},
	.Character_Controller = {"example/character_controller", "Character controller", {.Physics, .Queries, .Input, .Keyboard_Input, .Visualization}, .Motion, .API_Example},
	.Vehicle = {"example/vehicle", "Vehicle", {.Physics, .Input, .Keyboard_Input, .Visualization}, .Motion, .API_Example},
	.Tank_Controller = {"example/tank_controller", "Tank controller", {.Physics, .Input, .Keyboard_Input, .Visualization}, .Motion, .API_Example},
	.Triggers = {"example/triggers", "Triggers", {.Physics, .Events, .Visualization}, .Diagnostic, .API_Example},
	.Destruction_Citadel = {"example/destruction_citadel", "Citadel Fall", {.Physics, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
	.Destruction_Slice = {"example/destruction_slice", "Slice Lab", {.Physics, .Input, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
	.Destruction_Slice_Fruits_Mesh = {"example/destruction_slice_fruits_mesh", "Sphere Slicing: Mesh", {.Physics, .Input, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
	.Destruction_Slice_Fruits_Convex_Compound = {"example/destruction_slice_fruits_convex_compound", "Sphere Slicing: Convex Compound", {.Physics, .Input, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
	.Destruction_Connectivity = {"example/destruction_connectivity", "Connectivity", {.Physics, .Input, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
	.Destruction_Blast_Cover = {"example/destruction_blast_cover", "Blast and Cover", {.Physics, .Input, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
	.Destruction_Moving_Front = {"example/destruction_moving_front", "Moving Destruction Front", {.Physics, .Input, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
	.Destruction_Precision_Breach = {"example/destruction_precision_breach", "Precision Breaching", {.Physics, .Input, .Workers, .Visualization, .Configurable_Workers}, .Motion, .Showcase},
};

resolve :: proc(id: string) -> (Scenario, scene.Status)
{
	for entry, index in CATALOG
	{
		if entry.id == id
		{
			return Scenario(index), .Ok;
		}
	}
	return {}, .Invalid_Data;
}
