package scenarios

import "core:fmt"
import observation "entasis_tools:physics/observation"
import physics "entasis:physics"
import falling_box "entasis_examples:api/falling_box"
import box_pile_batch "entasis_examples:api/box_pile_batch"
import compounds "entasis_examples:api/compounds"
import constraints "entasis_examples:api/constraints"
import kinematic_platform "entasis_examples:api/kinematic_platform"
import per_body_gravity "entasis_examples:api/per_body_gravity"
import continuous_collision "entasis_examples:api/continuous_collision"
import substepping "entasis_examples:api/substepping"
import gyroscope "entasis_examples:api/gyroscope"
import convex_hulls "entasis_examples:api/convex_hulls"
import ray_queries "entasis_examples:api/ray_queries"
import sweep_queries "entasis_examples:api/sweep_queries"
import batched_queries "entasis_examples:api/batched_queries"
import meshes "entasis_examples:api/meshes"
import cloth "entasis_examples:api/cloth"
import rope "entasis_examples:api/rope"
import materials_and_filtering "entasis_examples:api/materials_and_filtering"
import ragdoll "entasis_examples:api/ragdoll"
import direct_collision_queries "entasis_examples:api/direct_collision_queries"
import impulses_solver_contacts "entasis_examples:api/impulses_solver_contacts"
import overlap_and_events "entasis_examples:api/overlap_and_events"
import custom_shape "entasis_examples:api/custom_shape"
import character_controller "entasis_examples:api/character_controller"
import vehicle "entasis_examples:api/vehicle"
import tank_controller "entasis_examples:api/tank_controller"
import triggers "entasis_examples:api/triggers"
import destruction_citadel "entasis_examples:showcases/destruction_citadel"
import destruction_slice "entasis_examples:showcases/destruction_slice"
import destruction_connectivity "entasis_examples:showcases/destruction_connectivity"
import bridge_art "entasis_examples:showcases/destruction_connectivity/presentation"
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"
import scene "entasis_tools:physics/scene"

Owner :: union
{
	^falling_box.Case,
	^box_pile_batch.Case,
	^compounds.Case,
	^constraints.Case,
	^kinematic_platform.Case,
	^per_body_gravity.Case,
	^continuous_collision.Case,
	^substepping.Case,
	^gyroscope.Case,
	^convex_hulls.Case,
	^ray_queries.Case,
	^sweep_queries.Case,
	^batched_queries.Case,
	^meshes.Case,
	^cloth.Case,
	^rope.Case,
	^materials_and_filtering.Case,
	^ragdoll.Case,
	^direct_collision_queries.Case,
	^impulses_solver_contacts.Case,
	^overlap_and_events.Case,
	^custom_shape.Case,
	^character_controller.Case,
	^vehicle.Case,
	^tank_controller.Case,
	^triggers.Case,
	^destruction_citadel.Case,
	^destruction_slice.Case,
	^destruction_connectivity.Case,
	^destruction_blast_cover.Case,
	^destruction_moving_front.Case,
	^destruction_precision_breach.Case,
}

// native timings are available only for an instrumented live case, not replay
@(private)
session_world :: proc(s: ^Session) -> ^physics.World
{
	switch owner in s.owner
	{
	case ^falling_box.Case: return &owner.world;
	case ^box_pile_batch.Case: return &owner.world;
	case ^compounds.Case: return &owner.world;
	case ^constraints.Case: return &owner.world;
	case ^kinematic_platform.Case: return &owner.world;
	case ^per_body_gravity.Case: return &owner.world;
	case ^continuous_collision.Case: return &owner.world;
	case ^substepping.Case: return &owner.world;
	case ^gyroscope.Case: return &owner.world;
	case ^convex_hulls.Case: return &owner.world;
	case ^ray_queries.Case: return &owner.world;
	case ^sweep_queries.Case: return &owner.world;
	case ^batched_queries.Case: return &owner.world;
	case ^meshes.Case: return &owner.world;
	case ^cloth.Case: return &owner.world;
	case ^rope.Case: return &owner.world;
	case ^materials_and_filtering.Case: return &owner.world;
	case ^ragdoll.Case: return &owner.world;
	case ^direct_collision_queries.Case: return &owner.world;
	case ^impulses_solver_contacts.Case: return &owner.world;
	case ^overlap_and_events.Case: return &owner.world;
	case ^custom_shape.Case: return &owner.world;
	case ^character_controller.Case: return &owner.world;
	case ^vehicle.Case: return &owner.world;
	case ^tank_controller.Case: return &owner.world;
	case ^triggers.Case: return &owner.world;
	case ^destruction_citadel.Case: return &owner.world;
	case ^destruction_slice.Case: return &owner.world;
	case ^destruction_connectivity.Case: return &owner.world;
	case ^destruction_blast_cover.Case: return &owner.world;
	case ^destruction_moving_front.Case: return &owner.world;
	case ^destruction_precision_breach.Case: return &owner.world;
	}
	unreachable();
}

session_destroy :: proc(s: ^Session) -> scene.Status
{
	switch owner in s.owner
	{
	case ^falling_box.Case: falling_box.case_destroy(owner);
	free(owner);
	case ^box_pile_batch.Case: box_pile_batch.case_destroy(owner);
		free(owner);
	case ^compounds.Case: compounds.case_destroy(owner);
		free(owner);
	case ^constraints.Case: constraints.case_destroy(owner);
		free(owner);
	case ^kinematic_platform.Case: kinematic_platform.case_destroy(owner);
		free(owner);
	case ^per_body_gravity.Case: per_body_gravity.case_destroy(owner);
		free(owner);
	case ^continuous_collision.Case: continuous_collision.case_destroy(owner);
		free(owner);
	case ^substepping.Case: substepping.case_destroy(owner);
		free(owner);
	case ^gyroscope.Case: gyroscope.case_destroy(owner);
		free(owner);
	case ^convex_hulls.Case: convex_hulls.case_destroy(owner);
		free(owner);
	case ^ray_queries.Case: ray_queries.case_destroy(owner);
		free(owner);
	case ^sweep_queries.Case: sweep_queries.case_destroy(owner);
		free(owner);
	case ^batched_queries.Case: batched_queries.case_destroy(owner);
		free(owner);
	case ^meshes.Case: meshes.case_destroy(owner);
		free(owner);
	case ^cloth.Case: cloth.case_destroy(owner);
		free(owner);
	case ^rope.Case: rope.case_destroy(owner);
		free(owner);
	case ^materials_and_filtering.Case: materials_and_filtering.case_destroy(owner);
		free(owner);
	case ^ragdoll.Case: ragdoll.case_destroy(owner);
		free(owner);
	case ^direct_collision_queries.Case: direct_collision_queries.case_destroy(owner);
		free(owner);
	case ^impulses_solver_contacts.Case: impulses_solver_contacts.case_destroy(owner);
		free(owner);
	case ^overlap_and_events.Case: overlap_and_events.case_destroy(owner);
		free(owner);
	case ^custom_shape.Case: custom_shape.case_destroy(owner);
		free(owner);
	case ^character_controller.Case: character_controller.case_destroy(owner);
		free(owner);
	case ^vehicle.Case: vehicle.case_destroy(owner);
		free(owner);
	case ^tank_controller.Case: tank_controller.case_destroy(owner);
		free(owner);
	case ^triggers.Case: triggers.case_destroy(owner);
		free(owner);
	case ^destruction_citadel.Case:
		status: physics.Status = destruction_citadel.case_destroy(owner);
		if status != .Ok
		{
			fmt.eprintfln("SCENARIO_CLEANUP_FAILED scenario=%v native_status=%v", s.recipe.scenario, status);
			s.state = .Cleanup_Blocked;
			return .Invalid_Data;
		}
		free(owner);
	case ^destruction_connectivity.Case:
		owner.publication_context, owner.publication_consumer = nil, nil;
		status: physics.Status = destruction_connectivity.case_destroy(owner);
		if status != .Ok
		{
			fmt.eprintfln("SCENARIO_CLEANUP_FAILED scenario=%v native_status=%v", s.recipe.scenario, status);
			s.state = .Cleanup_Blocked;
			return .Invalid_Data;
		}
		free(owner);
	case ^destruction_blast_cover.Case:
		status: physics.Status = destruction_blast_cover.case_destroy(owner);
		if status != .Ok
		{
			fmt.eprintfln("SCENARIO_CLEANUP_FAILED scenario=%v native_status=%v", s.recipe.scenario, status);
			s.state = .Cleanup_Blocked;
			return .Invalid_Data;
		}
		free(owner);
	case ^destruction_moving_front.Case:
		status: physics.Status = destruction_moving_front.case_destroy(owner);
		if status != .Ok
		{
			fmt.eprintfln("SCENARIO_CLEANUP_FAILED scenario=%v native_status=%v", s.recipe.scenario, status);
			s.state = .Cleanup_Blocked;
			return .Invalid_Data;
		}
		free(owner);
	case ^destruction_precision_breach.Case:
		status: physics.Status = destruction_precision_breach.case_destroy(owner);
		if status != .Ok
		{
			fmt.eprintfln("SCENARIO_CLEANUP_FAILED scenario=%v native_status=%v", s.recipe.scenario, status);
			s.state = .Cleanup_Blocked;
			return .Invalid_Data;
		}
		free(owner);
	case ^destruction_slice.Case:
		status: physics.Status = destruction_slice.case_destroy(owner);
		if status != .Ok
		{
			fmt.eprintfln("SCENARIO_CLEANUP_FAILED scenario=%v native_status=%v", s.recipe.scenario, status);
			s.state = .Cleanup_Blocked;
			return .Invalid_Data;
		}
		free(owner);
	}
	physics.buffer_pool_destroy(&s.pool);
	observation.observation_destroy(&s.observation);
	s^ = {};
	return .Ok;
}

@(private="package")
session_create_example :: proc(s: ^Session, $T: typeid, $create: proc(^T) -> physics.Status) -> (^T, scene.Status)
{
	owner: ^T = new(T);
	if owner == nil
	{
		return nil, .Out_Of_Memory;
	}
	s.owner = owner;
	if create(owner) != .Ok
	{
		return nil, .Invalid_Data;
	}
	return owner, .Ok;
}

session_create :: proc(s: ^Session, recipe: Recipe, budget: u64 = scene.DEFAULT_BUDGET,
	definition_retention: observation.Definition_Retention = .Append_Only) -> (result: scene.Status)
{
	if s.owner != nil
	{
		return .Invalid_Data;
	}
	catalog: [Scenario]Descriptor = CATALOG;
	if .Visualization not_in catalog[recipe.scenario].capabilities
	{
		return .Unsupported;
	}
	s.recipe = recipe;
	s.observation.retention = definition_retention;
	if definition_retention == .Current
	{
		s.observation.packet.definition_epoch = 1;
	}
	handles: []physics.Body_Handle;
	status: scene.Status = .Invalid_Data;
	reserved: u64 = size_of(Session)-size_of(observation.Observation)-size_of(s.pool)+example_fixture_size(recipe.scenario);
	defer if status != .Ok
	{
		required: u64 = max(s.required_bytes, reserved+s.observation.required_bytes);
		cleanup: scene.Status = session_destroy(s);
		if cleanup != .Ok
		{
			result = cleanup;
		}
		s.required_bytes = required;
	}
	s.required_bytes = reserved+size_of(observation.Observation);
	if s.required_bytes > budget
	{
		status = .Budget_Exceeded;
		return status;
	}
	s.observation.budget = budget-reserved;
	#partial switch recipe.scenario
	{
	case .Falling_Box:
		owner: ^falling_box.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, falling_box.Case, falling_box.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = falling_box.STEPS, falling_box.TIMESTEP;
	case .Box_Pile_Batch:
		owner: ^box_pile_batch.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, box_pile_batch.Case, box_pile_batch.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = box_pile_batch.STEPS, box_pile_batch.TIMESTEP;
	case .Compounds:
		owner: ^compounds.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, compounds.Case, compounds.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = compounds.STEPS, compounds.TIMESTEP;
	case .Constraints:
		owner: ^constraints.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, constraints.Case, constraints.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = constraints.STEPS, constraints.TIMESTEP;
	case .Kinematic_Platform:
		owner: ^kinematic_platform.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, kinematic_platform.Case, kinematic_platform.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = kinematic_platform.STEPS, kinematic_platform.TIMESTEP;
	case .Per_Body_Gravity:
		owner: ^per_body_gravity.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, per_body_gravity.Case, per_body_gravity.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = per_body_gravity.STEPS, per_body_gravity.TIMESTEP;
	case .Continuous_Collision:
		owner: ^continuous_collision.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, continuous_collision.Case, continuous_collision.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = continuous_collision.STEPS, continuous_collision.TIMESTEP;
	case .Substepping:
		owner: ^substepping.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, substepping.Case, substepping.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = substepping.STEPS, substepping.TIMESTEP;
	case .Gyroscope:
		owner: ^gyroscope.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, gyroscope.Case, gyroscope.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = gyroscope.STEPS, gyroscope.TIMESTEP;
	case .Convex_Hulls:
		owner: ^convex_hulls.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, convex_hulls.Case, convex_hulls.case_create);
		if creation != .Ok
		{
			return creation;
		}
		s.extent, s.axis = convex_hulls.STEPS, .Operation;
	case .Ray_Queries:
		owner: ^ray_queries.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, ray_queries.Case, ray_queries.case_create);
		if creation != .Ok
		{
			return creation;
		}
		s.extent, s.axis = ray_queries.STEPS, .Operation;
	case .Sweep_Queries:
		owner: ^sweep_queries.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, sweep_queries.Case, sweep_queries.case_create);
		if creation != .Ok
		{
			return creation;
		}
		s.extent, s.axis = sweep_queries.STEPS, .Operation;
	case .Batched_Queries:
		owner: ^batched_queries.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, batched_queries.Case, batched_queries.case_create);
		if creation != .Ok
		{
			return creation;
		}
		s.extent, s.axis = batched_queries.STEPS, .Operation;
	case .Meshes:
		owner: ^meshes.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, meshes.Case, meshes.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = meshes.STEPS, meshes.TIMESTEP;
	case .Cloth:
		owner: ^cloth.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, cloth.Case, cloth.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = cloth.STEPS, cloth.TIMESTEP;
	case .Rope:
		owner: ^rope.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, rope.Case, rope.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = rope.STEPS, rope.TIMESTEP;
	case .Triggers:
		owner: ^triggers.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, triggers.Case, triggers.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = triggers.STEPS, triggers.TIMESTEP;
	case .Vehicle:
		owner: ^vehicle.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, vehicle.Case, vehicle.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = vehicle.STEPS, vehicle.TIMESTEP;
	case .Tank_Controller:
		owner: ^tank_controller.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, tank_controller.Case, tank_controller.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = tank_controller.STEPS, tank_controller.TIMESTEP;
	case .Character_Controller:
		owner: ^character_controller.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, character_controller.Case, character_controller.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = character_controller.STEPS, character_controller.TIMESTEP;
	case .Custom_Shape:
		owner: ^custom_shape.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, custom_shape.Case, custom_shape.case_create);
		if creation != .Ok
		{
			return creation;
		}
		bounds: physics.Shape_Bounds;
		physics_status: physics.Status;
		bounds, physics_status = physics.shape_bounds(&owner.world, owner.shape);
		if physics_status != .Ok
		{
			return status;
		}
		status = observation.observation_reserve(&s.observation, geometries=1);
		if status != .Ok
		{
			return status;
		}
		append(&s.observation.packet.geometries, scene.Geometry{kind=.Sphere, size={owner.shape_value.radius, 0, 0},
			minimum=observation.copy_vector(bounds.min), maximum=observation.copy_vector(bounds.max)});
		append(&s.observation.shapes, observation.Shape_Binding{owner.shape, 0});
		s.extent, s.axis = custom_shape.STEPS, .Operation;
	case .Direct_Collision_Queries:
		owner: ^direct_collision_queries.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, direct_collision_queries.Case, direct_collision_queries.case_create);
		if creation != .Ok
		{
			return creation;
		}
		s.extent, s.axis = direct_collision_queries.STEPS, .Operation;
	case .Impulses_Solver_Contacts:
		owner: ^impulses_solver_contacts.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, impulses_solver_contacts.Case, impulses_solver_contacts.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep, s.axis = impulses_solver_contacts.STEPS, impulses_solver_contacts.TIMESTEP, .Operation;
	case .Overlap_And_Events:
		owner: ^overlap_and_events.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, overlap_and_events.Case, overlap_and_events.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = overlap_and_events.STEPS, overlap_and_events.TIMESTEP;
	case .Materials_And_Filtering:
		owner: ^materials_and_filtering.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, materials_and_filtering.Case, materials_and_filtering.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = ([^]physics.Body_Handle)(&owner.body)[:1];
		s.extent, s.timestep = materials_and_filtering.STEPS, materials_and_filtering.TIMESTEP;
	case .Ragdoll:
		owner: ^ragdoll.Case;
		creation: scene.Status;
		owner, creation = session_create_example(s, ragdoll.Case, ragdoll.case_create);
		if creation != .Ok
		{
			return creation;
		}
		handles = owner.bodies[:];
		s.extent, s.timestep = ragdoll.STEPS, ragdoll.TIMESTEP;
	case .Destruction_Connectivity:
		owner: ^destruction_connectivity.Case = new(destruction_connectivity.Case);
		if owner == nil
		{
			return .Out_Of_Memory;
		}
		s.owner = owner;
		s.showcase_native_budget = budget-s.required_bytes;
		native: physics.Status = destruction_connectivity.case_create(owner, recipe.workers, s.showcase_native_budget);
		reserved += destruction_connectivity.case_storage_bytes(owner);
		s.required_bytes = reserved+size_of(observation.Observation);
		if s.required_bytes > budget
		{
			status = .Budget_Exceeded;
			return status;
		}
		if native != .Ok
		{
			status = session_showcase_create_status(s);
			return status;
		}
		s.observation.budget = budget-reserved;
		s.step_timing = {availability=.Available, workers=owner.description.threading.worker_count,
			iterations=owner.description.solve.velocity_iterations, substeps=owner.description.solve.substeps};
		handles = destruction_connectivity.case_body_handles(owner);
		s.extent, s.timestep = 0, destruction_connectivity.TIMESTEP;
	case .Destruction_Blast_Cover:
		owner: ^destruction_blast_cover.Case = new(destruction_blast_cover.Case);
		if owner == nil
		{
			return .Out_Of_Memory;
		}
		s.owner = owner;
		s.showcase_native_budget = budget-s.required_bytes;
		native: physics.Status = destruction_blast_cover.case_create(owner, recipe.workers, s.showcase_native_budget);
		reserved += destruction_blast_cover.case_storage_bytes(owner);
		s.required_bytes = reserved+size_of(observation.Observation);
		if s.required_bytes > budget
		{
			status = .Budget_Exceeded;
			return status;
		}
		if native != .Ok
		{
			status = session_showcase_create_status(s);
			return status;
		}
		s.observation.budget = budget-reserved;
		s.step_timing = {availability=.Available, workers=owner.description.threading.worker_count,
			iterations=owner.description.solve.velocity_iterations, substeps=owner.description.solve.substeps};
		handles = destruction_blast_cover.case_body_handles(owner);
		s.extent, s.timestep = 0, destruction_blast_cover.TIMESTEP;
	case .Destruction_Moving_Front:
		owner: ^destruction_moving_front.Case = new(destruction_moving_front.Case);
		if owner == nil
		{
			return .Out_Of_Memory;
		}
		s.owner = owner;
		s.showcase_native_budget = budget-s.required_bytes;
		native: physics.Status = destruction_moving_front.case_create(owner, recipe.workers, s.showcase_native_budget);
		reserved += destruction_moving_front.case_storage_bytes(owner);
		s.required_bytes = reserved+size_of(observation.Observation);
		if s.required_bytes > budget
		{
			status = .Budget_Exceeded;
			return status;
		}
		if native != .Ok
		{
			status = session_showcase_create_status(s);
			return status;
		}
		s.observation.budget = budget-reserved;
		s.step_timing = {availability=.Available, workers=owner.description.threading.worker_count,
			iterations=owner.description.solve.velocity_iterations, substeps=owner.description.solve.substeps};
		handles = destruction_moving_front.case_body_handles(owner);
		s.extent, s.timestep = 0, destruction_moving_front.TIMESTEP;
	case .Destruction_Precision_Breach:
		owner: ^destruction_precision_breach.Case = new(destruction_precision_breach.Case);
		if owner == nil
		{
			return .Out_Of_Memory;
		}
		s.owner = owner;
		s.showcase_native_budget = budget-s.required_bytes;
		native: physics.Status = destruction_precision_breach.case_create(owner, recipe.workers, s.showcase_native_budget);
		reserved += destruction_precision_breach.case_storage_bytes(owner);
		s.required_bytes = reserved+size_of(observation.Observation);
		if s.required_bytes > budget
		{
			status = .Budget_Exceeded;
			return status;
		}
		if native != .Ok
		{
			status = session_showcase_create_status(s);
			return status;
		}
		s.observation.budget = budget-reserved;
		s.step_timing = {availability=.Available, workers=owner.description.threading.worker_count,
			iterations=owner.description.solve.velocity_iterations, substeps=owner.description.solve.substeps};
		handles = destruction_precision_breach.case_body_handles(owner);
		s.extent, s.timestep = 0, destruction_precision_breach.TIMESTEP;
	case .Destruction_Citadel:
		owner: ^destruction_citadel.Case = new(destruction_citadel.Case);
		if owner == nil
		{
			return .Out_Of_Memory;
		}
		s.owner = owner;
		if destruction_citadel.case_create(owner, max(1, recipe.workers)) != .Ok
		{
			return status;
		}
		s.step_timing = {availability=.Available, workers=owner.description.threading.worker_count,
			iterations=owner.description.solve.velocity_iterations, substeps=owner.description.solve.substeps};
		handles = destruction_citadel.case_body_handles(owner);
		s.extent, s.timestep = destruction_citadel.STEPS, destruction_citadel.TIMESTEP;
	case .Destruction_Slice, .Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound:
		owner: ^destruction_slice.Case = new(destruction_slice.Case);
		if owner == nil
		{
			return .Out_Of_Memory;
		}
		s.owner = owner;
		fragment_collider: destruction_slice.Fragment_Collider;
		fragment_collider, _ = slice_configuration(recipe.scenario);
		if destruction_slice.case_create(owner, max(1, recipe.workers), fragment_collider) != .Ok
		{
			return status;
		}
		reserved += destruction_slice.case_storage_bytes(owner);
		s.required_bytes = reserved+size_of(observation.Observation);
		if s.required_bytes > budget
		{
			status = .Budget_Exceeded;
			return status;
		}
		s.observation.budget = budget-reserved;
		s.step_timing = {availability=.Available, workers=owner.description.threading.worker_count,
			iterations=owner.description.solve.velocity_iterations, substeps=owner.description.solve.substeps,
			impact_tick=-1};
		handles = destruction_slice.case_initial_bodies(owner);
		s.extent, s.timestep = 0, destruction_slice.TIMESTEP;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		status = session_bridge_observation(s, owner);
	case ^destruction_blast_cover.Case, ^destruction_moving_front.Case, ^destruction_precision_breach.Case:
		status = session_showcase_sync(s, .Initial);
	case:
		status = observation.observation_create(&s.observation, session_world(s), handles);
	}
	if status != .Ok
	{
		return status;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_slice.Case:
		status = session_slice_observation(s, owner);
		if status != .Ok
		{
			return status;
		}
	case ^destruction_citadel.Case:
		status = session_citadel_observation(s, owner);
		if status != .Ok
		{
			return status;
		}
	case ^sweep_queries.Case:
		status = observation.observation_add_shape(&s.observation, &owner.world, owner.moving_shape,
			observation.copy_pose(sweep_queries.SWEEP_POSE), {.Query});
		if status != .Ok
		{
			return status;
		}
	case ^overlap_and_events.Case:
		status = observation.observation_add_shape(&s.observation, &owner.world, owner.query_shape, scene.IDENTITY, {.Query});
		if status != .Ok
		{
			return status;
		}
	case ^direct_collision_queries.Case:
		status = observation.observation_add_shape(&s.observation, &owner.world, owner.sphere, observation.copy_pose(owner.pose), {.Query});
		if status != .Ok
		{
			return status;
		}
		status = observation.observation_add_shape(&s.observation, &owner.world, owner.box);
		if status != .Ok
		{
			return status;
		}
	}
	overlays: int = 4 if recipe.scenario == .Ray_Queries else 2;
	if recipe.scenario == .Batched_Queries
	{
		overlays = 38;
	}
	#partial switch owner in s.owner
	{
	case ^cloth.Case: overlays = len(owner.links);
	case ^rope.Case: overlays = len(owner.bodies)-1;
	case ^ragdoll.Case: overlays = 2*len(ragdoll.LINKS);
	case ^direct_collision_queries.Case: overlays = 9;
	case ^character_controller.Case: overlays = 4;
	case ^vehicle.Case: overlays = 4;
	case ^tank_controller.Case: overlays = 6;
	case ^triggers.Case: overlays = 56;
	case ^impulses_solver_contacts.Case, ^overlap_and_events.Case: overlays = 36;
	case ^destruction_citadel.Case: overlays = 1;
	case ^destruction_blast_cover.Case, ^destruction_moving_front.Case: overlays = 2;
	case ^destruction_precision_breach.Case: overlays = 1;
	}
	s.observation.overlay_capacity = overlays;
	metrics: int = 5;
	#partial switch recipe.scenario
	{
	case .Destruction_Connectivity: metrics = bridge_art.BRIDGE_FRAME_METRIC_CAPACITY;
	case .Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach: metrics = 9;
	case .Destruction_Citadel: metrics = 7;
	case .Destruction_Slice, .Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound: metrics = 6;
	}
	status = observation.observation_reserve(&s.observation, instances=len(s.observation.packet.entities), overlays=overlays+s.observation.part_capacity, metrics=metrics);
	if status != .Ok
	{
		return status;
	}
	status = session_observe(s);
	if status == .Ok
	{
		s.state = .Paused;
	}
	return status;
}
