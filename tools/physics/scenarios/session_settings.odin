package scenarios

import "core:fmt"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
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
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"

example_fixture_size :: proc(scenario: Scenario) -> u64
{
	#partial switch scenario
	{
	case .Falling_Box: return size_of(falling_box.Case);
	case .Box_Pile_Batch: return size_of(box_pile_batch.Case);
	case .Compounds: return size_of(compounds.Case);
	case .Constraints: return size_of(constraints.Case);
	case .Kinematic_Platform: return size_of(kinematic_platform.Case);
	case .Per_Body_Gravity: return size_of(per_body_gravity.Case);
	case .Continuous_Collision: return size_of(continuous_collision.Case);
	case .Substepping: return size_of(substepping.Case);
	case .Gyroscope: return size_of(gyroscope.Case);
	case .Convex_Hulls: return size_of(convex_hulls.Case);
	case .Ray_Queries: return size_of(ray_queries.Case);
	case .Sweep_Queries: return size_of(sweep_queries.Case);
	case .Batched_Queries: return size_of(batched_queries.Case);
	case .Meshes: return size_of(meshes.Case);
	case .Cloth: return size_of(cloth.Case);
	case .Rope: return size_of(rope.Case);
	case .Materials_And_Filtering: return size_of(materials_and_filtering.Case);
	case .Ragdoll: return size_of(ragdoll.Case);
	case .Direct_Collision_Queries: return size_of(direct_collision_queries.Case);
	case .Impulses_Solver_Contacts: return size_of(impulses_solver_contacts.Case);
	case .Overlap_And_Events: return size_of(overlap_and_events.Case);
	case .Custom_Shape: return size_of(custom_shape.Case);
	case .Character_Controller: return size_of(character_controller.Case);
	case .Vehicle: return size_of(vehicle.Case);
	case .Tank_Controller: return size_of(tank_controller.Case);
	case .Triggers: return size_of(triggers.Case);
	case .Destruction_Connectivity: return size_of(destruction_connectivity.Case);
	case .Destruction_Blast_Cover: return size_of(destruction_blast_cover.Case);
	case .Destruction_Moving_Front: return size_of(destruction_moving_front.Case);
	case .Destruction_Precision_Breach: return size_of(destruction_precision_breach.Case);
	case .Destruction_Citadel: return size_of(destruction_citadel.Case);
	case .Destruction_Slice, .Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound:
		return size_of(destruction_slice.Case);
	}
	return 0;
}

GYROSCOPE_MODE_LABELS :: [physics.Angular_Integration_Mode]string{
	.Nonconserving="nonconserving",
	.Conserve_Momentum="conserve-momentum",
	.Conserve_Momentum_With_Gyroscopic_Torque="gyroscopic-torque",
};

session_settings :: proc(s: ^Session, buffer: []u8) -> (string, scene.Availability, scene.Status)
{
	description: physics.World_Description;
	#partial switch owner in s.owner
	{
	case ^falling_box.Case: description = owner.description;
	case ^box_pile_batch.Case: description = owner.description;
	case ^compounds.Case: description = owner.description;
	case ^constraints.Case: description = owner.description;
	case ^kinematic_platform.Case: description = owner.description;
	case ^per_body_gravity.Case: description = owner.description;
	case ^continuous_collision.Case: description = owner.description;
	case ^substepping.Case: description = owner.description;
	case ^gyroscope.Case: description = owner.description;
	case ^convex_hulls.Case: description = owner.description;
	case ^ray_queries.Case: description = owner.description;
	case ^sweep_queries.Case: description = owner.description;
	case ^batched_queries.Case: description = owner.description;
	case ^meshes.Case: description = owner.description;
	case ^cloth.Case: description = owner.description;
	case ^rope.Case: description = owner.description;
	case ^materials_and_filtering.Case: description = owner.description;
	case ^ragdoll.Case: description = owner.description;
	case ^direct_collision_queries.Case: description = owner.description;
	case ^impulses_solver_contacts.Case: description = owner.description;
	case ^overlap_and_events.Case: description = owner.description;
	case ^custom_shape.Case: description = owner.description;
	case ^character_controller.Case: description = owner.description;
	case ^vehicle.Case: description = owner.description;
	case ^tank_controller.Case: description = owner.description;
	case ^triggers.Case: description = owner.description;
	case ^destruction_connectivity.Case: description = owner.description;
	case ^destruction_blast_cover.Case: description = owner.description;
	case ^destruction_moving_front.Case: description = owner.description;
	case ^destruction_precision_breach.Case: description = owner.description;
	case ^destruction_citadel.Case: description = owner.description;
	case ^destruction_slice.Case: description = owner.description;
	}
	policy: string = "built-in";
	detail_buffer: [1024]u8;
	#partial switch owner in s.owner
	{
	case ^per_body_gravity.Case:
		description.damping = {owner.gravity_policy.linear_damping, owner.gravity_policy.angular_damping};
		values: [2]physics.Vector3 = per_body_gravity.GRAVITIES;
		policy = fmt.bprintf(detail_buffer[:], "per-body-gravity=%.9g,%.9g,%.9g|%.9g,%.9g,%.9g",
			values[0].x, values[0].y, values[0].z, values[1].x, values[1].y, values[1].z);
	case ^gyroscope.Case:
		description.gravity = owner.pose_policy.gravity;
		description.damping = {owner.pose_policy.linear_damping, owner.pose_policy.angular_damping};
		angular: physics.Vector3 = gyroscope.INITIAL_ANGULAR_VELOCITY;
		policy = fmt.bprintf(detail_buffer[:], "cycles=%s,%s;steps-per-cycle=%d;reset-between-cycles=1;initial-angular-velocity=%.6g,%.6g,%.6g",
			GYROSCOPE_MODE_LABELS[gyroscope.INTEGRATION_MODES[0]], GYROSCOPE_MODE_LABELS[gyroscope.INTEGRATION_MODES[1]],
			gyroscope.STEPS_PER_CASE, angular.x, angular.y, angular.z);
	case ^materials_and_filtering.Case:
		description.gravity = owner.pose_policy.gravity;
		description.damping = {owner.pose_policy.linear_damping, owner.pose_policy.angular_damping};
		friction, recovery: physics.Vector3 = materials_and_filtering.FRICTION_GRAVITY, materials_and_filtering.RECOVERY_GRAVITY;
		policy = fmt.bprintf(detail_buffer[:],
			"cycles=friction-%.6g,friction-%.6g,recovery-%.6g,recovery-%.6g;steps-per-cycle=%d,%d,%d,%d;reset-between-cycles=1;friction-gravity=%.6g,%.6g,%.6g;recovery-gravity=%.6g,%.6g,%.6g;layers=all",
			materials_and_filtering.CYCLE_FRICTION[0], materials_and_filtering.CYCLE_FRICTION[1],
			materials_and_filtering.CYCLE_RECOVERY[2], materials_and_filtering.CYCLE_RECOVERY[3],
			materials_and_filtering.FRICTION_STEPS, materials_and_filtering.FRICTION_STEPS,
			materials_and_filtering.RECOVERY_STEPS, materials_and_filtering.RECOVERY_STEPS,
			friction.x, friction.y, friction.z, recovery.x, recovery.y, recovery.z);
	case ^ragdoll.Case:
		description.gravity = owner.pose_policy.gravity;
		description.damping = {owner.pose_policy.linear_damping, owner.pose_policy.angular_damping};
		policy = "layer-material;allow=ragdoll-ground;deny=ragdoll-ragdoll;links=ball-socket,swing-limit,twist-limit";
	case ^vehicle.Case:
		description.gravity = owner.pose_policy.gravity;
		description.damping = {owner.pose_policy.linear_damping, owner.pose_policy.angular_damping};
		policy = fmt.bprintf(detail_buffer[:], "layer-material;deny=vehicle-vehicle;material=%.6g,%.6g,%.6g,%.6g;wheels=%d;input=throttle,steering",
			vehicle.MATERIAL_FRICTION, vehicle.MATERIAL_RECOVERY, vehicle.MATERIAL_SPRING_FREQUENCY, vehicle.MATERIAL_SPRING_DAMPING,
			len(vehicle.MOUNTS));
	case ^tank_controller.Case:
		description.gravity = owner.pose_policy.gravity;
		description.damping = {owner.pose_policy.linear_damping, owner.pose_policy.angular_damping};
		policy = fmt.bprintf(detail_buffer[:], "layer-material;deny=tank-tank;wheels=%d;input=left-track,right-track", len(owner.mounts));
	case ^substepping.Case:
		policy = fmt.bprintf(detail_buffer[:], "cycles=substeps-%d,substeps-%d;steps-per-cycle=%d;reset-between-cycles=1",
			substepping.SUBSTEPS[0], substepping.SUBSTEPS[1], substepping.STEPS_PER_CASE);
	case ^continuous_collision.Case:
		labels: [physics.Continuous_Detection_Mode]string = {.Discrete="discrete", .Passive="passive", .Continuous="continuous"};
		first, second: physics.Continuous_Detection = continuous_collision.case_continuity(0), continuous_collision.case_continuity(1);
		policy = fmt.bprintf(detail_buffer[:], "cycles=%s,%s;steps-per-cycle=%d;reset-between-cycles=1",
			labels[first.mode], labels[second.mode], continuous_collision.STEPS_PER_CASE);
	case ^triggers.Case:
		policy = fmt.bprintf(detail_buffer[:],
			"cycles=whole-sensors,nested-mixed-parts;steps-per-cycle=%d,%d;reset-between-cycles=1;stepper-max-steps=%d;events=parent,parts,contacts;single-drain=1",
			triggers.WHOLE_SENSOR_STEPS, triggers.MIXED_PART_STEPS, triggers.STEPPER_MAX_STEPS);
	case ^custom_shape.Case:
		policy = fmt.bprintf(detail_buffer[:], "registered-native-sphere;radius=%.9g;query=ray", owner.shape_value.radius);
	case ^character_controller.Case:
		policy = "sweep-controller;input=horizontal-movement;authored-ground-sweep";
	case ^destruction_connectivity.Case:
		policy = fmt.bprintf(detail_buffer[:], "masonry-connectivity;support-chunks=%d;bonds=%d;input=sphere-launch;impact=collision-speed-gated;extent=open-ended;topology-updates=continuous",
			len(owner.asset.chunks), len(owner.asset.bonds));
	case ^destruction_citadel.Case:
		policy = fmt.bprintf(detail_buffer[:], "runtime-convex-cut;scripted-projectile;solid-roots=%d;max-cuts=%d;max-leaves=%d;triggers=localized-contacts,support-loss;topology-updates=continuous",
			destruction_citadel.ROOT_COUNT, destruction_citadel.MAX_CUTS, destruction_citadel.MAX_LEAVES);
	case ^destruction_slice.Case:
		policy = fmt.bprintf(detail_buffer[:], "runtime-convex-cut;fragment-collider=%v;root-space-pointer-path;solid-roots=%d;storage=growing-stable-blocks;extent=open-ended;topology-updates=incremental",
			owner.fragment_collider, destruction_slice.ROOT_COUNT);
	}
	if len(policy) == len(detail_buffer)
	{
		return "", .Unavailable, .Invalid_Data;
	}
	catalog: [Scenario]Descriptor = CATALOG;
	settings: string = fmt.bprintf(buffer,
		"fixture=%s;policy=%s;input=%v;axis=%v;operations=%d;timestep=%.9g;current-cycle=%d;workers=%d;gravity=%.9g,%.9g,%.9g;damping=%.9g,%.9g;velocity-iterations=%d;substeps=%d;fallback-threshold=%d;profiling=%d",
		catalog[s.recipe.scenario].id, policy, s.recipe.input, s.axis, s.extent, s.timestep, s.cycle,
		description.threading.worker_count, description.gravity.x, description.gravity.y, description.gravity.z,
		description.damping.linear, description.damping.angular, description.solve.velocity_iterations, description.solve.substeps,
		description.solve.fallback_batch_threshold, 1 if description.profiling else 0);
	if len(settings) == len(buffer)
	{
		return "", .Unavailable, .Invalid_Data;
	}
	return settings, .Available, .Ok;
}
