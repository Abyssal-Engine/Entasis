package scenarios

import destruction "entasis:destruction"
import observation "entasis_tools:physics/observation"
import memory "entasis:memory"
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
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"
import scene "entasis_tools:physics/scene"

Session_State :: enum
{
	Loading, Paused, Running, Completed, Failed, Cleanup_Blocked,
}
Step_Timing :: struct
{
	availability, destruction_sample: scene.Availability,
	physics_ns, cut_ns, destruction_ns: i64,
	workers, iterations, substeps: i32,
	tick, impact_tick, cut_count: int,
}

Step_Budget_Scope :: enum
{
	None, Native, Shared, Observation,
}

// a byte denial compares the request and ceiling at the same checkpoint
Step_Budget_Denial :: struct
{
	scope: Step_Budget_Scope,
	required, available: u64,
}

Session :: struct
{
	recipe: Recipe,
	owner: Owner,
	pool: physics.Buffer_Pool,
	observation: observation.Observation,
	state: Session_State,
	tick, extent, cycle: int,
	showcase_revision: u32,
	showcase_topology_changed: scene.Availability,
	showcase_native_budget: u64,
	bridge_publication_budget: u64,
	bridge_publication_status: scene.Status,
	bridge_projectile_entities: [destruction_connectivity.PROJECTILE_COUNT]u32,
	phase: scene.Phase,
	timestep: f32,
	axis: scene.Time_Axis,
	required_bytes: u64,
	step_timing: Step_Timing,
}

// a recipe bounds visible observations, including the initial state. a zero
// native extent is open-ended. the cursor retains its representable horizon
session_frame_count :: proc "contextless" (s: ^Session) -> int
{
	count: int = max(int);
	if s.extent > 0
	{
		count = s.extent+1;
	}
	if s.recipe.frames > 0
	{
		count = min(count, s.recipe.frames);
	}
	return count;
}

// viewer_spare also bounds native Slice growth. observation_spare lets capture
// rebase observation against the shared limit without bounding native Slice
session_step :: proc(s: ^Session, input: scene.Input = {},
	viewer_spare: u64 = max(u64), denial: ^Step_Budget_Denial = nil,
	observation_spare: u64 = max(u64)) -> scene.Status
{
	if denial != nil
	{
		denial^ = {};
	}
	catalog: [Scenario]Descriptor = CATALOG;
	if u32(input.mode) > u32(scene.Input_Mode.Live) || scene.finite(input.x) != .Ok || scene.finite(input.y) != .Ok ||
		abs(input.x) > 1 || abs(input.y) > 1 || (input.mode == .Live && .Input not_in catalog[s.recipe.scenario].capabilities)
	{
		return .Invalid_Data;
	}
	if s.state == .Completed
	{
		return .End;
	}
	if s.state == .Failed || s.state == .Loading || s.state == .Cleanup_Blocked
	{
		return .Invalid_Data;
	}
	status: physics.Status;
	replacement: []physics.Body_Handle;
	effective_input: scene.Input = input;
	shared_spare: u64 = min(viewer_spare, observation_spare);
	switch owner in s.owner
	{
	case ^falling_box.Case:
		status = falling_box.case_step(owner);
	case ^box_pile_batch.Case:
		status = box_pile_batch.case_step(owner);
	case ^compounds.Case:
		status = compounds.case_step(owner);
	case ^constraints.Case:
		status = constraints.case_step(owner);
	case ^kinematic_platform.Case:
		status = kinematic_platform.case_step(owner);
	case ^per_body_gravity.Case:
		status = per_body_gravity.case_step(owner);
	case ^continuous_collision.Case:
		status = continuous_collision.case_step(owner);
		if owner.cycle != s.cycle
		{
			s.cycle = owner.cycle;
			replacement = ([^]physics.Body_Handle)(&owner.body)[:1];
		}
	case ^substepping.Case:
		status = substepping.case_step(owner);
		if owner.cycle != s.cycle
		{
			s.cycle = owner.cycle;
			replacement = owner.bodies[:];
		}
	case ^gyroscope.Case:
		status = gyroscope.case_step(owner);
		if owner.cycle != s.cycle
		{
			s.cycle = owner.cycle;
			replacement = ([^]physics.Body_Handle)(&owner.body)[:1];
		}
	case ^convex_hulls.Case:
		status = convex_hulls.case_step(owner);
		if status == .Ok
		{
			visual_status: scene.Status = observation.observation_add_shape(&s.observation, &owner.world, owner.shape);
			if visual_status != .Ok
			{
				s.state = .Failed;
				return visual_status;
			}
		}
	case ^ray_queries.Case:
		status = ray_queries.case_step(owner);
	case ^batched_queries.Case:
		status = batched_queries.case_step(owner);
	case ^meshes.Case:
		status = meshes.case_step(owner);
	case ^cloth.Case:
		status = cloth.case_step(owner);
	case ^rope.Case:
		status = rope.case_step(owner);
	case ^materials_and_filtering.Case:
		status = materials_and_filtering.case_step(owner);
		if owner.cycle != s.cycle
		{
			s.cycle = owner.cycle;
			replacement = ([^]physics.Body_Handle)(&owner.body)[:1];
		}
	case ^triggers.Case:
		status = triggers.case_step(owner);
		if owner.cycle != s.cycle
		{
			s.cycle = owner.cycle;
			replacement = ([^]physics.Body_Handle)(&owner.body)[:1];
		}
	case ^ragdoll.Case:
		status = ragdoll.case_step(owner);
	case ^impulses_solver_contacts.Case:
		status = impulses_solver_contacts.case_step(owner);
	case ^custom_shape.Case:
		status = custom_shape.case_step(owner);
	case ^character_controller.Case:
		if input.mode == .Scripted
		{
			movement: physics.Vector2 = character_controller.SCRIPTED_MOVEMENT;
			effective_input.x, effective_input.y = movement.x, movement.y;
		}
		status = character_controller.case_step(owner, {effective_input.x, effective_input.y});
	case ^vehicle.Case:
		steering: f32 = vehicle.steering_from_input(input.y);
		if input.mode == .Scripted
		{
			controls: physics.Vector2 = vehicle.SCRIPTED_INPUT;
			effective_input.x, effective_input.y, steering = controls.x, controls.y, vehicle.SCRIPTED_STEERING;
		}
		status = vehicle.case_control(owner, effective_input.x, steering);
		if status == .Ok
		{
			status = vehicle.case_step(owner);
		}
	case ^tank_controller.Case:
		if input.mode == .Scripted
		{
			tracks: physics.Vector2 = tank_controller.SCRIPTED_TRACKS;
			effective_input.x, effective_input.y = tracks.x, tracks.y;
		}
		status = tank_controller.case_control(owner, {effective_input.x, effective_input.y});
		if status == .Ok
		{
			status = tank_controller.case_step(owner);
		}
	case ^overlap_and_events.Case:
		status = overlap_and_events.case_step(owner);
	case ^direct_collision_queries.Case:
		status = direct_collision_queries.case_step(owner);
		if status == .Ok
		{
			s.observation.previews[0].pose = observation.copy_pose(owner.pose);
			if owner.tick == 3
			{
				visual_status: scene.Status = observation.observation_remove(&s.observation, .Shape, i32(owner.box.packed));
				if visual_status == .Ok
				{
					_, visual_status = observation.observation_add(&s.observation, &owner.world, .Static, owner.static.value);
				}
				if visual_status != .Ok
				{
					s.state = .Failed;
					return visual_status;
				}
			}
		}
	case ^destruction_connectivity.Case:
		native_before: u64 = destruction_connectivity.case_storage_bytes(owner);
		operation_retained: u64 = native_before;
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		session_bridge_publication_budget(s, shared_spare);
		if effective_input.mode == .Scripted
		{
			status = destruction_connectivity.case_scripted_step(owner, &backing, &operation_retained);
		}
		else
		{
			status = destruction_connectivity.case_step(owner, &backing, &operation_retained);
		}
		s.step_timing.physics_ns = owner.physics_ns;
		s.step_timing.destruction_ns = owner.destruction_ns;
		s.step_timing.destruction_sample = .Available if owner.destruction_ns >= 0 else .Unavailable;
		s.step_timing.tick = int(owner.tick);
		visual_status: scene.Status = session_showcase_native_result(s, status, backing, shared_spare, native_before, denial,
			operation_retained=&operation_retained);
		if visual_status != .Ok
		{
			if owner.stopped_status != .Ok || status != .Capacity_Missing || int(owner.tick) > s.tick ||
				destruction.session_has_outstanding_requests(&owner.session)
			{
				s.state = .Failed;
			}
			return visual_status;
		}
	case ^destruction_blast_cover.Case:
		native_before: u64 = destruction_blast_cover.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		if effective_input.mode == .Scripted
		{
			status = destruction_blast_cover.case_scripted_step(owner, &backing);
		}
		else
		{
			status = destruction_blast_cover.case_step(owner, &backing);
		}
		s.step_timing.physics_ns = owner.physics_ns;
		s.step_timing.tick = int(owner.tick);
		visual_status: scene.Status = session_showcase_native_result(s, status, backing, shared_spare, native_before, denial);
		if visual_status != .Ok
		{
			if owner.stopped_status != .Ok || status != .Capacity_Missing || owner.topology_revision != s.showcase_revision ||
				destruction.session_has_outstanding_requests(&owner.session)
			{
				s.state = .Failed;
			}
			return visual_status;
		}
	case ^destruction_moving_front.Case:
		native_before: u64 = destruction_moving_front.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		if effective_input.mode == .Scripted
		{
			status = destruction_moving_front.case_scripted_step(owner, &backing);
		}
		else
		{
			status = destruction_moving_front.case_step(owner, &backing);
		}
		s.step_timing.physics_ns = owner.physics_ns;
		s.step_timing.tick = int(owner.tick);
		visual_status: scene.Status = session_showcase_native_result(s, status, backing, shared_spare, native_before, denial);
		if visual_status != .Ok
		{
			s.state = .Failed;
			return visual_status;
		}
	case ^destruction_precision_breach.Case:
		native_before: u64 = destruction_precision_breach.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		if effective_input.mode == .Scripted
		{
			status = destruction_precision_breach.case_scripted_step(owner, &backing);
		}
		else
		{
			status = destruction_precision_breach.case_step(owner, &backing);
		}
		s.step_timing.physics_ns = owner.physics_ns;
		s.step_timing.tick = int(owner.tick);
		visual_status: scene.Status = session_showcase_native_result(s, status, backing, shared_spare, native_before, denial);
		if visual_status != .Ok
		{
			s.state = .Failed;
			return visual_status;
		}
	case ^destruction_slice.Case:
		revision: u32 = owner.topology_revision;
		native_before: u64 = destruction_slice.case_storage_bytes(owner) if shared_spare != max(u64) else 0;
		admission: destruction_slice.Case_Admission;
		if effective_input.mode == .Scripted
		{
			status = destruction_slice.case_scripted_step(owner, viewer_spare, &admission);
		}
		else
		{
			status = destruction_slice.case_step(owner, viewer_spare, &admission);
		}
		s.step_timing.physics_ns = owner.physics_ns;
		s.step_timing.cut_ns = owner.cut_ns;
		s.step_timing.tick = owner.tick;
		s.step_timing.cut_count = owner.cut_count;
		if status == .Capacity_Missing && admission.outcome != .None
		{
			s.state = .Failed;
			if admission.outcome == .Out_Of_Memory
			{
				return .Out_Of_Memory;
			}
			if denial != nil
			{
				denial^ = {.Native, admission.required, admission.available};
			}
			return .Budget_Exceeded;
		}
		if status == .Ok
		{
			visual_status: scene.Status = .Ok;
			if shared_spare != max(u64)
			{
				visual_status = session_step_observation_budget(s, shared_spare, native_before,
					destruction_slice.case_storage_bytes(owner), denial);
			}
			if visual_status == .Ok && owner.topology_revision != revision
			{
				visual_status = session_slice_replace(s, owner);
			}
			if visual_status != .Ok
			{
				s.state = .Failed;
				return visual_status;
			}
		}
	case ^destruction_citadel.Case:
		revision: u32 = owner.topology_revision;
		status = destruction_citadel.case_step(owner);
		s.step_timing.physics_ns = owner.physics_ns;
		s.step_timing.cut_ns = owner.cut_ns;
		s.step_timing.tick = owner.tick;
		s.step_timing.impact_tick = owner.impact_tick;
		s.step_timing.cut_count = owner.cut_count;
		if status == .Ok && owner.topology_revision != revision
		{
			visual_status: scene.Status = session_citadel_replace(s, owner);
			if visual_status != .Ok
			{
				s.state = .Failed;
				return visual_status;
			}
		}
	case ^sweep_queries.Case:
		status = sweep_queries.case_step(owner);
		if status == .Ok
		{
			origin: scene.Vec3 = observation.copy_vector(sweep_queries.SWEEP_POSE.position);
			velocity: scene.Vec3 = observation.copy_vector(sweep_queries.SWEEP_VELOCITY.linear);
			s.observation.previews[0].pose.position = origin+velocity*owner.hit.sweep.t0;
		}
	}
	if status != .Ok
	{
		s.state = .Failed;
		return .Invalid_Data;
	}
	s.tick += 1;
	s.phase = .Active;
	if len(replacement) > 0
	{
		observation.observation_clear(&s.observation);
		visual_status: scene.Status = observation.observation_create(&s.observation, session_world(s), replacement);
		if visual_status != .Ok
		{
			s.state = .Failed;
			return visual_status;
		}
		s.phase = .Reset;
	}
	if s.extent > 0 && s.tick == s.extent
	{
		s.state = .Completed;
		s.phase = .Completed;
		#partial switch owner in s.owner
		{
		case ^destruction_slice.Case:
			if destruction_slice.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^destruction_citadel.Case:
			if destruction_citadel.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^falling_box.Case:
			if falling_box.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^box_pile_batch.Case:
			if box_pile_batch.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^compounds.Case:
			if compounds.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^meshes.Case:
			if meshes.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^cloth.Case:
			if cloth.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^rope.Case:
			if rope.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^materials_and_filtering.Case:
			if materials_and_filtering.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^ragdoll.Case:
			if ragdoll.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^character_controller.Case:
			if character_controller.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^vehicle.Case:
			if vehicle.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^tank_controller.Case:
			if tank_controller.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^constraints.Case:
			if constraints.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^kinematic_platform.Case:
			if kinematic_platform.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^per_body_gravity.Case:
			if per_body_gravity.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^continuous_collision.Case:
			if continuous_collision.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^substepping.Case:
			if substepping.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		case ^gyroscope.Case:
			if gyroscope.case_check(owner) != .Ok
			{
				s.state = .Failed;
				return .Invalid_Data;
			}
		}
	}
	s.observation.packet.frame.input = effective_input;
	observed: scene.Status = session_observe(s);
	if observed != .Ok && s.observation.retention == .Current
	{
		s.state = .Failed;
	}
	return observed;
}
