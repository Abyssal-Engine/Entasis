package scenarios

import collections "entasis:collections"
import destruction "entasis:destruction"
import memory "entasis:memory"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import assets "entasis_examples:showcases/destruction_assets"
import destruction_connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import moving_front_art "entasis_examples:showcases/destruction_moving_front/presentation"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"

Showcase_Front_Action :: moving_front_art.Action;
Showcase_Stop :: assets.Fracture_Stop;

session_showcase_stop :: proc "contextless" (s: ^Session) -> Showcase_Stop
{
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		if owner.last_batch_numerical_refusals > 0
		{
			return .Mixed_Precision if owner.last_batch_completed > 0 else .Precision_Limit;
		}
		if owner.last_batch_material_limited == .Present
		{
			return .Material_Limit;
		}
	case ^destruction_blast_cover.Case: return owner.stop;
	case ^destruction_moving_front.Case:
		if owner.material_limited == .Present && (owner.stop == .None || owner.stop == .Obstruction)
		{
			return .Material_Limit;
		}
		return owner.stop;
	case ^destruction_precision_breach.Case: return owner.stop;
	}
	return .None;
}

session_showcase_clear_result :: proc "contextless" (s: ^Session) -> assets.Fracture_Clear
{
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case: return owner.clear;
	case ^destruction_blast_cover.Case: return owner.clear;
	case ^destruction_moving_front.Case: return owner.clear;
	case ^destruction_precision_breach.Case: return owner.clear;
	}
	return {};
}

session_showcase_clear_rubble :: proc(s: ^Session, shared_spare: u64, denial: ^Step_Budget_Denial) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	live: ^assets.Fracture_Live_Bodies;
	world: ^physics.World;
	pool: ^memory.Buffer_Pool;
	native: ^destruction.Session;
	clear: ^assets.Fracture_Clear;
	revision: ^u32;
	stop: ^assets.Fracture_Stop;
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		before: u64 = destruction_connectivity.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		session_bridge_publication_budget(s, shared_spare);
		cleared, native_status := destruction_connectivity.case_clear_rubble(owner, &backing);
		changed: collections.Presence_Status = .Present if cleared.count != 0 else .Missing;
		return session_showcase_native_action_result(s, native_status, changed, backing, shared_spare, before, denial);
	case ^destruction_blast_cover.Case:
		live, world, pool, native, clear, revision = &owner.live, &owner.world, &owner.world_pool, &owner.session, &owner.clear, &owner.topology_revision;
		stop = &owner.stop;
	case ^destruction_moving_front.Case:
		live, world, pool, native, clear, revision = &owner.live, &owner.world, &owner.world_pool, &owner.session, &owner.clear, &owner.topology_revision;
		stop = &owner.stop;
	case ^destruction_precision_breach.Case:
		live, world, pool, native, clear, revision = &owner.live, &owner.world, &owner.world_pool, &owner.session, &owner.clear, &owner.topology_revision;
		stop = &owner.stop;
	case: return .Unsupported;
	}
	before: u64 = session_showcase_storage_bytes(s);
	backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
	status: physics.Status;
	clear^, status = assets.fracture_clear_rubble(live, world, pool, native, &backing);
	if status == .Ok
	{
		stop^ = .None;
		if owner, front := s.owner.(^destruction_moving_front.Case); front
		{
			owner.material_limited = .Missing;
		}
	}
	if clear.count != 0
	{
		revision^ += 1;
	}
	changed: collections.Presence_Status = .Present if clear.count != 0 else .Missing;
	return session_showcase_native_action_result(s, status, changed, backing, shared_spare, before, denial);
}

Connectivity_Target :: destruction_connectivity.Target;
Connectivity_Target_State :: destruction_connectivity.Target_State;
Connectivity_Hit_Result :: destruction_connectivity.Hit_Result;
Connectivity_Release_State :: destruction_connectivity.Release_State;

Connectivity_State :: struct
{
	shots, impacts, cuts, flying, payload_bodies, supported_payload: int,
	released: Connectivity_Release_State,
	last_hit: Connectivity_Target,
	last_result: Connectivity_Hit_Result,
}

session_connectivity_state :: proc(s: ^Session) -> (Connectivity_State, scene.Status)
{
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		return {shots=owner.launch_count, impacts=owner.shot_impact_count, cuts=owner.runtime_cut_count, flying=destruction_connectivity.case_projectiles_in_flight(owner), payload_bodies=owner.payload_body_count,
			supported_payload=owner.supported_payload_members, released=owner.released,
			last_hit=owner.last_hit, last_result=owner.last_hit_result}, .Ok;
	}
	return {}, .Unsupported;
}

session_connectivity_target :: proc(s: ^Session, ray: physics.Ray) -> (Connectivity_Target, scene.Status)
{
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		target: Connectivity_Target;
		status: physics.Status;
		target, status = destruction_connectivity.case_target(owner, ray);
		if status == .Not_Found
		{
			return target, .End;
		}
		return target, .Ok if status == .Ok else .Invalid_Data;
	}
	return {}, .Unsupported;
}

// observe paused live edits after native damage and publication
session_showcase_action_result :: proc(s: ^Session, native: physics.Status, admitted: collections.Presence_Status = .Missing) -> scene.Status
{
	if native == .Not_Found && admitted == .Missing
	{
		return .End;
	}
	if native != .Ok
	{
		if admitted == .Present
		{
			s.state = .Failed;
		}
		return .Invalid_Data;
	}
	status: scene.Status = session_showcase_sync(s);
	if status == .Ok
	{
		status = session_observe(s);
	}
	if status != .Ok
	{
		s.state = .Failed;
	}
	return status;
}

session_showcase_native_action_result :: proc(s: ^Session, native: physics.Status, admitted: collections.Presence_Status,
	backing: memory.Backing_Budget, shared_spare, before: u64, denial: ^Step_Budget_Denial) -> scene.Status
{
	no_cut: collections.Presence_Status = .Present if native == .Not_Found && admitted == .Missing else .Missing;
	status: scene.Status = session_showcase_native_result(s, native, backing, shared_spare, before, denial, no_cut);
	if status == .Ok
	{
		status = session_observe(s);
	}
	if status != .Ok && status != .End && (native == .Ok || native == .Shape_In_Use || admitted == .Present)
	{
		s.state = .Failed;
	}
	return status;
}

session_showcase_action_admit :: proc "contextless" (state: Session_State) -> scene.Status
{
	switch state
	{
	case .Paused, .Running: return .Ok;
	case .Completed: return .End;
	case .Loading, .Failed, .Cleanup_Blocked: return .Invalid_Data;
	}
	unreachable();
}

session_connectivity_launch :: proc(s: ^Session, ray: physics.Ray, focus_distance: f32,
	shared_spare: u64 = max(u64), denial: ^Step_Budget_Denial = nil) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case:
		before: u64 = destruction_connectivity.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		session_bridge_publication_budget(s, shared_spare);
		changed: collections.Presence_Status;
		status: physics.Status = destruction_connectivity.case_launch(owner, ray, focus_distance, &changed);
		return session_showcase_native_action_result(s, status, changed, backing, shared_spare, before, denial);
	}
	return .Unsupported;
}

session_blast_place :: proc(s: ^Session, ray: physics.Ray) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_blast_cover.Case:
		return session_showcase_action_result(s, destruction_blast_cover.case_place_charge_ray(owner, ray));
	}
	return .Unsupported;
}

session_blast_detonate :: proc(s: ^Session, shared_spare: u64 = max(u64), denial: ^Step_Budget_Denial = nil) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_blast_cover.Case:
		before: u64 = destruction_blast_cover.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		admitted: collections.Presence_Status;
		native: physics.Status = destruction_blast_cover.case_detonate(owner, &admitted, &backing);
		return session_showcase_native_action_result(s, native, admitted, backing, shared_spare, before, denial);
	}
	return .Unsupported;
}

session_blast_strength :: proc(s: ^Session, strength: f32) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_blast_cover.Case:
		return session_showcase_action_result(s, destruction_blast_cover.case_place_charge(owner, owner.charge, strength));
	}
	return .Unsupported;
}

session_front_place :: proc(s: ^Session, ray: physics.Ray, shared_spare: u64 = max(u64),
	denial: ^Step_Budget_Denial = nil) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_moving_front.Case:
		before: u64 = destruction_moving_front.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		native: physics.Status = destruction_moving_front.case_front_place(owner, ray);
		return session_showcase_native_action_result(s, native, .Missing, backing, shared_spare, before, denial);
	}
	return .Unsupported;
}

session_moving_front_action :: proc(s: ^Session, action: Showcase_Front_Action, shared_spare: u64 = max(u64),
	denial: ^Step_Budget_Denial = nil) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_moving_front.Case:
		before: u64 = destruction_moving_front.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		native: physics.Status;
		switch action
		{
		case .Start: native = destruction_moving_front.case_front_motion(owner, .Advancing);
		case .Pause: native = destruction_moving_front.case_front_motion(owner, .Paused);
		case .Reverse: native = destruction_moving_front.case_front_reverse(owner);
		}
		return session_showcase_native_action_result(s, native, .Missing, backing, shared_spare, before, denial);
	}
	return .Unsupported;
}

session_breach_hit :: proc(s: ^Session, ray: physics.Ray, shared_spare: u64 = max(u64),
	denial: ^Step_Budget_Denial = nil) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_precision_breach.Case:
		before: u64 = destruction_precision_breach.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		admitted: collections.Presence_Status;
		native: physics.Status = destruction_precision_breach.case_hit(owner, ray, &admitted, &backing);
		return session_showcase_native_action_result(s, native, admitted, backing, shared_spare, before, denial);
	}
	return .Unsupported;
}

session_breach_test_opening :: proc(s: ^Session, shared_spare: u64 = max(u64),
	denial: ^Step_Budget_Denial = nil) -> scene.Status
{
	admission: scene.Status = session_showcase_action_admit(s.state);
	if admission != .Ok
	{
		return admission;
	}
	#partial switch owner in s.owner
	{
	case ^destruction_precision_breach.Case:
		before: u64 = destruction_precision_breach.case_storage_bytes(owner);
		backing: memory.Backing_Budget = session_showcase_backing(s, shared_spare);
		admitted: collections.Presence_Status;
		native: physics.Status = destruction_precision_breach.case_test_opening(owner, &admitted);
		return session_showcase_native_action_result(s, native, admitted, backing, shared_spare, before, denial);
	}
	return .Unsupported;
}
