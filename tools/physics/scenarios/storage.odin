package scenarios

import collections "entasis:collections"
import memory "entasis:memory"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import destruction_slice "entasis_examples:showcases/destruction_slice"
import destruction_connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction_blast_cover "entasis_examples:showcases/destruction_blast_cover"
import destruction_moving_front "entasis_examples:showcases/destruction_moving_front"
import destruction_precision_breach "entasis_examples:showcases/destruction_precision_breach"

session_bytes :: proc(s: ^Session) -> u64
{
	bytes: u64 = observation.observation_bytes(&s.observation)+example_fixture_size(s.recipe.scenario)+size_of(Session)-size_of(observation.Observation)-size_of(s.pool);
	#partial switch owner in s.owner
	{
	case ^destruction_slice.Case:
		bytes += destruction_slice.case_storage_bytes(owner);
	}
	return bytes+session_showcase_storage_bytes(s);
}

session_step_observation_budget :: proc(s: ^Session, shared_spare, before, after: u64,
	denial: ^Step_Budget_Denial) -> scene.Status
{
	if after > before && after-before > shared_spare
	{
		if denial != nil
		{
			denial^ = {.Shared, after-before, shared_spare};
		}
		return .Budget_Exceeded;
	}
	s.observation.budget = observation.observation_bytes(&s.observation)+shared_spare+before-after;
	return .Ok;
}

session_showcase_storage_bytes :: proc(s: ^Session) -> u64
{
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case: return destruction_connectivity.case_storage_bytes(owner);
	case ^destruction_blast_cover.Case: return destruction_blast_cover.case_storage_bytes(owner);
	case ^destruction_moving_front.Case: return destruction_moving_front.case_storage_bytes(owner);
	case ^destruction_precision_breach.Case: return destruction_precision_breach.case_storage_bytes(owner);
	}
	return 0;
}

@(private="file")
session_showcase_allocator :: proc "contextless" (s: ^Session) -> ^assets.Fracture_Allocator
{
	#partial switch owner in s.owner
	{
	case ^destruction_connectivity.Case: return &owner.allocator;
	case ^destruction_blast_cover.Case: return &owner.allocator;
	case ^destruction_moving_front.Case: return &owner.allocator;
	case ^destruction_precision_breach.Case: return &owner.allocator;
	}
	unreachable();
}

session_showcase_backing :: proc "contextless" (s: ^Session, shared_spare: u64 = max(u64)) -> memory.Backing_Budget
{
	allocator: ^assets.Fracture_Allocator = session_showcase_allocator(s);
	shared_limit: u64 = allocator.retained + min(shared_spare, max(u64)-allocator.retained);
	return assets.fracture_allocator_budget(allocator, min(s.showcase_native_budget, shared_limit));
}

session_showcase_create_status :: proc(s: ^Session) -> scene.Status
{
	allocator: ^assets.Fracture_Allocator = session_showcase_allocator(s);
	if allocator.required > allocator.limit
	{
		s.required_bytes += allocator.required-allocator.retained;
		return .Budget_Exceeded;
	}
	return .Out_Of_Memory if allocator.allocation == .Out_Of_Memory else .Invalid_Data;
}

session_showcase_native_result :: proc(s: ^Session, native: physics.Status, backing: memory.Backing_Budget,
	shared_spare, native_before: u64, denial: ^Step_Budget_Denial, no_cut: collections.Presence_Status = .Missing,
	operation_retained: ^u64 = nil) -> scene.Status
{
	if s.recipe.scenario == .Destruction_Connectivity && s.bridge_publication_status != .Ok
	{
		if s.bridge_publication_status == .Budget_Exceeded && denial != nil
		{
			denial^ = {.Observation, s.observation.required_bytes, s.observation.budget};
		}
		return s.bridge_publication_status;
	}
	if native != .Ok
	{
		allocator: ^assets.Fracture_Allocator = session_showcase_allocator(s);
		if allocator.required > allocator.limit || backing.required > backing.available
		{
			if denial != nil
			{
				scope: Step_Budget_Scope = .Shared if allocator.limit < s.showcase_native_budget else .Native;
				if allocator.required > allocator.limit
				{
					denial^ = {scope, allocator.required, allocator.limit};
				}
				else
				{
					retained: u64 = operation_retained^ if operation_retained != nil else native_before;
					denial^ = {scope, retained+backing.required, retained+backing.available};
				}
			}
			return .Budget_Exceeded;
		}
		if allocator.allocation == .Out_Of_Memory || backing.allocation == .Out_Of_Memory
		{
			return .Out_Of_Memory;
		}
		if native == .Capacity_Missing
		{
			if denial != nil
			{
				denial^ = {.Native, backing.required, backing.available};
			}
			return .Budget_Exceeded;
		}
		if no_cut == .Missing
		{
			return .Invalid_Data;
		}
	}
	if shared_spare != max(u64)
	{
		status: scene.Status = session_step_observation_budget(s, shared_spare, native_before,
			session_showcase_storage_bytes(s), denial);
		if status != .Ok
		{
			return status;
		}
	}
	if owner, bridge := s.owner.(^destruction_connectivity.Case); bridge
	{
		// publication may have staged new meshes while the native job still held
		// its scratch. both owners share the allowance captured before this step
		native_bytes: u64 = destruction_connectivity.case_storage_bytes(owner);
		s.observation.budget = s.bridge_publication_budget-min(native_bytes, s.bridge_publication_budget);
	}
	if no_cut == .Present
	{
		return .End;
	}
	return session_showcase_sync(s);
}
