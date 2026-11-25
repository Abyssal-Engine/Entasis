package physics_visuals

import "base:runtime"
import "core:mem"
import "core:fmt"
import "core:testing"
import slice_lab "entasis_examples:showcases/destruction_slice"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Slice_Hull_Backing_Stage :: enum
{
	Admission, Faces,
}

Slice_Hull_Worker_Stage :: enum
{
	Prepare, Cooking,
}

Slice_Hull_Backing_Boundary :: struct
{
	cut: int,
	record_bytes, session_admission_bytes, face_bytes: u64,
}

@(test)
visual_slice_growing_storage_preserves_pieces_and_stable_owners :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		session: scenarios.Session;
		defer scenarios.session_destroy(&session);
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(.Destruction_Slice, nil, input=.Live);
		if !testing.expect_value(t, status, scene.Status.Ok) ||
			!testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
		{
			return;
		}
		owner: ^slice_lab.Case;
		#partial switch value in session.owner
		{
		case ^slice_lab.Case: owner = value;
		}
		if !testing.expect(t, owner != nil)
		{
			return;
		}
		first_record: ^slice_lab.Cut_Record;
		first_node: ^slice_lab.Fracture_Node;
		first_source: rawptr;
		first_index: int;
		first_entries: ^destruction.Component_Body;
		boundaries: [Slice_Hull_Backing_Stage]Slice_Hull_Backing_Boundary = {
			.Admission = {cut=-1}, .Faces = {cut=-1},
		};
		following: int;
		for cut: int = 0; cut < 128; cut += 1
		{
			target: int;
			native_status: physics.Status;
			target, native_status = visual_slice_request_station_cut(owner, cut, following);
			if !testing.expect_value(t, native_status, physics.Status.Ok) ||
				!testing.expect_value(t, owner.pending_count-owner.pending_head, 1)
			{
				return;
			}
			pool: ^memory.Buffer_Pool = &owner.session.pool;
			case_before: u64 = memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool);
			session_before: u64 = memory.buffer_pool_total_allocated_byte_count(pool);
			parent: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, target);
			_, prepared := slice_lab.case_cut_capacity(owner, parent, slice_lab.UNBOUNDED_CASE_BUDGET);
			if !testing.expect_value(t, prepared, physics.Status.Ok)
			{
				return;
			}
			session_prepared: u64 = memory.buffer_pool_total_allocated_byte_count(pool);
			if !testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
			// isolate storage admission for the identity map and private slots from physical child-face growth
			growth: Slice_Hull_Backing_Boundary = {cut=cut, session_admission_bytes=session_prepared-session_before,
				record_bytes=memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)-case_before,
				face_bytes=memory.buffer_pool_total_allocated_byte_count(pool)-session_prepared};
			if boundaries[.Admission].cut < 0 && growth.session_admission_bytes != 0
			{
				boundaries[.Admission] = growth;
			}
			if boundaries[.Faces].cut < 0 && growth.face_bytes != 0
			{
				boundaries[.Faces] = growth;
			}
			testing.expect_value(t, owner.cut_count, cut+1);
			testing.expect_value(t, owner.latest_cut_parent, target);
			testing.expect_value(t, owner.body_count, slice_lab.ROOT_COUNT+cut+2);
			testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
			visual_slice_surfaces(t, owner, &session.observation.packet);
			following = visual_slice_heavier_child(owner);
			if cut == 0
			{
				first_record = slice_lab.case_cut_record(owner, 0);
				first_index = owner.latest_cut_children[1] if owner.latest_cut_children[0] == following else owner.latest_cut_children[0];
				first_node = slice_lab.case_node(owner, first_index);
				first_source = first_node.source;
				slot: int = destruction.session_identity_slot(&owner.session, first_node.token);
				if !testing.expect(t, slot >= 0)
				{
					return;
				}
				first_entries = &destruction.session_object_at(&owner.session, slot).entries[0];
			}
			else
			{
				testing.expect_value(t, slice_lab.case_cut_record(owner, 0), first_record);
				testing.expect_value(t, slice_lab.case_node(owner, first_index), first_node);
				if first_node.state == .Live
				{
					testing.expect_value(t, rawptr(first_node.source), first_source);
					slot: int = destruction.session_identity_slot(&owner.session, first_node.token);
					if !testing.expect(t, slot >= 0)
					{
						return;
					}
					testing.expect_value(t, &destruction.session_object_at(&owner.session, slot).entries[0], first_entries);
				}
			}
			if cut == 11
			{
				testing.expect_value(t, slice_lab.case_node(owner, following).depth, u32(12));
			}
		}
		testing.expect_value(t, owner.cut_count, 128);
		testing.expect_value(t, owner.body_count, 138);
		testing.expect_value(t, owner.node_count, 265);
		testing.expect(t, owner.session.workers.memory[0].fracture.job_count < 128);
		testing.expect(t, owner.block_count > 1);
		testing.expect(t, slice_lab.case_storage_bytes(owner) > 0);
		testing.expect_value(t, len(session.observation.packet.frame.ids), owner.body_count);
		fmt.printf("SLICE_GROWTH cuts=%d pieces=%d blocks=%d depth=12\n", owner.cut_count, owner.body_count-1, owner.block_count);
		for boundary, stage in boundaries
		{
			if testing.expect(t, boundary.cut >= 0)
			{
				visual_slice_hull_backing_limits(t, stage, boundary);
			}
		}
		for stage in Slice_Hull_Worker_Stage
		{
			visual_slice_hull_worker_refusal(t, stage);
		}
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

visual_slice_request_station_cut :: proc (owner: ^slice_lab.Case, cut, following: int) -> (int, physics.Status)
{
	target: int = following;
	if cut >= 12
	{
		target = -1;
		for index: int = 0; index < owner.node_count; index += 1
		{
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, index);
			if node.state == .Live && (target < 0 || node.depth < slice_lab.case_node(owner, target).depth)
			{
				target = index;
			}
		}
	}
	if target < 0
	{
		return target, .Not_Found;
	}
	// parked siblings retain their native geometry and mass
	for index: int = 0; index < owner.node_count; index += 1
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, index);
		if node.state != .Live
		{
			continue;
		}
		position: physics.Vector3 = {80+f32(index)*4, 80+f32(index)*4, 80+f32(index)*4};
		if index == target
		{
			position = {0, 20, 0};
		}
		status: physics.Status = physics.body_set_pose(&owner.world, node.body, physics.pose(position));
		if status != .Ok
		{
			return target, status;
		}
		status = physics.body_set_velocity(&owner.world, node.body, {});
		if status != .Ok
		{
			return target, status;
		}
	}
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, target);
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&owner.world, node.body);
	if status != .Ok
	{
		return target, status;
	}
	request: slice_lab.Slice_Request = visual_slice_center_request(node, body);
	return target, slice_lab.case_request_slice(owner, &request);
}

visual_slice_heavier_child :: proc (owner: ^slice_lab.Case) -> int
{
	children: [2]int = owner.latest_cut_children;
	return children[0] if slice_lab.case_node(owner, children[0]).mass >= slice_lab.case_node(owner, children[1]).mass else children[1];
}

visual_slice_hull_backing_limits :: proc (t: ^testing.T, stage: Slice_Hull_Backing_Stage, boundary: Slice_Hull_Backing_Boundary)
{
	for phase in 0 ..< 5
	{
		owner: slice_lab.Case;
		defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
		{
			return;
		}
		target, following: int;
		for cut: int = 0; cut <= boundary.cut; cut += 1
		{
			status: physics.Status;
			target, status = visual_slice_request_station_cut(&owner, cut, following);
			if !testing.expect_value(t, status, physics.Status.Ok) ||
				!testing.expect_value(t, owner.pending_count-owner.pending_head, 1)
			{
				return;
			}
			if cut < boundary.cut
			{
				if !testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok) ||
					!testing.expect_value(t, owner.cut_count, cut+1)
				{
					return;
				}
				following = visual_slice_heavier_child(&owner);
			}
		}
		parent: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
		body: physics.Body_Handle = parent.body;
		objects_before: int = owner.session.object_capacity;
		identities_before: i32 = owner.session.object_ids.keys.length;
		bytes_before: u64 = slice_lab.case_path_admitted_bytes(&owner);
		earlier_bytes: u64 = boundary.record_bytes;
		stage_bytes: u64 = boundary.session_admission_bytes;
		operation: string = "cut capacity preflight";
		if stage == .Faces
		{
			earlier_bytes += boundary.session_admission_bytes;
			stage_bytes = boundary.face_bytes;
			operation = "physical cut commit";
		}
		admission: slice_lab.Case_Admission;
		allowance: u64 = earlier_bytes+stage_bytes-1 if phase == 1 else earlier_bytes+stage_bytes;
		if phase >= 2 && stage == .Faces && boundary.session_admission_bytes != 0
		{
			// admit the earlier Session admission so the allocator refusal reaches the child faces
			if !testing.expect_value(t, slice_lab.case_step(&owner, earlier_bytes, &admission), physics.Status.Capacity_Missing) ||
				!testing.expect_value(t, owner.operation, operation) ||
				!testing.expect_value(t, admission, slice_lab.Case_Admission{outcome=.Budget_Exceeded, required=stage_bytes})
			{
				return;
			}
			allowance = stage_bytes;
		}
		if phase >= 3
		{
			allowance = max(u64);
		}
		admission = {};
		pool: ^memory.Buffer_Pool = &owner.session.pool;
		probe: Slice_Allocation_Probe = {backing=pool.allocator, fail_at=1};
		if phase >= 2
		{
			pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
		}
		status: physics.Status = slice_lab.case_step(&owner, allowance, &admission if phase != 4 else nil);
		pool.allocator = probe.backing;
		if phase != 0
		{
			testing.expect_value(t, status, physics.Status.Capacity_Missing);
			if phase == 1
			{
				testing.expect_value(t, admission, slice_lab.Case_Admission{outcome=.Budget_Exceeded,
					required=stage_bytes, available=stage_bytes-1});
			}
			else
			{
				testing.expect(t, probe.requests > 0);
				testing.expect_value(t, admission, slice_lab.Case_Admission{outcome=.Out_Of_Memory} if phase != 4 else slice_lab.Case_Admission{});
			}
			testing.expect_value(t, owner.operation, operation);
			testing.expect_value(t, owner.cut_count, boundary.cut);
			testing.expect_value(t, owner.pending_node, target);
			testing.expect_value(t, owner.pending_count-owner.pending_head, 1);
			testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
			testing.expect_value(t, parent.body, body);
			_, body_status := physics.body_get(&owner.world, body);
			testing.expect_value(t, body_status, physics.Status.Ok);
			testing.expect_value(t, len(destruction.session_changes(&owner.session)), 0);
			testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner), bytes_before+earlier_bytes);
			if stage == .Admission
			{
				testing.expect_value(t, owner.session.object_capacity, objects_before);
			}
			if !testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, owner.cut_count, boundary.cut+1);
			testing.expect_value(t, owner.latest_cut_parent, target);
			testing.expect_value(t, parent.state, slice_lab.Node_State.Retired);
			continue;
		}
		if stage == .Admission
		{
			testing.expect(t, owner.session.object_capacity > objects_before || owner.session.object_ids.keys.length > identities_before);
			if boundary.face_bytes != 0
			{
				testing.expect_value(t, status, physics.Status.Capacity_Missing);
				testing.expect_value(t, admission, slice_lab.Case_Admission{outcome=.Budget_Exceeded,
					required=boundary.face_bytes, available=0});
				testing.expect_value(t, owner.operation, "physical cut commit");
				status = slice_lab.case_step(&owner, boundary.face_bytes, &admission);
			}
		}
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.None);
		testing.expect_value(t, owner.cut_count, boundary.cut+1);
		testing.expect_value(t, owner.latest_cut_parent, target);
		testing.expect_value(t, parent.state, slice_lab.Node_State.Retired);
		testing.expect_value(t, owner.pending_count, owner.pending_head);
		testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner),
			bytes_before+boundary.record_bytes+boundary.session_admission_bytes+boundary.face_bytes);
	}
}

visual_slice_hull_worker_refusal :: proc (t: ^testing.T, stage: Slice_Hull_Worker_Stage)
{
	for mode in 0 ..< 3
	{
		owner: slice_lab.Case;
		defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
		{
			return;
		}
		target: int;
		status: physics.Status;
		target, status = visual_slice_request_station_cut(&owner, 0, 0);
		if !testing.expect_value(t, status, physics.Status.Ok) ||
			!testing.expect_value(t, owner.pending_count-owner.pending_head, 1)
		{
			return;
		}
		parent: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
		body: physics.Body_Handle = parent.body;
		if stage == .Cooking
		{
			limits: destruction.Fracture_Limits;
			limits, status = slice_lab.case_cut_capacity(&owner, parent, slice_lab.UNBOUNDED_CASE_BUDGET);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			state: physics.Body_State;
			state, status = physics.body_get(&owner.world, body);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			normal: physics.Vector3 = math.quaternion_transform(owner.request.normal, math.quaternion_conjugate(state.pose.orientation));
			offset: f64 = owner.request.offset-(f64(owner.request.normal.x)*f64(state.pose.position.x)+
				f64(owner.request.normal.y)*f64(state.pose.position.y)+f64(owner.request.normal.z)*f64(state.pose.position.z));
			submit_status: destruction.Session_Status;
			_, submit_status = destruction.session_submit_cut(&owner.session, parent.token, {normal=normal, offset=offset}, 1, limits);
			if !testing.expect_value(t, submit_status, destruction.Session_Status.Ok)
			{
				return;
			}
		}
		pool: ^memory.Buffer_Pool = &owner.session.workers.memory[0].fracture.ctx.pool;
		probe: Slice_Allocation_Probe = {backing=pool.allocator, fail_at=1};
		pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
		admission: slice_lab.Case_Admission;
		allowance: u64 = 1<<26 if mode == 0 else max(u64);
		status = slice_lab.case_step(&owner, allowance, &admission if mode != 2 else nil);
		pool.allocator = probe.backing;
		testing.expect(t, probe.requests > 0);
		testing.expect_value(t, owner.cut_count, 0);
		testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
		testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
		testing.expect_value(t, parent.body, body);
		body_status: physics.Status;
		_, body_status = physics.body_get(&owner.world, body);
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect_value(t, len(destruction.session_changes(&owner.session)), 0);
		testing.expect(t, !destruction.session_has_outstanding_requests(&owner.session));
		testing.expect_value(t, owner.session.workers.memory[0].fracture.job_count, 0);
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, admission, slice_lab.Case_Admission{outcome=.Out_Of_Memory} if mode != 2 else slice_lab.Case_Admission{});
		testing.expect_value(t, owner.operation, "cut admission" if stage == .Prepare else "physical cut commit");
		testing.expect_value(t, owner.pending_node, target);
		testing.expect_value(t, owner.pending_count-owner.pending_head, 1);
		if !testing.expect_value(t, slice_lab.case_step(&owner, admission=&admission), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, admission, slice_lab.Case_Admission{});
		testing.expect_value(t, owner.cut_count, 1);
		testing.expect_value(t, parent.state, slice_lab.Node_State.Retired);
		testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	}
}

Slice_Allocation_Probe :: struct
{
	backing: mem.Allocator,
	requests, fail_at: int,
}

visual_slice_fail_allocator :: proc (
	data: rawptr, mode: mem.Allocator_Mode, size, alignment: int,
	old_memory: rawptr, old_size: int,
	location: runtime.Source_Code_Location = #caller_location,
) -> ([]byte, mem.Allocator_Error)
{
	probe: ^Slice_Allocation_Probe = (^Slice_Allocation_Probe)(data);
	if mode == .Alloc || mode == .Alloc_Non_Zeroed || mode == .Resize || mode == .Resize_Non_Zeroed
	{
		probe.requests += 1;
		if probe.fail_at > 0 && probe.requests >= probe.fail_at
		{
			return nil, .Out_Of_Memory;
		}
	}
	return probe.backing.procedure(probe.backing.data, mode, size, alignment, old_memory, old_size, location);
}

@(test)
visual_slice_allocation_failures_preserve_activation_owners_and_retry :: proc (t: ^testing.T)
{
	prepare_failures, commit_failures, prefix_failures, storage_failures: int;
	for phase: int = 0; phase < 3; phase += 1
	{
		for recover: int = 0; recover < 2; recover += 1
		{
			request_limit: int;
			for failure: int = 0; failure <= request_limit; failure += 1
			{
				tracker: mem.Tracking_Allocator;
				mem.tracking_allocator_init(&tracker, context.allocator);
				defer mem.tracking_allocator_destroy(&tracker);
				{
					context.allocator = mem.tracking_allocator(&tracker);
					owner: ^slice_lab.Case = new(slice_lab.Case);
					if !testing.expect(t, owner != nil)
					{
						return;
					}
					defer
					{
						if owner.state != .Empty
						{
							testing.expect_value(t, slice_lab.case_destroy(owner), physics.Status.Ok);
						}
						free(owner);
					}
					if !testing.expect_value(t, slice_lab.case_create(owner), physics.Status.Ok)
					{
						return;
					}
					parent: physics.Body_Handle = slice_lab.case_node(owner, 0).body;
					if !testing.expect_value(t, physics.body_set_pose(&owner.world, parent, physics.pose({1000, 1000, 1000})), physics.Status.Ok) ||
						!testing.expect_value(t, slice_lab.case_step(owner), physics.Status.Ok)
					{
						return;
					}
					body: physics.Body_State;
					native_status: physics.Status;
					body, native_status = physics.body_get(&owner.world, parent);
					if !testing.expect_value(t, native_status, physics.Status.Ok)
					{
						return;
					}
					probe: Slice_Allocation_Probe;
					if phase == 0
					{
						probe.backing = owner.session.metadata.pool.allocator;
						owner.session.metadata.pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
					}
					else if phase == 1
					{
						// the existing native fault fixture forces genuine per-body list
						// allocations, including failure after an added-body prefix
						simulation: ^physics.Simulation;
						simulation, native_status = physics.world_borrow_simulation(&owner.world);
						if !testing.expect_value(t, native_status, physics.Status.Ok)
						{
							return;
						}
						simulation.bodies.minimum_constraint_capacity_per_body = 4097;
						probe.backing = owner.pool.allocator;
						owner.pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
					}
					else
					{
						probe.backing = owner.storage_pool.allocator;
						owner.storage_pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
					}

					request: slice_lab.Slice_Request = visual_slice_center_request(slice_lab.case_node(owner, 0), body);
					if !testing.expect_value(t, slice_lab.case_request_slice(owner, &request), physics.Status.Ok) ||
						!testing.expect_value(t, owner.pending_count-owner.pending_head, 1)
					{
						return;
					}
					probe.requests, probe.fail_at = 0, failure;
					result: physics.Status = slice_lab.case_step(owner);
					if failure == 0
					{
						request_limit = probe.requests;
						testing.expect(t, request_limit > 0);
						testing.expect_value(t, result, physics.Status.Ok);
						testing.expect_value(t, owner.cut_count, 1);
					}
					else
					{
						testing.expect(t, probe.requests >= failure);
						testing.expect_value(t, owner.cut_count, 0);
						testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
						testing.expect_value(t, owner.topology_revision, u32(0));
						testing.expect_value(t, slice_lab.case_node(owner, 0).state, slice_lab.Node_State.Live);
						testing.expect_value(t, len(destruction.session_changes(&owner.session)), 0);
						current: physics.Body_State;
						current, native_status = physics.body_get(&owner.world, parent);
						testing.expect_value(t, native_status, physics.Status.Ok);
						testing.expect_value(t, current, body);
						testing.expect(t, result == .Capacity_Missing || result == .Invalid_Description);
						if phase == 0
						{
							prepare_failures += 1;
						}
						else if phase == 2
						{
							storage_failures += 1;
						}
						else
						{
							commit_failures += 1;
							if owner.session.last_commit_result.added > 0
							{
								prefix_failures += 1;
							}

						}
						if recover == 1
						{
							// the session retains the joined publication and rebuilds any
							// rolled-back native stage when allocation becomes available
							probe.fail_at = 0;
							if owner.pending_head == owner.pending_count && !testing.expect_value(t,
								slice_lab.case_request_slice(owner, &request), physics.Status.Ok)
							{
								return;
							}
							if !testing.expect_value(t, slice_lab.case_step(owner), physics.Status.Ok)
							{
								return;
							}
							testing.expect_value(t, owner.cut_count, 1);
							testing.expect_value(t, owner.topology_revision, u32(1));
							testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
						}
					}
					if !testing.expect_value(t, slice_lab.case_destroy(owner), physics.Status.Ok)
					{
						return;
					}
				}
				testing.expect_value(t, tracker.current_memory_allocated, i64(0));
				testing.expect_value(t, len(tracker.allocation_map), 0);
				testing.expect_value(t, len(tracker.bad_free_array), 0);
			}
			fmt.printf("SLICE_FAILURE phase=%d recovery=%d allocation_sites=%d\n", phase, recover, request_limit);
		}
	}
	testing.expect(t, prepare_failures > 0);
	testing.expect(t, commit_failures > 0);
	testing.expect(t, prefix_failures > 0);
	testing.expect(t, storage_failures > 0);
	fmt.printf("SLICE_FAILURE prepare=%d commit=%d added_prefix=%d storage=%d\n", prepare_failures, commit_failures, prefix_failures, storage_failures);
}
