package destruction_tests

import "core:mem"
import destruction "entasis:destruction"
import "core:testing"
import physics "entasis:physics"
import cooking "entasis:cooking"
import memory "entasis:memory"

member_fracture_test_late_working_limit :: proc (
	t: ^testing.T, request: destruction.Session_Member_Fracture, build_floor: u64,
)
{
	policies: [2]destruction.External_Constraint_Policy = {.Reject_Connected, .Detach_And_Report};
	for policy in policies
	{
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator), destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&f.session, f.root);
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		limits.working_bytes = build_floor;
		joint: physics.Constraint_Handle = physics.constraint_handle_invalid();
		physics_status: physics.Status;
		defer if joint != physics.constraint_handle_invalid()
		{
			testing.expect_value(t, physics.constraint_remove(&f.world, joint), physics.Status.Ok);
		}
		if policy == .Detach_And_Report
		{
			joint, physics_status = physics.constraint_add_1(&f.world, body,
				physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
			if !testing.expect_value(t, physics_status, physics.Status.Ok)
			{
				return;
			}
			// admit exactly the detach span on top of the built successor
			limits.working_bytes += destruction.fracture_span_bytes(size_of(physics.Constraint_Info));
		}
		if !testing.expect_value(t, physics.body_set_activity(&f.world, body, physics.body_activity(0.1, 1)), physics.Status.Ok)
		{
			return;
		}
		sleep_step: int = -1;
		for step in 0 ..< 8
		{
			if !testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok)
			{
				return;
			}
			sleeping, sleep_status := physics.body_is_sleeping(&f.world, body);
			if !testing.expect_value(t, sleep_status, physics.Status.Ok)
			{
				return;
			}
			if sleeping
			{
				sleep_step = step;
				break;
			}
		}
		if !testing.expect(t, sleep_step >= 0)
		{
			return;
		}
		before, _ := physics.body_get(&f.world, body);
		joint_before: physics.Constraint_Info;
		if joint != physics.constraint_handle_invalid()
		{
			joint_before, physics_status = physics.constraint_inspect(&f.world, joint);
			testing.expect_value(t, physics_status, physics.Status.Ok);
		}
		_, status := destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		count, commit_status := destruction.session_commit(&f.session, 1, policy);
		changes: []destruction.Session_Change = destruction.session_changes(&f.session);
		if !testing.expect_value(t, commit_status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1) ||
			!testing.expect_value(t, len(changes), 1)
		{
			return;
		}
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Capacity_Missing);
		testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Failed);
		testing.expect(t, changes[0].output == nil);
		object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
		revision: ^destruction.Session_Revision = object.revision.memory;
		testing.expect(t, revision.member.cluster_bytes > 0);
		testing.expect_value(t, revision.revision.asset.state, destruction.Asset_State.Empty);
		testing.expect(t, revision.successor.memory == nil);
		testing.expect(t, object.detached.memory == nil);
		testing.expect_value(t, object.cluster.cache.state, destruction.Shape_Cache_State.Ready);
		testing.expect_value(t, object.cluster.instances[0].bond_health[0], f.asset.bonds[0].strength);
		after, body_status := physics.body_get(&f.world, body);
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect_value(t, after, before);
		source, route_status := destruction.session_body_identity(&f.session, body);
		testing.expect_value(t, route_status, destruction.Session_Status.Ok);
		testing.expect_value(t, source, f.root);
		still_sleeping, sleep_status := physics.body_is_sleeping(&f.world, body);
		testing.expect_value(t, sleep_status, physics.Status.Ok);
		testing.expect(t, still_sleeping);
		if joint != physics.constraint_handle_invalid()
		{
			info, inspect_status := physics.constraint_inspect(&f.world, joint);
			testing.expect_value(t, inspect_status, physics.Status.Ok);
			testing.expect_value(t, info, joint_before);
		}
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		if joint != physics.constraint_handle_invalid()
		{
			testing.expect_value(t, physics.constraint_remove(&f.world, joint), physics.Status.Ok);
			joint = physics.constraint_handle_invalid();
		}
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, member_fracture_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, destruction.session_changes(&f.session)[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
	}
}

member_fracture_test_working_peak :: proc (t: ^testing.T)
{
	planes: [4]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}, offset=10}, {normal={-1, 0, 0}, offset=10},
		{normal={0, 1, 0}, offset=10}, {normal={0, -1, 0}, offset=10},
	};
	request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=41, cohesion_strength_per_area=4};
	working_peak: u64;
	for attempt: int = 0; attempt < 2; attempt += 1
	{
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator), destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&f.session, f.root);
		before, _ := physics.body_get(&f.world, body);
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		following: destruction.Fracture_Token;
		if attempt == 1
		{
			limits.working_bytes = working_peak - 1;
			status: destruction.Session_Status;
			following, status = destruction.session_create_compound(&f.session, {asset=&f.asset, interfaces=f.interfaces[:],
				pose=physics.pose({5, 0, 0}), material=physics.material_default()});
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
		}
		_, status := destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		if attempt == 1
		{
			_, status = destruction.session_submit_member_fracture(&f.session, following, request, member_fracture_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
		}
		if !testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_commit(&f.session, attempt + 1);
		object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
		revision: ^destruction.Session_Revision = object.revision.memory;
		if attempt == 0
		{
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			changes: []destruction.Session_Change = destruction.session_changes(&f.session);
			if !testing.expect_value(t, len(changes), 1) ||
				!testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, len(changes[0].asset_revision.partition.jobs), 0);
			working_peak = revision.revision.admitted_live_bytes + revision.member.cluster_bytes;
			if !testing.expect(t, working_peak > revision.revision.admitted_live_bytes)
			{
				return;
			}
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		}
		else
		{
			changes: []destruction.Session_Change = destruction.session_changes(&f.session);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, len(changes), 2)
			{
				return;
			}
			testing.expect_value(t, changes[0].parent, f.root);
			testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Failed);
			testing.expect_value(t, changes[0].publication.status, destruction.Fracture_Job_Status.Capacity_Missing);
			testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Capacity_Missing);
			testing.expect_value(t, changes[1].parent, following);
			testing.expect_value(t, changes[1].cut_status, destruction.Runtime_Cut_Status.Ok);
			testing.expect_value(t, revision.revision.asset.state, destruction.Asset_State.Empty);
			testing.expect(t, revision.successor.memory == nil);
			testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
			after, after_status := physics.body_get(&f.world, body);
			testing.expect_value(t, after_status, physics.Status.Ok);
			testing.expect_value(t, after, before);
			geometry, geometry_status := destruction.session_geometry(&f.session, f.root);
			testing.expect_value(t, geometry_status, destruction.Session_Status.Ok);
			testing.expect_value(t, geometry.asset, &f.asset);
			testing.expect_value(t, object.cluster.instances[0].bond_health[0], f.asset.bonds[0].strength);
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
			_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, member_fracture_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, destruction.session_changes(&f.session)[0].cut_status, destruction.Runtime_Cut_Status.Ok);
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		}
	}
	member_fracture_test_late_working_limit(t, request, working_peak);
}

member_fracture_test_commit_backing :: proc (t: ^testing.T)
{
	first_growth, second_demand: u64;
	for measured in 0 ..< 2
	{
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, anchor=.World), destruction.Session_Status.Ok)
		{
			return;
		}
		following, status := destruction.session_create_compound(&f.session, {asset=&f.asset, interfaces=f.interfaces[:],
			pose=physics.pose({5, 0, 0}), material=physics.material_default()});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=0.53}, {normal={-1, 0, 0}, offset=0.51},
			{normal={0, 1, 0}, offset=0.49}, {normal={0, -1, 0}, offset=0.47},
		};
		member_fracture_test_planes(&f.session, f.root, planes[:]);
		request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=42, cohesion_strength_per_area=4};
		first_sequence, first_status := destruction.session_submit_member_fracture(&f.session, f.root, request, member_fracture_test_limits());
		second_sequence, second_status := destruction.session_submit_member_fracture(&f.session, following, request, member_fracture_test_limits());
		if !testing.expect_value(t, first_status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, second_status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&f.session, following);
		before, _ := physics.body_get(&f.world, body);
		starting: u64 = memory.buffer_pool_total_allocated_byte_count(&f.session.pool);
		backing: memory.Backing_Budget;
		count: int;
		if measured == 0
		{
			count, status = destruction.session_commit(&f.session, 1);
			if !testing.expect_value(t, status, destruction.Session_Status.Pending) || !testing.expect_value(t, count, 1)
			{
				return;
			}
			first_growth = memory.buffer_pool_total_allocated_byte_count(&f.session.pool) - starting;
			count, status = destruction.session_commit(&f.session, 1, backing=&backing);
			second_demand = backing.required;
			if !testing.expect(t, first_growth > 0 && second_demand > 0) || !testing.expect_value(t, count, 0)
			{
				return;
			}
		}
		else
		{
			backing.available = first_growth + second_demand - 1;
			count, status = destruction.session_commit(&f.session, 2, backing=&backing);
			testing.expect_value(t, count, 1);
			testing.expect_value(t, backing.required, first_growth + second_demand);
		}
		if !testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing)
		{
			return;
		}
		testing.expect_value(t, backing.allocation, memory.Memory_Status.Ok);
		testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&f.session.pool) - starting, first_growth);
		changes: []destruction.Session_Change = destruction.session_changes(&f.session);
		if !testing.expect_value(t, len(changes), 1)
		{
			return;
		}
		testing.expect_value(t, changes[0].sequence, first_sequence);
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		after, body_status := physics.body_get(&f.world, body);
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect_value(t, after, before);
		object: ^destruction.Session_Object = session_test_identity_object(&f.session, following);
		testing.expect_value(t, object.cluster.instances[0].asset, &f.asset);
		testing.expect_value(t, object.cluster.instances[0].bond_health[0], f.asset.bonds[0].strength);
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		backing = {available=max(u64)};
		count, status = destruction.session_commit(&f.session, 1, backing=&backing);
		changes = destruction.session_changes(&f.session);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1) ||
			!testing.expect_value(t, len(changes), 1)
		{
			return;
		}
		testing.expect_value(t, changes[0].sequence, second_sequence);
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
	}
}

member_fracture_test_interface_retry :: proc (t: ^testing.T)
{
	interface_request: int;
	for attempt in 0 ..< 2
	{
		probe: Asset_Allocation_Probe = {backing=context.allocator};
		allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, allocator, anchor=.World), destruction.Session_Status.Ok)
		{
			return;
		}
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=0.53}, {normal={-1, 0, 0}, offset=0.51},
			{normal={0, 1, 0}, offset=0.49}, {normal={0, -1, 0}, offset=0.47},
		};
		member_fracture_test_planes(&f.session, f.root, planes[:]);
		request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=44, cohesion_strength_per_area=4};
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		limits.working_bytes = 1 << 20;
		sequence, status := destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&f.session, f.root);
		before, _ := physics.body_get(&f.world, body);
		probe.requests, probe.fail_at = 0, interface_request;
		backing: memory.Backing_Budget = {available=max(u64)};
		count, commit_status := destruction.session_commit(&f.session, 1, backing=&backing);
		probe.fail_at = 0;
		if attempt == 0
		{
			if !testing.expect_value(t, commit_status, destruction.Session_Status.Ok) || !testing.expect(t, probe.requests > 0)
			{
				return;
			}
			interface_request = probe.requests;
			testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
			continue;
		}
		if !testing.expect_value(t, commit_status, destruction.Session_Status.Capacity_Missing) ||
			!testing.expect_value(t, count, 0) || !testing.expect_value(t, backing.allocation, memory.Memory_Status.Out_Of_Memory)
		{
			return;
		}
		object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
		revision: ^destruction.Session_Revision = object.revision.memory;
		if !testing.expect_value(t, revision.phase, destruction.Session_Revision_Phase.Bonds_Prepared) ||
			!testing.expect_value(t, revision.revision.asset.state, destruction.Asset_State.Ready) ||
			!testing.expect(t, revision.successor.memory != nil)
		{
			return;
		}
		target: ^destruction.Session_Cluster = revision.successor.memory;
		if !testing.expect_value(t, target.revision_owner, revision) || !testing.expect(t, target.interfaces.memory == nil)
		{
			return;
		}
		testing.expect_value(t, len(destruction.session_changes(&f.session)), 0);
		after, body_status := physics.body_get(&f.world, body);
		testing.expect_value(t, body_status, physics.Status.Ok);
		testing.expect_value(t, after, before);
		testing.expect_value(t, object.cluster.instances[0].asset, &f.asset);
		testing.expect_value(t, object.cluster.instances[0].bond_health[0], f.asset.bonds[0].strength);
		used: destruction.Cut_Bonds_Result = revision.member.prepared_bonds;
		if !testing.expect(t, len(used.cohesive_bonds) > 0 && len(used.interfaces) < int(revision.interfaces.length)) ||
			!testing.expect_value(t, len(used.interfaces), len(revision.revision.asset.bonds))
		{
			return;
		}
		vertices: int;
		for interface in used.interfaces
		{
			vertices += len(interface.vertices);
		}
		cap_power, cap_status := memory.buffer_pool_power_for_count(u64, revision.bond_layout.cap_words);
		view_power, view_status := memory.buffer_pool_power_for_count(destruction.Bond_Interface, len(used.interfaces));
		vertex_power, vertex_status := memory.buffer_pool_power_for_count(physics.Vector3, vertices);
		if !testing.expect(t, cap_status == .Ok && view_status == .Ok && vertex_status == .Ok) ||
			!testing.expect(t, cap_power != view_power && cap_power != vertex_power)
		{
			return;
		}
		pool: ^memory.Buffer_Pool = &f.session.pool;
		// admit the missing interface storage while making cap scratch
		// unavailable under the retry's zero backing allowance
		view_count: int = 2 if view_power == vertex_power else 1;
		if !testing.expect_value(t, memory.buffer_pool_ensure_available_slot_count(pool, view_power, view_count), memory.Memory_Status.Ok) ||
			!testing.expect_value(t, memory.buffer_pool_ensure_available_slot_count(pool, vertex_power, 1), memory.Memory_Status.Ok)
		{
			return;
		}
		available, available_status := memory.buffer_pool_available_slot_count(pool, cap_power);
		if !testing.expect_value(t, available_status, memory.Memory_Status.Ok)
		{
			return;
		}
		held: []memory.Buffer(u8) = make([]memory.Buffer(u8), available);
		defer delete(held);
		defer for &buffer in held
		{
			if buffer.memory != nil
			{
				testing.expect_value(t, memory.buffer_pool_return(pool, &buffer), memory.Memory_Status.Ok);
			}
		}
		for &buffer in held
		{
			allocation: memory.Memory_Status;
			buffer, allocation = memory.buffer_pool_take_for_power(pool, cap_power);
			if !testing.expect_value(t, allocation, memory.Memory_Status.Ok)
			{
				return;
			}
		}
		backing = {};
		count, commit_status = destruction.session_commit(&f.session, 1, backing=&backing);
		changes: []destruction.Session_Change = destruction.session_changes(&f.session);
		if !testing.expect_value(t, commit_status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1) ||
			!testing.expect_value(t, len(changes), 1)
		{
			return;
		}
		testing.expect_value(t, backing.required, u64(0));
		testing.expect_value(t, changes[0].sequence, sequence);
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		testing.expect_value(t, len(revision.member.prepared_bonds.interfaces), 0);
	}
}

member_fracture_test_material_limit :: proc (t: ^testing.T)
{
	for diameter in ([2]f32{0.08, 0})
	{
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator), destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&f.session, f.root);
		bodies: [1]physics.Body_Handle = {body};
		if !testing.expect_value(t, physics.bodies_sleep_group(&f.world, bodies[:]), physics.Status.Ok)
		{
			return;
		}
		before, _ := physics.body_get(&f.world, body);
		stats, _ := physics.world_stats(&f.world);
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=0.975}, {normal={-1, 0, 0}, offset=10},
			{normal={0, 1, 0}, offset=10}, {normal={0, -1, 0}, offset=10},
		};
		member_fracture_test_planes(&f.session, f.root, planes[:]);
		request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], cohesion_strength_per_area=4};
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		if diameter > 0
		{
			// refuse an invalid outside sliver, then refuse a zero-job extraction
			for minimum_diameter in ([2]f32{diameter, 2.1})
			{
				_, status := destruction.session_submit_member_fracture(&f.session, f.root, request, limits,
					minimum_fragment_diameter=minimum_diameter);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
					!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
				{
					return;
				}
				change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
				if !testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.No_Cut) ||
					!testing.expect(t, change.material_limited == .Present && change.asset_revision == nil && change.output == nil) ||
					!testing.expect(t, len(change.children) == 0 && len(change.fracture_chips) == 0) ||
					!testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
				{
					return;
				}
				member_fracture_expect_sleeping_source(t, &f, body, before, 0);
				worker: ^destruction.Fracture_Worker = &f.session.workers.memory[0].fracture;
				object: ^destruction.Session_Object = session_test_identity_object(&f.session, f.root);
				actual_stats, _ := physics.world_stats(&f.world);
				testing.expect_value(t, actual_stats, stats);
				testing.expect(t, object.revision.memory == nil && object.child_slots.memory == nil);
				testing.expect(t, worker.job_count == 0 && worker.reserved_bytes == 0 && worker.ctx.live_assets == 0);
				planes[0].offset = 10;
			}
			planes[0].offset = 0;
		}
		_, status := destruction.session_submit_member_fracture(&f.session, f.root, request, limits,
			minimum_fragment_diameter=diameter);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		if !testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.Complete) ||
			!testing.expect(t, change.material_limited == .Missing) || !testing.expect_value(t, len(change.children), 2)
		{
			return;
		}
		minimum: f64 = max(f64);
		for token in change.children
		{
			child, _ := destruction.session_body(&f.session, token);
			state, _ := physics.body_get(&f.world, child);
			if token == change.fracture_chip
			{
				core: f64 = member_fracture_test_registered_box_core(t, &f.world, state.collidable.shape);
				testing.expect(t, core >= 0.04);
				continue;
			}
			compound, borrow_status := physics.shape_borrow_typed(&f.world, state.collidable.shape, physics.Compound);
			if !testing.expect_value(t, borrow_status, physics.Status.Ok)
			{
				return;
			}
			for leaf in compound.children.memory[:compound.children.length]
			{
				minimum = min(minimum, member_fracture_test_registered_box_core(t, &f.world, leaf.shape_index));
			}
		}
		expected: f64 = 0.0125 if diameter == 0 else 0.5;
		testing.expectf(t, abs(minimum - expected) < 1e-5, "diameter=%v registered outside core=%v", diameter, minimum);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
	}
}

@(test)
session_member_fracture_failures_preserve_native_state_and_cleanup :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		member_fracture_test_working_peak(t);
		member_fracture_test_commit_backing(t);
		member_fracture_test_interface_retry(t);
		member_fracture_test_material_limit(t);
		member_fracture_test_sleeping_native_refusals(t);
		member_fracture_test_sleeping_commit(t);
		member_fracture_test_sleeping_fixed_overlap(t, .Body_Dynamics);
		member_fracture_test_sleeping_fixed_overlap(t, .Leaf_Scratch);
		probe: Asset_Allocation_Probe = {backing=context.allocator};
		allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		defer probe.fail_at = 0;
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, allocator, 1, .World), destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&f.session, f.root);
		before, _ := physics.body_get(&f.world, body);
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=0.53}, {normal={-1, 0, 0}, offset=0.51},
			{normal={0, 1, 0}, offset=0.49}, {normal={0, -1, 0}, offset=0.47},
		};
		member_fracture_test_planes(&f.session, f.root, planes[:]);
		request: destruction.Session_Member_Fracture = {chunk=1, planes=planes[:], plane_id=41, cohesion_strength_per_area=4};
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		refusal: memory.Memory_Status;
		probe.requests, probe.fail_at = 0, 1;
		_, status := destruction.session_submit_member_fracture(&f.session, f.root, request, limits, &refusal);
		testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing);
		testing.expect_value(t, refusal, memory.Memory_Status.Out_Of_Memory);
		testing.expect_value(t, f.session.queued, 0);
		probe.fail_at = 0;

		// the first job fits. the dependent job cannot reserve a second slot
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, destruction.session_changes(&f.session)[0].cut_status, destruction.Runtime_Cut_Status.Capacity_Missing);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);
		after, _ := physics.body_get(&f.world, body);
		testing.expect_value(t, after, before);

		f.session.workers.memory[0].fracture.job_limit = 8;
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_cancel(&f.session, f.root), destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, destruction.session_changes(&f.session)[0].cut_status, destruction.Runtime_Cut_Status.Cancelled);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		testing.expect_value(t, f.session.workers.memory[0].fracture.job_count, 0);

		// an allocating worker operation reports its exact refusal through commit
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		probe.requests, probe.fail_at = 0, 1;
		backing: memory.Backing_Budget = {available=max(u64)};
		status = member_fracture_test_execute(&f.session, backing=&backing);
		probe.fail_at = 0;
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, backing.allocation, memory.Memory_Status.Out_Of_Memory);
		testing.expect_value(t, destruction.session_changes(&f.session)[0].cut_status, destruction.Runtime_Cut_Status.Capacity_Missing);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		after, _ = physics.body_get(&f.world, body);
		testing.expect_value(t, after, before);

		// allow cooking, then refuse a revision allocation. a repaired retry
		// consumes the same collected jobs and preserves the original body until commit
		_, status = destruction.session_submit_member_fracture(&f.session, f.root, request, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		probe.requests, probe.fail_at = 0, 1;
		backing.allocation = .Ok;
		_, status = destruction.session_commit(&f.session, 1, backing=&backing);
		probe.fail_at = 0;
		testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing);
		testing.expect_value(t, backing.allocation, memory.Memory_Status.Out_Of_Memory);
		after, _ = physics.body_get(&f.world, body);
		testing.expect_value(t, after, before);

		// force only the postcommit route insertion to fail
		route_probe: Asset_Allocation_Probe = {backing=context.allocator};
		route_allocator: mem.Allocator = {procedure=asset_test_allocator, data=&route_probe};
		testing.expect_value(t, physics.body_property_destroy(&f.session.body_ids), physics.Status.Ok);
		testing.expect_value(t, physics.body_property_init(&f.session.body_ids, 0, route_allocator), physics.Status.Ok);
		route_probe.fail_at = 1;
		_, status = destruction.session_commit(&f.session, 1);
		route_probe.fail_at = 0;
		if !testing.expect_value(t, status, destruction.Session_Status.Cleanup_Blocked)
		{
			return;
		}
		_, status = destruction.session_body(&f.session, f.root);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		testing.expect_value(t, len(destruction.session_changes(&f.session)), 0);
		_, status = destruction.session_commit(&f.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		testing.expect_value(t, change.cut_status, destruction.Runtime_Cut_Status.Ok);
		testing.expect(t, change.fracture_chip.object != 0);
		if !testing.expect_value(t, len(change.children), 2)
		{
			return;
		}
		children: [2]destruction.Fracture_Token = {change.children[0], change.children[1]};
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		for token in children
		{
			testing.expect_value(t, destruction.session_unregister(&f.session, token), destruction.Session_Status.Ok);
		}
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}
