#+test
package physics_viewer

import "core:fmt"
import "core:mem"
import "core:testing"
import destruction "entasis:destruction"
import vectors "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import observation "entasis_tools:physics/observation"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"
import rendering "entasis_tools:physics/viewer/rendering"
import "core:math"
import bridge_art "entasis_examples:showcases/destruction_connectivity/presentation"

Bridge_Budget_Publications :: struct
{
	session: ^scenarios.Session,
	publish: type_of(connectivity.Case{}.publication_consumer),
	count, tick: int,
	native, observed, checkpoint: [2]u64,
	first_change: destruction.Session_Shape_Identity,
	scratch_size: int,
	scratch: []u8,
}

connectivity_test_observe_publication :: proc(user: rawptr, owner: ^connectivity.Case, change: destruction.Session_Change,
	predecessor: destruction.Session_Shape_Identity) -> physics.Status
{
	record: ^Bridge_Budget_Publications = (^Bridge_Budget_Publications)(user);
	status := record.publish(record.session, owner, change, predecessor);
	if status == .Ok && change.operation == .Member_Fracture && record.count < len(record.native)
	{
		index: int = record.count;
		record.tick = int(owner.tick);
		record.native[index] = owner.allocator.retained;
		record.observed[index] = observation.observation_bytes(&record.session.observation);
		record.checkpoint[index] = owner.backing_checkpoint^;
		if index == 0
		{
			record.first_change = predecessor;
		}
		record.count += 1;
		if index == 1 && record.scratch_size > 0
		{
			scratch, allocation := make([]u8, record.scratch_size, owner.contact_allocator);
			if allocation != nil
			{
				return .Capacity_Missing;
			}
			record.scratch = scratch;
		}
	}
	return status;
}

connectivity_test_publication_budget :: proc(t: ^testing.T)
{
	recipe, admitted := scenarios.recipe_admit(.Destruction_Connectivity, nil, workers=1, input=.Live);
	if !testing.expect_value(t, admitted, scene.Status.Ok)
	{
		return;
	}
	control: Bridge_Budget_Publications;
	for arm in 0 ..< 2
	{
		s: scenarios.Session;
		if !testing.expect_value(t, scenarios.session_create(&s, recipe, scene.DEFAULT_BUDGET, .Current), scene.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
		c: ^connectivity.Case = s.owner.(^connectivity.Case);
		targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
		members: [2]destruction.Chunk_ID = {targets[0], targets[len(targets)/2]};
		for member in members
		{
			ray: physics.Ray = connectivity.case_target_ray(member);
			focus: f32 = vectors.vector3_length(vectors.vector3_subtract(connectivity.case_aim_point(member), ray.origin));
			if !testing.expect_value(t, scenarios.session_connectivity_launch(&s, ray, focus), scene.Status.Ok)
			{
				return;
			}
		}
		record: Bridge_Budget_Publications = {session=&s, publish=c.publication_consumer};
		defer if record.scratch != nil
		{
			delete(record.scratch, c.contact_allocator);
		}
		c.publication_context, c.publication_consumer = &record, connectivity_test_observe_publication;
		if arm == 0
		{
			record.scratch_size = 4<<20;
			for c.shot_impact_count == 0 && s.tick < connectivity.PROJECTILE_LIFETIME
			{
				if !testing.expect_value(t, scenarios.session_step(&s, {mode=.Live}), scene.Status.Ok)
				{
					return;
				}
			}
			if !testing.expect_value(t, c.shot_impact_count, 2) || !testing.expect_value(t, c.runtime_cut_count, 2) ||
				!testing.expect_value(t, record.count, 2) || !testing.expect_value(t, record.tick, s.tick)
			{
				return;
			}
			fmt.printfln("BRIDGE_BUDGET_AMPLE tick=%d native=%v observed=%v checkpoint=%v after_ack=%d",
				record.tick, record.native, record.observed, record.checkpoint, c.allocator.retained);
			connectivity_test_post_ack_reserve(t, &record, c);
			control.tick, control.first_change = record.tick, record.first_change;
			control.native, control.observed = record.native, record.observed;
			continue;
		}
		for s.tick+1 < control.tick
		{
			if !testing.expect_value(t, scenarios.session_step(&s, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
		}
		v: Viewer = {budget=scene.DEFAULT_BUDGET};
		showcase_test_headless_pane(t, &v, &s, .Connectivity);
		defer scene.packet_destroy(&v.panes[0].live_display);
		display: scene.Frame = v.panes[0].live_display.frame;
		pane: Pane = v.panes[0];
		before: u64 = observation.observation_bytes(&s.observation);
		native: u64 = c.allocator.retained;
		combined: u64 = control.native[1]+control.observed[0]-1;
		if !testing.expect(t, combined > before+native)
		{
			return;
		}
		v.budget = viewer_content_bytes(&v)+(combined-before-native);
		spare: u64;
		if !testing.expect_value(t, viewer_live_observation_budget(&v, &spare), scene.Status.Ok)
		{
			return;
		}
		denial: scenarios.Step_Budget_Denial;
		status := scenarios.session_step(&s, {mode=.Live}, spare, &denial);
		fmt.printfln("BRIDGE_BUDGET_VOLLEY tick=%d proposals=%d cuts=%d shared=%d observation_before=%d observation_after=%d native=%d required=%d available=%d scope=%v",
			c.tick, c.proposal_count, c.runtime_cut_count, combined, before, record.observed[0], c.allocator.retained,
			denial.required, denial.available, denial.scope);
		if !testing.expect_value(t, status, scene.Status.Budget_Exceeded) ||
			!testing.expect_value(t, denial.scope, scenarios.Step_Budget_Scope.Shared) ||
			!testing.expect_value(t, c.shot_impact_count, 2) || !testing.expect_value(t, c.proposal_count, 2) ||
			!testing.expect_value(t, c.runtime_cut_count, 1) || !testing.expect_value(t, record.count, 1)
		{
			return;
		}
		testing.expect_value(t, record.first_change, control.first_change);
		testing.expect_value(t, record.native[0], control.native[0]);
		testing.expect_value(t, record.observed[0], control.observed[0]);
		testing.expect(t, record.observed[0] > before);
		testing.expect_value(t, denial.available, combined-record.observed[0]);
		testing.expect(t, denial.required > denial.available && denial.required <= combined-before);
		testing.expect(t, c.allocator.retained+observation.observation_bytes(&s.observation) <= combined);
		testing.expect_value(t, s.tick, control.tick-1);
		testing.expect_value(t, s.state, scenarios.Session_State.Failed);
		testing.expect_value(t, viewer_live_publish(&v, status, denial), scene.Status.Budget_Exceeded);
		testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &pane, size_of(Pane)), 0);
		testing.expect_value(t, mem.compare_ptrs(&v.panes[0].live_display.frame, &display, size_of(scene.Frame)), 0);
		testing.expect_value(t, destruction_showcase_clear(&v), scene.Status.Invalid_Data);
		view, route := destruction.session_geometry(&c.session, c.root);
		if !testing.expect_value(t, route, destruction.Session_Status.Ok)
		{
			return;
		}
		survivors: [2]int;
		for origin in view.authored_chunk_ids
		{
			for member, side in members
			{
				if origin == member
				{
					survivors[side] += 1;
				}
			}
		}
		testing.expect(t, survivors[0] > 1);
		testing.expect_value(t, survivors[1], 1);
	}
}

connectivity_test_post_ack_reserve :: proc(t: ^testing.T, record: ^Bridge_Budget_Publications, c: ^connectivity.Case)
{
	if !testing.expect(t, !destruction.session_has_outstanding_requests(&c.session)) ||
		!testing.expect_value(t, len(record.scratch), record.scratch_size)
	{
		return;
	}
	// the consumer still owns real native scratch from the publication. its
	// return after acknowledgement must restore only the caller's own allowance
	held, limit: u64 = c.allocator.retained, c.allocator.limit;
	c.allocator.limit = held;
	defer c.allocator.limit = limit;
	caller: memory.Backing_Budget = {available=2<<20};
	checkpoint: u64;
	c.backing, c.backing_checkpoint = &caller, &checkpoint;
	defer c.backing, c.backing_checkpoint = nil, nil;
	operation := connectivity.case_operation_backing(c);
	status := destruction.session_reserve(&c.session, 0, 1, 0, &operation);
	if !testing.expect_value(t, connectivity.case_operation_result(c, operation, status), physics.Status.Ok) ||
		!testing.expect_value(t, operation.available, u64(0)) || !testing.expect_value(t, caller.available, u64(2<<20))
	{
		return;
	}

	requests :: 2048;
	limited: memory.Backing_Budget = caller;
	c.backing = &limited;
	operation = connectivity.case_operation_backing(c);
	status = destruction.session_reserve(&c.session, 0, requests, 0, &operation);
	refused := connectivity.case_operation_result(c, operation, status);
	denial: scenarios.Step_Budget_Denial;
	if !testing.expect_value(t, refused, physics.Status.Capacity_Missing) ||
		!testing.expect(t, limited.required > limited.available && c.allocator.required == 0) ||
		!testing.expect_value(t, scenarios.session_showcase_native_result(record.session, refused, limited, 0, record.native[0],
			&denial, operation_retained=&checkpoint), scene.Status.Budget_Exceeded)
	{
		return;
	}
	testing.expect_value(t, checkpoint, held);
	testing.expect_value(t, denial, scenarios.Step_Budget_Denial{.Shared, held+limited.required, held});

	delete(record.scratch, c.contact_allocator);
	record.scratch = nil;
	c.backing = &caller;
	operation = connectivity.case_operation_backing(c);
	if !testing.expect(t, held-checkpoint > caller.available) ||
		!testing.expect_value(t, operation.available, caller.available)
	{
		return;
	}
	status = destruction.session_reserve(&c.session, 0, requests, 0, &operation);
	testing.expect_value(t, connectivity.case_operation_result(c, operation, status), physics.Status.Ok);
	testing.expect(t, c.allocator.retained > checkpoint && c.allocator.retained <= held);
	fmt.printfln("BRIDGE_POST_ACK_RESERVE released=%d caller_allowance=%d native_growth=%d held_required=%d held_available=%d",
		held-checkpoint, caller.available, c.allocator.retained-checkpoint, denial.required, denial.available);
}

@(test)
connectivity_test_runtime_children_budget :: proc(t: ^testing.T)
{
	first_cut_tick, growth := connectivity_test_runtime_children_control(t);
	if testing.expect(t, first_cut_tick > 1 && growth > 0)
	{
		connectivity_test_runtime_children_capped(t, first_cut_tick, growth);
		connectivity_test_publication_budget(t);
	}
}

connectivity_test_runtime_children_control :: proc(t: ^testing.T) -> (first_cut_tick: int, growth: u64)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Connectivity, nil, input=.Live);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	s: scenarios.Session;
	budget: u64 = 512<<20;
	if !testing.expect_value(t, scenarios.session_create(&s, recipe, budget, .Current), scene.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	owner: ^connectivity.Case = s.owner.(^connectivity.Case);
	packet: ^scene.Scene_Packet = &s.observation.packet;
	connectivity_test_frame_stats(t, &packet.frame, 0, 0, 0, 0);
	old_entity_count: int = len(packet.entities);
	probe: rendering.Renderer = {presentation=.Connectivity, bridge_style=bridge_art.packet_style(packet), bytes=rendering.IMPACT_SPRITE_BYTES};
	baseline: rendering.Renderer_Resource_Plan;
	status = rendering.renderer_resources_plan(&baseline, &probe, packet, budget, 0);
	old_peak: u64 = baseline.peak_bytes;
	rendering.renderer_resources_discard(&baseline, &probe);
	if !testing.expectf(t, status == .Ok, "initial Bridge renderer plan returned %v", status)
	{
		return;
	}
	target: destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS[0];
	ray: physics.Ray = connectivity.case_target_ray(target);
	focus: f32 = vectors.vector3_length(vectors.vector3_subtract(connectivity.case_aim_point(target), ray.origin));
	if !testing.expect_value(t, scenarios.session_connectivity_launch(&s, ray, focus), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.runtime_cut_count, 0);
	connectivity_test_frame_stats(t, &packet.frame, 1, 0, 1, 0);
	p: Performance;
	performance_reset_values(&p, s.step_timing);
	for _ in 0 ..< connectivity.PROJECTILE_LIFETIME
	{
		sequence: u64 = owner.session.sequence;
		before: u64 = connectivity.case_storage_bytes(owner);
		step: scene.Status = scenarios.session_step(&s, {mode=.Live});
		if !testing.expectf(t, step == .Ok, "ample Bridge step returned %v at native tick %d in %q", step, owner.tick, owner.operation)
		{
			return;
		}
		testing.expect_value(t, s.step_timing.tick, s.tick);
		testing.expect(t, s.step_timing.physics_ns > 0);
		available: scene.Availability = .Available if owner.session.sequence != sequence else .Unavailable;
		testing.expect_value(t, s.step_timing.destruction_sample, available);
		performance_record_step(&p, s.step_timing, u64(s.tick), 0);
		if owner.runtime_cut_count > 0
		{
			first_cut_tick = s.tick;
			growth = connectivity.case_storage_bytes(owner)-before;
			break;
		}
	}
	if !testing.expect_value(t, owner.runtime_cut_count, 1)
	{
		return;
	}
	testing.expect_value(t, s.step_timing.destruction_sample, scene.Availability.Available);
	testing.expect(t, s.step_timing.destruction_ns > 0);
	testing.expect(t, p.destruction.calls > 0 && p.destruction.calls < p.physics.calls);
	testing.expect_value(t, i64(p.destruction.last), s.step_timing.destruction_ns);
	testing.expect_value(t, owner.shot_impact_count, 1);
	testing.expect_value(t, owner.released, connectivity.Release_State.Attached);
	connectivity_test_frame_stats(t, &packet.frame, 1, 1, 0, 1);
	new_materials, new_caps: int;
	for material in s.observation.fracture_materials
	{
		if material.key.sequence == 0
		{
			continue;
		}
		new_materials += 1;
		if !testing.expect(t, int(material.geometry) < len(packet.geometries))
		{
			return;
		}
		for child in packet.geometries[material.geometry].children
		{
			leaf: ^scene.Geometry = &packet.geometries[child.geometry];
			if leaf.kind == .Triangles && child.part == u32(bridge_art.Bridge_Art_Part.Core) && len(leaf.indices) >= 3
			{
				new_caps += 1;
			}
		}
	}
	testing.expect(t, new_materials >= 3 && new_caps == new_materials);
	testing.expect(t, len(packet.entities) > old_entity_count);
	testing.expect(t, packet.definition_epoch != 0);
	cut: rendering.Renderer_Resource_Plan;
	defer rendering.renderer_resources_discard(&cut, &probe);
	testing.expect_value(t, rendering.renderer_resources_plan(&cut, &probe, packet, budget, 0), scene.Status.Ok);
	testing.expect(t, cut.peak_bytes > old_peak);
	rejected: rendering.Renderer_Resource_Plan;
	defer rendering.renderer_resources_discard(&rejected, &probe);
	testing.expect_value(t, rendering.renderer_resources_plan(&rejected, &probe, packet, old_peak, 0), scene.Status.Budget_Exceeded);
	testing.expect_value(t, s.observation.pending_bytes, u64(0));
	epoch: u64 = packet.definition_epoch;
	if !testing.expect_value(t, observation.observation_compact(&s.observation, .Before_Growth,
		s.bridge_projectile_entities[:]), scene.Status.Ok) || !testing.expect_value(t, scenarios.session_observe(&s), scene.Status.Ok)
	{
		return;
	}
	testing.expect(t, packet.definition_epoch > epoch || epoch > 1);
	reusable: int = -1;
	shared_sphere: u32 = packet.entities[s.bridge_projectile_entities[0]].geometry;
	for id, slot in s.bridge_projectile_entities
	{
		testing.expect_value(t, packet.entities[id].source_handle, owner.projectiles[slot].body.value);
		testing.expect_value(t, packet.entities[id].geometry, shared_sphere);
		if reusable < 0 && owner.projectiles[slot].state == .Idle
		{
			reusable = slot;
		}
	}
	testing.expect_value(t, packet.geometries[shared_sphere].kind, scene.Geometry_Kind.Sphere);
	if !testing.expect(t, reusable >= 0)
	{
		return;
	}
	v: Viewer = {budget=budget};
	showcase_test_headless_pane(t, &v, &s, .Connectivity);
	defer scene.packet_destroy(&v.panes[0].live_display);
	v.cursor.playback = .Paused;
	v.panes[0].policy = showcase_policy(.Connectivity);
	launch: physics.Ray = physics.ray({0, 14, -18}, {0, 0, 1}, 60);
	if testing.expect_value(t, destruction_showcase_pick(&v, launch, {distance=18, yaw=-f32(math.PI/2)}), scene.Status.Ok)
	{
		testing.expect_value(t, v.cursor.index, first_cut_tick);
		testing.expect_value(t, owner.projectiles[reusable].state, connectivity.Shot_State.Flight);
		testing.expect_value(t, v.panes[0].live_display.definition_epoch, packet.definition_epoch);
		connectivity_test_visible_projectile(t, &s, owner, reusable);
	}
	return;
}

connectivity_test_runtime_children_capped :: proc(t: ^testing.T, first_cut_tick: int, growth: u64)
{
	recipe, recipe_status := scenarios.recipe_admit(.Destruction_Connectivity, nil, input=.Live);
	v: Viewer = {budget=512<<20};
	defer testing.expect_value(t, close_content(&v), scene.Status.Ok);
	_, admitted := admit_live(&v, recipe, .Replace);
	if !testing.expect_value(t, recipe_status, scene.Status.Ok) || !testing.expect_value(t, admitted, scene.Status.Ok)
	{
		return;
	}
	s: ^scenarios.Session = v.admitting_live;
	owner: ^connectivity.Case = s.owner.(^connectivity.Case);
	target: destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS[0];
	ray: physics.Ray = connectivity.case_target_ray(target);
	focus: f32 = vectors.vector3_length(vectors.vector3_subtract(connectivity.case_aim_point(target), ray.origin));
	if !testing.expect_value(t, scenarios.session_connectivity_launch(s, ray, focus), scene.Status.Ok)
	{
		return;
	}
	for _ in 1 ..< first_cut_tick
	{
		step: scene.Status = scenarios.session_step(s, {mode=.Live});
		if !testing.expectf(t, step == .Ok, "matched Bridge step returned %v at native tick %d in %q", step, owner.tick, owner.operation)
		{
			return;
		}
	}
	if !testing.expect_value(t, owner.runtime_cut_count, 0)
	{
		return;
	}
	showcase_test_headless_pane(t, &v, s, .Connectivity);
	v.cursor.accumulator = 0.004;
	v.panes[0].policy = showcase_policy(.Connectivity);
	v.panes[0].renderer.bytes = 1<<20;
	display: ^scene.Scene_Packet = packet(&v, 0);
	retained_pane: Pane = v.panes[0];
	retained_frame: scene.Frame = display.frame;
	observed: u64 = observation.observation_bytes(&s.observation);
	s.observation.budget = observed;
	denial: scenarios.Step_Budget_Denial;
	status: scene.Status = scenarios.session_step(s, {mode=.Live}, max(u64), &denial);
	if !testing.expect_value(t, viewer_live_publish(&v, status, denial), scene.Status.Budget_Exceeded)
	{
		return;
	}
	testing.expect_value(t, denial.scope, scenarios.Step_Budget_Scope.Observation);
	testing.expect_value(t, owner.tick, u64(first_cut_tick));
	testing.expect(t, owner.runtime_cut_count > 0 && growth > 0);
	testing.expect(t, !destruction.session_has_outstanding_requests(&owner.session));
	testing.expect_value(t, s.observation.pending_bytes, u64(0));
	testing.expect_value(t, s.state, scenarios.Session_State.Failed);
	testing.expect_value(t, s.tick, first_cut_tick-1);
	testing.expect_value(t, v.cursor.index, first_cut_tick-1);
	testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
	testing.expect_value(t, v.cursor.accumulator, f64(0));
	testing.expect_value(t, v.required_bytes, s.observation.required_bytes);
	testing.expect_value(t, v.available_bytes, s.observation.budget);
	testing.expect(t, v.required_bytes > v.available_bytes);
	testing.expect_value(t, len(display.geometries), retained_pane.renderer.geometry_count);
	testing.expect_value(t, len(display.entities), retained_pane.renderer.entity_count);
	testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &retained_pane, size_of(Pane)), 0);
	testing.expect_value(t, mem.compare_ptrs(&display.frame, &retained_frame, size_of(scene.Frame)), 0);
	testing.expect_value(t, destruction_showcase_clear(&v), scene.Status.Invalid_Data);
	connectivity_test_failed_launch_and_reset(t, &v, ray);
}
