#+test
package physics_viewer

import "core:mem"
import "core:testing"
import rl "vendor:raylib"
import memory "entasis:memory"
import physics "entasis:physics"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
slice_convex_sphere_swipes_cut_while_held_and_retain_busy_tail :: proc(t: ^testing.T)
{
	for cycle: int = 0; cycle < 2; cycle += 1
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Convex_Compound), scene.Status.Ok) ||
			!testing.expect_value(t, slice_crossing_test_isolate(&f, 6), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, f.owner.fragment_collider, slice_lab.Fragment_Collider.Convex_Compound);
		if cycle == 1
		{
			block_status: physics.Status;
			_, block_status = slice_path_test_block_native(&f);
			if !testing.expect_value(t, block_status, physics.Status.Ok)
			{
				return;
			}
		}
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.owner.world, f.owner.root_nodes[6].body);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		center: rl.Vector3 = {body.pose.position.x, body.pose.position.y, body.pose.position.z};
		start: rl.Vector2 = slice_crossing_test_pixel(&f, center+rl.Vector3{-1.5, 0, 0});
		end: rl.Vector2 = slice_crossing_test_pixel(&f, center+rl.Vector3{1.5, 0, 0});
		slice_crossing_test_sample(&f, .Pressed, start);
		for sample: int = 0; sample < 9; sample += 1
		{
			fraction: f32 = f32(sample)/8;
			point: rl.Vector3 = center+rl.Vector3{-0.65+1.3*fraction, 0.1+0.3*(1-(2*fraction-1)*(2*fraction-1)), 0};
			slice_crossing_test_sample(&f, .Held, slice_crossing_test_pixel(&f, point));
		}
		slice_crossing_test_sample(&f, .Held, end);
		crossing: ^slice_lab.Slice_Crossing = &f.viewer.slice.stroke.crossings[6];
		if !testing.expect(t, (f.owner.path.ray_count if cycle == 0 else len(crossing.rays)) > 2)
		{
			return;
		}
		if cycle == 0
		{
			if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, f.owner.cut_count, 1);
			testing.expect_value(t, f.viewer.slice.state, Slice_Gesture_State.Dragging);
			slice_crossing_test_sample(&f, .Released, end);
		}
		else
		{
			testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1);
			slice_crossing_test_sample(&f, .Released, end);
			testing.expect_value(t, f.viewer.slice.stroke.pending_count, 1);
		}
		slice_crossing_test_complete(t, &f, .Up, end, cycle+1);
		testing.expect_value(t, f.owner.latest_cut_parent, 6);
		testing.expect_value(t, f.owner.root_nodes[6].state, slice_lab.Node_State.Retired);
		for child in f.owner.latest_cut_children
		{
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, child);
			testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Convex_Compound);
			testing.expect(t, len(node.visual.exterior)+len(node.visual.interior) > 0);
			child_body: physics.Body_State;
			child_body, status = physics.body_get(&f.owner.world, node.body);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			info: physics.Shape_Info;
			info, status = physics.shape_inspect(&f.owner.world, child_body.collidable.shape);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			testing.expect(t, node.cell_count > 0);
			testing.expect_value(t, info.type_id, physics.SHAPE_TYPE_CONVEX_HULL if node.cell_count == 1 else physics.SHAPE_TYPE_BIG_COMPOUND);
		}
	}
}

slice_path_test_convex_backing :: proc(owner: ^slice_lab.Case) -> u64
{
	return memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)+
		memory.buffer_pool_total_allocated_byte_count(&owner.source_context.pool)+
		memory.buffer_pool_total_allocated_byte_count(&owner.session.pool);
}

@(test)
slice_path_test_convex_budget :: proc(t: ^testing.T)
{
	Stage :: enum
	{
		Measure, Backing_Short, Backing_Exact, Visual_Short, Visual_Exact, Allocator_Refused,
	}
	origin: physics.Vector3 = {0, 0, -20};
	rays: [5]physics.Vector3 = {{-1.6, -0.35, 20}, {-0.5, 0.25, 20},
		{0, 0.4, 20}, {0.5, 0.25, 20}, {1.6, -0.35, 20}};
	growth, visual_bytes: u64;
	for stage in ([6]Stage{.Measure, .Backing_Short, .Backing_Exact, .Visual_Short, .Visual_Exact, .Allocator_Refused})
	{
		f: Slice_Crossing_Test_Fixture;
		defer slice_crossing_test_destroy(&f);
		if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Convex_Compound), scene.Status.Ok)
		{
			return;
		}
		owner: ^slice_lab.Case = f.owner;
		before: u64 = slice_path_test_convex_backing(owner);
		allowance: u64 = max(u64) if stage == .Measure else growth;
		if stage == .Backing_Short
		{
			allowance -= 1;
		}
		if !testing.expect_value(t, slice_lab.case_request_path(owner, 7, origin, rays[:], allowance), physics.Status.Ok)
		{
			return;
		}
		parent: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, 7);
		body: physics.Body_Handle = parent.body;
		if stage == .Allocator_Refused
		{
			// warm the record so the rejected allocation belongs to Convex preparation
			if !testing.expect_value(t, slice_lab.case_record_prepare(owner), physics.Status.Ok)
			{
				return;
			}
			slice_demo_test_cached_pane(&f);
			retained: Pane = f.viewer.panes[0];
			backing: u64 = slice_path_test_convex_backing(owner);
			f.viewer.budget = viewer_content_bytes(&f.viewer)+before+growth-backing+visual_bytes;
			{
				allocator: mem.Allocator = owner.storage_pool.allocator;
				defer owner.storage_pool.allocator = allocator;
				owner.storage_pool.allocator = mem.nil_allocator();
				testing.expect_value(t, select_frame(&f.viewer, 1), scene.Status.Out_Of_Memory);
			}
			testing.expect_value(t, owner.operation, "convex partition preparation");
			testing.expect_value(t, slice_path_test_convex_backing(owner), backing);
			testing.expect_value(t, owner.cut_count, 0);
			testing.expect_value(t, owner.pending_head, 0);
			testing.expect_value(t, parent.body, body);
			testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
			testing.expect_value(t, f.session.state, scenarios.Session_State.Failed);
			testing.expect_value(t, f.session.tick, 0);
			testing.expect_value(t, f.viewer.cursor.index, 0);
			testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Paused);
			testing.expect_value(t, mem.compare_ptrs(&f.viewer.panes[0], &retained, size_of(Pane)), 0);
			continue;
		}
		step_allowance: u64 = max(u64);
		if stage == .Measure || stage == .Visual_Short || stage == .Visual_Exact
		{
			// prepare and discard the same cut so only final visual slices need new bytes on the bounded step
			state, state_status := physics.body_get(&owner.world, body);
			if !testing.expect_value(t, state_status, physics.Status.Ok) ||
				!testing.expect_value(t, slice_lab.case_convex_prepare(owner, parent, state), physics.Status.Ok)
			{
				return;
			}
			warmed: u64 = slice_path_test_convex_backing(owner);
			staged_visuals: u64 = mesh_cut.bytes(&owner.pending_visual[0])+mesh_cut.bytes(&owner.pending_visual[1]);
			if !testing.expect_value(t, slice_lab.case_path_discard(owner), physics.Status.Ok)
			{
				return;
			}
			if stage == .Measure
			{
				growth = warmed-before;
				visual_bytes = staged_visuals;
				if !testing.expect(t, growth > 0 && visual_bytes > 1)
				{
					return;
				}
				continue;
			}
			testing.expect_value(t, warmed, before+growth);
			testing.expect_value(t, staged_visuals, visual_bytes);
			testing.expect_value(t, slice_lab.case_storage_bytes(owner), warmed);
			step_allowance = visual_bytes-1 if stage == .Visual_Short else visual_bytes;
		}
		admission: slice_lab.Case_Admission;
		short: scene.Availability = .Available if stage == .Backing_Short || stage == .Visual_Short else .Unavailable;
		status: physics.Status = slice_lab.case_step(owner, step_allowance, &admission);
		testing.expect_value(t, status, physics.Status.Capacity_Missing if short == .Available else physics.Status.Ok);
		if short == .Available
		{
			testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.Budget_Exceeded);
			testing.expect_value(t, admission.required, admission.available+1);
			testing.expect_value(t, owner.cut_count, 0);
			testing.expect_value(t, owner.pending_head, 0);
			testing.expect_value(t, parent.body, body);
			testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
			testing.expect_value(t, mesh_cut.bytes(&owner.pending_visual[0])+mesh_cut.bytes(&owner.pending_visual[1]), u64(0));
			if stage == .Visual_Short
			{
				testing.expect_value(t, owner.operation, "convex visual split");
				testing.expect_value(t, admission.required, visual_bytes);
				testing.expect_value(t, slice_lab.case_storage_bytes(owner), before+growth);
			}
			else
			{
				testing.expect(t, slice_path_test_convex_backing(owner) < before+growth);
			}
		}
		else
		{
			testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.None);
			testing.expect_value(t, owner.cut_count, 1);
			testing.expect_value(t, owner.latest_cut_parent, 7);
			testing.expect_value(t, parent.state, slice_lab.Node_State.Retired);
			testing.expect_value(t, slice_lab.case_path_limit(owner), u64(0));
			testing.expect_value(t, slice_path_test_convex_backing(owner), before+growth);
			testing.expect_value(t, slice_lab.case_storage_bytes(owner), before+growth+visual_bytes);
		}
	}
}

@(test)
slice_path_test_convex_cut_resumes_playback :: proc(t: ^testing.T)
{
	f: Slice_Crossing_Test_Fixture;
	defer slice_crossing_test_destroy(&f);
	if !testing.expect_value(t, slice_crossing_test_create(&f, .Destruction_Slice_Fruits_Convex_Compound), scene.Status.Ok)
	{
		return;
	}
	origin: physics.Vector3 = {0, 0, -20};
	rays: [5]physics.Vector3 = {{-1.6, -0.35, 20}, {-0.5, 0.25, 20},
		{0, 0.4, 20}, {0.5, 0.25, 20}, {1.6, -0.35, 20}};
	f.viewer.cursor.playback = .Paused;
	if !testing.expect(t, f.viewer.cursor.accumulator > 0)
	{
		return;
	}
	slice_submit(&f.viewer, 7, origin, rays[:]);
	if !testing.expect_value(t, f.viewer.slice.result, scene.Status.Ok) ||
		!testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Running) ||
		!testing.expect_value(t, f.viewer.cursor.accumulator, f64(0)) ||
		!testing.expect_value(t, f.owner.cut_count, 0) ||
		!testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok) ||
		!testing.expect_value(t, f.owner.cut_count, 1) ||
		!testing.expect_value(t, f.owner.latest_cut_parent, 7) ||
		!testing.expect_value(t, f.owner.root_nodes[7].state, slice_lab.Node_State.Retired)
	{
		return;
	}
	for step: int = 0; step < 120; step += 1
	{
		if !testing.expect_value(t, scenarios.session_step(&f.session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
	}
	testing.expect_value(t, f.session.state, scenarios.Session_State.Paused);
	testing.expect_value(t, f.viewer.cursor.playback, scene.Playback.Running);
	testing.expect_value(t, f.owner.tick, 121);
	testing.expect_value(t, f.owner.cut_count, 1);
	testing.expect_value(t, f.owner.pending_head, f.owner.pending_count);
	testing.expect_value(t, f.owner.path.state, slice_lab.Path_Cut_State.Empty);
	testing.expect_value(t, slice_lab.case_check(f.owner), physics.Status.Ok);
}
