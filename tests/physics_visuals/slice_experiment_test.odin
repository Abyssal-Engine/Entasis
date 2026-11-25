package physics_visuals

import "core:mem"
import "core:testing"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import math "entasis:math"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

visual_slice_sphere_cut :: proc(t: ^testing.T, session: ^scenarios.Session, owner: ^slice_lab.Case, target: int) -> int
{
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, target);
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(&owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return -1;
	}
	origin: physics.Vector3 = {0, 0, -20};
	first: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {0, 0.35, 20}, {1.5, 0.1, 20}};
	recut: [3]physics.Vector3 = {{0, -1.5, 20}, {0.12, 0, 20}, {0, 1.5, 20}};
	rays: []physics.Vector3 = first[:] if node.depth == 0 else recut[:];
	before: int = owner.cut_count;
	if !testing.expect_value(t, scenarios.session_slice_path(session, target,
		{origin.x, origin.y, origin.z}, rays), scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_step(session, {mode=.Live}), scene.Status.Ok) ||
		!testing.expect_value(t, owner.cut_count, before+1)
	{
		return -1;
	}
	testing.expect_value(t, owner.latest_cut_parent, target);
	testing.expect_value(t, node.state, slice_lab.Node_State.Retired);
	testing.expect_value(t, node.visual.ownership, mesh_cut.Ownership.Empty);
	mass: f32;
	for child in owner.latest_cut_children
	{
		piece: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, child);
		testing.expect_value(t, piece.parent, target);
		testing.expect_value(t, piece.depth, node.depth+1);
		testing.expect_value(t, piece.root, node.root);
		testing.expect_value(t, piece.visual.ownership, mesh_cut.Ownership.Owned);
		testing.expect(t, len(piece.visual.interior) > 0);
		mesh_slice_closed(t, &piece.visual);
		info: physics.Shape_Info;
		info, status = physics.shape_inspect(&owner.world, piece.shape);
		testing.expect_value(t, status, physics.Status.Ok);
		expected_shape: physics.Shape_Type_ID = physics.SHAPE_TYPE_MESH;
		if owner.fragment_collider == .Convex_Compound
		{
			testing.expect(t, piece.cell_count > 0);
			expected_shape = physics.SHAPE_TYPE_CONVEX_HULL if piece.cell_count == 1 else physics.SHAPE_TYPE_BIG_COMPOUND;
		}
		testing.expect_value(t, info.type_id, expected_shape);
		body: physics.Body_State;
		body, status = physics.body_get(&owner.world, piece.body);
		testing.expect_value(t, status, physics.Status.Ok);
		mass += 1/body.local_inertia.inverse_mass;
		// compare the original root origin before and after recentering
		anchor: physics.Vector3 = math.vector3_subtract(parent.pose.position,
			math.quaternion_transform(node.root_offset, parent.pose.orientation));
		child_anchor: physics.Vector3 = math.vector3_subtract(body.pose.position,
			math.quaternion_transform(piece.root_offset, body.pose.orientation));
		testing.expect(t, math.vector3_length(math.vector3_subtract(child_anchor, anchor)) < 2e-5);
	}
	testing.expect(t, abs(mass-node.mass) < 1e-4);
	testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
	visual_slice_surfaces(t, owner, &session.observation.packet);
	visual_expect_frame_metrics(t, &session.observation.packet.frame,
		{{.Operation_Index, f64(owner.cut_count)}, {.Destruction_Pieces, f64(owner.body_count-1)}});
	return owner.latest_cut_children[0];
}

@(test)
visual_slice_spheres_cut_recut_reset_preserves_geometry_and_ownership :: proc(t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	context.allocator = mem.tracking_allocator(&tracker);
	for scenario in ([2]scenarios.Scenario{.Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound})
	{
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(scenario, nil, input=.Live, workers=2);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		session: scenarios.Session;
		defer scenarios.session_destroy(&session);
		for cycle: int = 0; cycle < 2; cycle += 1
		{
			if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
			{
				return;
			}
			owner: ^slice_lab.Case = session.owner.(^slice_lab.Case);
			testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
			testing.expect_value(t, session.step_timing.workers, i32(2));
			visual_expect_frame_metrics(t, &session.observation.packet.frame,
				{{.Operation_Index, 0}, {.Destruction_Pieces, f64(slice_lab.ROOT_COUNT)}});
			visual_slice_surfaces(t, owner, &session.observation.packet);
			if cycle == 0
			{
				child: int = visual_slice_sphere_cut(t, &session, owner, 4);
				if child < 0
				{
					return;
				}
				node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, child);
				testing.expect_value(t, physics.body_set_pose(&owner.world, node.body,
					{position={10, 12, -3}, orientation={w=1}}), physics.Status.Ok);
				testing.expect_value(t, physics.body_set_velocity(&owner.world, node.body, {}), physics.Status.Ok);
				if visual_slice_sphere_cut(t, &session, owner, child) < 0
				{
					return;
				}
			}
			testing.expect_value(t, scenarios.session_destroy(&session), scene.Status.Ok);
			testing.expect_value(t, tracker.current_memory_allocated, i64(0));
			testing.expect_value(t, len(tracker.bad_free_array), 0);
		}
	}
}

@(test)
visual_slice_visual_allocation_failure_preserves_native_cut_and_retry :: proc(t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	context.allocator = mem.tracking_allocator(&tracker);
	owner: slice_lab.Case;
	defer slice_lab.case_destroy(&owner);
	if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
	{
		return;
	}
	parent: physics.Body_Handle = owner.parents[6];
	rays: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {0, 0.35, 20}, {1.5, 0.1, 20}};
	if !testing.expect_value(t, slice_lab.case_request_path(&owner, 6, {0, 0, -20}, rays[:]), physics.Status.Ok)
	{
		return;
	}
	failed: physics.Status;
	{
		context.allocator = mem.nil_allocator();
		failed = slice_lab.case_step(&owner);
	}
	testing.expect_value(t, failed, physics.Status.Capacity_Missing);
	testing.expect_value(t, owner.session.queued, 0);
	testing.expect_value(t, owner.cut_count, 0);
	testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
	testing.expect_value(t, owner.parents[6], parent);
	testing.expect_value(t, owner.root_nodes[6].visual.ownership, mesh_cut.Ownership.Empty);
	for visual in owner.pending_visual
	{
		testing.expect_value(t, visual.ownership, mesh_cut.Ownership.Empty);
	}
	if !testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.cut_count, 1);
	testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}
