package physics_visuals

import "core:testing"
import math "entasis:math"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
visual_slice_targeted_crossing_cuts_only_its_live_node :: proc(t: ^testing.T)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Slice, nil, input=.Live);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	session: scenarios.Session;
	defer scenarios.session_destroy(&session);
	if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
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
	left: physics.Vector3 = math.vector3_normalize({20, 0, 5});
	right: physics.Vector3 = math.vector3_normalize({-20, 0, 5});
	boundaries: [2]scene.Vec3 = {{left.x, left.y, left.z}, {right.x, right.y, right.z}};
	for target in ([2]int{-2, owner.node_count})
	{
		testing.expect_value(t, scenarios.session_slice_perspective(&session,
			{0, 1, 0}, {1, 0, 0}, {0, 5, -20}, boundaries, target), scene.Status.Invalid_Data);
		testing.expect_value(t, owner.pending_count, 0);
	}
	// the same wide stroke intersects all three middle-row pieces
	if !testing.expect_value(t, scenarios.session_slice_perspective(&session,
		{0, 1, 0}, {1, 0, 0}, {0, 5, -20}, boundaries, target=4), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.pending_node, 4);
	testing.expect_value(t, owner.pending_count, 1);
	first_request: slice_lab.Slice_Request = owner.request;
	testing.expect_value(t, scenarios.session_slice_perspective(&session,
		{0, 1, 0}, {1, 0, 0}, {0, 5, -21}, boundaries, target=3), scene.Status.Budget_Exceeded);
	testing.expect_value(t, owner.pending_node, 4);
	testing.expect_value(t, owner.pending_head, 0);
	testing.expect_value(t, owner.pending_count, 1);
	testing.expect_value(t, owner.request, first_request);
	testing.expect_value(t, owner.root_nodes[3].pending_next, -1);
	if !testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.cut_count, 1);
	testing.expect_value(t, owner.latest_cut_parent, 4);
	testing.expect_value(t, owner.root_nodes[4].state, slice_lab.Node_State.Retired);
	testing.expect_value(t, owner.root_nodes[3].state, slice_lab.Node_State.Live);
	testing.expect_value(t, owner.root_nodes[5].state, slice_lab.Node_State.Live);
	children: [2]int = owner.latest_cut_children;
	for child in children
	{
		testing.expect_value(t, slice_lab.case_node(owner, child).state, slice_lab.Node_State.Live);
	}
	// a retired node cannot retarget a later request onto its newly created pieces
	testing.expect_value(t, scenarios.session_slice_perspective(&session,
		{0, 1, 0}, {1, 0, 0}, {0, 5, -20}, boundaries, target=4), scene.Status.End);
	testing.expect_value(t, owner.cut_count, 1);
	testing.expect_value(t, owner.pending_head, owner.pending_count);
	testing.expect_value(t, owner.request, first_request);
	// a fresh crossing may explicitly name one child, while its sibling stays live
	left = math.vector3_normalize({0, 20, 2});
	right = math.vector3_normalize({0, -20, 2});
	boundaries = {{left.x, left.y, left.z}, {right.x, right.y, right.z}};
	if !testing.expect_value(t, scenarios.session_slice_perspective(&session,
		{1, 0, 0}, {0, 1, 0}, {0, 5, -20}, boundaries, target=children[0]), scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.cut_count, 2);
	testing.expect_value(t, owner.latest_cut_parent, children[0]);
	testing.expect_value(t, slice_lab.case_node(owner, children[0]).state, slice_lab.Node_State.Retired);
	testing.expect_value(t, slice_lab.case_node(owner, children[1]).state, slice_lab.Node_State.Live);
	testing.expect_value(t, scenarios.session_slice_perspective(&session,
		{1, 0, 0}, {0, 1, 0}, {0, 5, -20}, boundaries, target=children[0]), scene.Status.End);
	testing.expect_value(t, owner.cut_count, 2);
	testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
}
