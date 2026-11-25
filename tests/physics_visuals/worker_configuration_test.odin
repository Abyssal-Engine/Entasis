package physics_visuals

import "core:mem"
import "core:testing"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
visual_destruction_worker_recipe_uses_shared_dispatcher :: proc (t: ^testing.T)
{
	for data in ([3]string{
		`{"scenario":"example/destruction_slice","settings":{"workers":4},"input":"live"}`,
		`{"scenario":"example/destruction_slice_fruits_mesh","settings":{"workers":4},"input":"live"}`,
		`{"scenario":"example/destruction_slice_fruits_convex_compound","settings":{"workers":4},"input":"live"}`,
	})
	{
		recipe, status := scenarios.recipe_parse(transmute([]u8)data);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, recipe.workers, 4);
		encoded, encode_status := scenarios.recipe_encode(recipe);
		testing.expect_value(t, encode_status, scene.Status.Ok);
		defer delete(encoded);
		decoded, decode_status := scenarios.recipe_parse(encoded);
		testing.expect_value(t, decode_status, scene.Status.Ok);
		testing.expect_value(t, decoded.workers, 4);
		visual_slice_worker_recipe_steps_and_releases(t, decoded);
		decoded.workers = 1;
		visual_slice_worker_recipe_steps_and_releases(t, decoded);
	}
	for invalid in ([5]string{
		`{"scenario":"example/destruction_slice","settings":{"workers":0}}`,
		`{"scenario":"example/destruction_slice","settings":{"workers":33}}`,
		`{"scenario":"example/destruction_slice","settings":{"workers":1.5}}`,
		`{"scenario":"example/destruction_slice","settings":{"worker-count":4}}`,
		`{"scenario":"example/falling_box","settings":{"workers":4}}`,
	})
	{
		_, invalid_status := scenarios.recipe_parse(transmute([]u8)invalid);
		testing.expect_value(t, invalid_status, scene.Status.Invalid_Data);
	}
}

visual_slice_worker_recipe_steps_and_releases :: proc(t: ^testing.T, recipe: scenarios.Recipe)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	defer testing.expect_value(t, len(tracker.allocation_map), 0);
	context.allocator = mem.tracking_allocator(&tracker);

	session: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&session), scene.Status.Ok);
	if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
	{
		return;
	}
	owner: ^slice_lab.Case = session.owner.(^slice_lab.Case);
	testing.expect_value(t, owner.description.threading.worker_count, i32(recipe.workers));
	testing.expect_value(t, owner.description.allocator, context.allocator);
	testing.expect_value(t, owner.fragment_collider, slice_lab.Fragment_Collider.Convex_Compound if recipe.scenario == .Destruction_Slice_Fruits_Convex_Compound else slice_lab.Fragment_Collider.Mesh);
	if recipe.workers == 1
	{
		testing.expect_value(t, owner.description.threading.external_dispatcher, nil);
		testing.expect_value(t, owner.session.description.dispatcher, nil);
	}
	else
	{
		testing.expect_value(t, owner.description.threading.external_dispatcher, &owner.dispatcher.boundary);
		testing.expect_value(t, owner.session.description.dispatcher, &owner.dispatcher);
	}
	testing.expect_value(t, owner.session.description.worker_count, recipe.workers);
	target: int = 0 if recipe.scenario == .Destruction_Slice else 6;
	body: physics.Body_State;
	body_status: physics.Status;
	body, body_status = physics.body_get(&owner.world, owner.parents[target]);
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	request: slice_lab.Slice_Request = visual_slice_center_request(slice_lab.case_node(owner, target), body);
	if !testing.expect_value(t, slice_lab.case_request_slice(owner, &request, target), physics.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.cut_count, 1);
	testing.expect_value(t, session.step_timing.workers, i32(recipe.workers));
}
