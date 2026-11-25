package physics_visuals

import "core:testing"
import "core:mem"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
visual_recipe_admits_only_case_settings :: proc(t: ^testing.T)
{
	r: scenarios.Recipe;
	status: scene.Status;
	valid: string = `{"scenario":"example/falling_box","settings":{},"input":"scripted","frames":61}`;
	r, status = scenarios.recipe_parse(transmute([]u8)valid);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, r.frames, 61);
	invalid: [7]string = {
		`{"scenario":"example/falling_box","settings":{"worker-count":2}}`,
		`{"scenario":"example/falling_box","scenario":"example/falling_box"}`,
		`{"scenario":"example/falling_box","unknown":1}`,
		`{"scenario":"example/absent"}`,
		`{"scenario":"example/destruction_slice_watermelon"}`,
		`{"scenario":"example/falling_box","input":"live"}`,
		`{"scenario":"benchmark/container","settings":{"rows":3}}`,
	};
	for data in invalid
	{
		_, status = scenarios.recipe_parse(transmute([]u8)data);
		testing.expect_value(t, status, scene.Status.Invalid_Data);
	}
	for scenario in ([2]scenarios.Scenario{.Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound})
	{
		catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
		entry: scenarios.Descriptor = catalog[scenario];
		resolved: scenarios.Scenario;
		resolved, status = scenarios.resolve(entry.id);
		testing.expect_value(t, status, scene.Status.Ok);
		testing.expect_value(t, resolved, scenario);
		testing.expect(t, .Input in entry.capabilities && .Workers in entry.capabilities);
	}
	_, status = scenarios.resolve("example/destruction_slice_watermelon");
	testing.expect_value(t, status, scene.Status.Invalid_Data);
	_, status = scenarios.resolve("example/destruction_slice_fruits");
	testing.expect_value(t, status, scene.Status.Invalid_Data);
	for _, index in scenarios.CATALOG
	{
		r, status = scenarios.recipe_admit(scenarios.Scenario(index), nil, frames=3);
		testing.expect_value(t, status, scene.Status.Ok);
		bytes: []u8;
		bytes, status = scenarios.recipe_encode(r);
		defer delete(bytes);
		testing.expect_value(t, status, scene.Status.Ok);
		decoded: scenarios.Recipe;
		decoded, status = scenarios.recipe_parse(bytes);
		testing.expect_value(t, status, scene.Status.Ok, value_expr=string(bytes));
		testing.expect_value(t, decoded, r);
	}

}

@(test)
visual_headless_cases_reject_before_publication :: proc(t: ^testing.T)
{
	unsupported: [9]scenarios.Scenario = {
		.Minimal_World, .Fixed_Step_Loop, .Sleep_And_Awaken, .Bulk_Body_Update,
		.Planetary_Gravity, .Background_Cooking, .External_Dispatcher,
		.Profiling_And_State_Export, .Custom_Constraint,
	};
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	for scenario in unsupported
	{
		testing.expect_value(t, catalog[scenario].purpose, scenarios.Case_Purpose.API_Example);
		testing.expect(t, .Visualization not_in catalog[scenario].capabilities);
		testing.expect(t, .Configurable_Workers not_in catalog[scenario].capabilities);
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(scenario, nil);
		testing.expect_value(t, status, scene.Status.Ok);
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		defer mem.tracking_allocator_destroy(&tracking);
		session: scenarios.Session;
		{
			context.allocator = mem.tracking_allocator(&tracking);
			status = scenarios.session_create(&session, recipe);
		}
		testing.expect_value(t, status, scene.Status.Unsupported);
		testing.expect(t, session.owner == nil);
		testing.expect_value(t, len(session.observation.packet.entities), 0);
		testing.expect_value(t, len(session.observation.packet.geometries), 0);
		testing.expect_value(t, tracking.total_allocation_count, i64(0));
		testing.expect_value(t, scenarios.session_destroy(&session), scene.Status.Ok);
	}
	testing.expect(t, .Visualization in catalog[.Falling_Box].capabilities);
	testing.expect_value(t, catalog[.Falling_Box].purpose, scenarios.Case_Purpose.API_Example);
	for scenario in ([4]scenarios.Scenario{.Destruction_Citadel, .Destruction_Slice,
		.Destruction_Slice_Fruits_Mesh, .Destruction_Slice_Fruits_Convex_Compound})
	{
		testing.expect_value(t, catalog[scenario].purpose, scenarios.Case_Purpose.Showcase);
		testing.expect(t, .Visualization in catalog[scenario].capabilities);
		testing.expect(t, .Configurable_Workers in catalog[scenario].capabilities);
	}
}
