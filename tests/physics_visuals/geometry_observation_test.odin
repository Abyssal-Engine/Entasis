package physics_visuals

import observation "entasis_tools:physics/observation"
import "core:testing"
import "core:math"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
visual_geometry_matches_registered_shapes :: proc(t: ^testing.T)
{
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	shapes: [5]physics.Shape_Handle;
	status: physics.Status;
	shapes[0], status = physics.shape_add(&world, physics.box(2, 4, 6));
	testing.expect_value(t, status, physics.Status.Ok);
	shapes[1], status = physics.shape_add(&world, physics.sphere(0.75));
	testing.expect_value(t, status, physics.Status.Ok);
	shapes[2], status = physics.shape_add(&world, physics.capsule(0.5, 3));
	testing.expect_value(t, status, physics.Status.Ok);
	shapes[3], status = physics.shape_add(&world, physics.cylinder(0.6, 2));
	testing.expect_value(t, status, physics.Status.Ok);
	shapes[4], status = physics.shape_add(&world, physics.triangle({0, 0, 0}, {2, 0, 0}, {0, 3, 0}));
	testing.expect_value(t, status, physics.Status.Ok);
	o: observation.Observation = {budget=scene.DEFAULT_BUDGET};
	defer observation.observation_destroy(&o);
	for shape in shapes
	{
		testing.expect_value(t, observation.observation_add_shape(&o, &world, shape), scene.Status.Ok);
	}
	testing.expect_value(t, observation.observation_read(&o, &world), scene.Status.Ok);
	testing.expect_value(t, len(o.packet.geometries), 5);
	testing.expect_value(t, o.packet.geometries[0].size, scene.Vec3{2, 4, 6});
	testing.expect_value(t, o.packet.geometries[1].size.x, f32(0.75));
	testing.expect_value(t, o.packet.geometries[2].size, scene.Vec3{0.5, 3, 0});
	testing.expect_value(t, o.packet.geometries[3].size, scene.Vec3{0.6, 2, 0});
	testing.expect_value(t, o.packet.geometries[4].vertices[2], scene.Vec3{0, 3, 0});
	for &geometry, index in o.packet.geometries
	{
		testing.expect_value(t, scene.geometry_admit(&geometry, index), scene.Status.Ok);
	}
	testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
	testing.expect_value(t, o.packet.geometries[4].vertices[1], scene.Vec3{2, 0, 0});
	cases: [2]scenarios.Scenario = {.Convex_Hulls, .Compounds};
	for id in cases
	{
		r: scenarios.Recipe;
		visual_status: scene.Status;
		r, visual_status = scenarios.recipe_admit(id, nil);
		testing.expect_value(t, visual_status, scene.Status.Ok);
		s: scenarios.Session;
		defer scenarios.session_destroy(&s);
		visual_status = scenarios.session_create(&s, r);
		testing.expect_value(t, visual_status, scene.Status.Ok);
		if visual_status != .Ok
		{
			return;
		}
		testing.expect_value(t, scenarios.session_step(&s), scene.Status.Ok);
		p: ^scene.Scene_Packet = &s.observation.packet;
		if id == .Convex_Hulls
		{
			testing.expect_value(t, len(p.entities), 1);
			testing.expect_value(t, p.entities[0].kind, scene.Object_Kind.Shape);
			testing.expect_value(t, len(p.geometries[0].vertices), 8);
			testing.expect_value(t, len(p.geometries[0].indices), 36);
			testing.expect_value(t, p.frame.metrics[0].value, f64(0));
		}
		else
		{
			for entity in p.entities
			{
				g: ^scene.Geometry = &p.geometries[entity.geometry];
				testing.expect_value(t, g.kind, scene.Geometry_Kind.Compound);
				testing.expect_value(t, len(g.children), 3);
				testing.expect(t, math.abs(g.children[0].pose.position.x-(-1-5.0/6.0)) < 1e-5);
				testing.expect_value(t, g.children[0].geometry, g.children[2].geometry);
			}
		}
	}
}

@(test)
visual_identity_survives_topology_changes :: proc(t: ^testing.T)
{
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, physics.world_description_default()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	body: physics.Body_Handle;
	status: physics.Status;
	description: physics.Body_Description = physics.body_shapeless({inverse_mass=1}, physics.pose(), {}, physics.body_activity(-1, 255));
	body, status = physics.body_add(&world, description);
	testing.expect_value(t, status, physics.Status.Ok);
	o: observation.Observation = {budget=scene.DEFAULT_BUDGET};
	defer observation.observation_destroy(&o);
	id: u32;
	visual_status: scene.Status;
	id, visual_status = observation.observation_add(&o, &world, .Body, body.value);
	testing.expect_value(t, visual_status, scene.Status.Ok);
	testing.expect_value(t, id, u32(0));
	testing.expect_value(t, observation.observation_read(&o, &world), scene.Status.Ok);
	testing.expect_value(t, observation.observation_remove(&o, .Body, body.value), scene.Status.Ok);
	testing.expect_value(t, physics.body_remove(&world, body), physics.Status.Ok);
	replacement: physics.Body_Handle;
	replacement, status = physics.body_add(&world, description);
	testing.expect_value(t, status, physics.Status.Ok);
	id, visual_status = observation.observation_add(&o, &world, .Body, replacement.value);
	testing.expect_value(t, visual_status, scene.Status.Ok);
	testing.expect_value(t, id, u32(1));
	testing.expect_value(t, observation.observation_read(&o, &world), scene.Status.Ok);
	testing.expect_value(t, len(o.packet.frame.ids), 1);
	testing.expect_value(t, o.packet.frame.ids[0], u32(1));
	testing.expect_value(t, scene.frame_admit(&o.packet.frame, o.packet.entities[:], o.packet.geometries[:]), scene.Status.Ok);
	observation.observation_clear(&o);
	testing.expect_value(t, physics.world_clear(&world), physics.Status.Ok);
	body, status = physics.body_add(&world, description);
	testing.expect_value(t, status, physics.Status.Ok);
	id, visual_status = observation.observation_add(&o, &world, .Body, body.value);
	testing.expect_value(t, visual_status, scene.Status.Ok);
	testing.expect_value(t, id, u32(2));
	testing.expect_value(t, observation.observation_read(&o, &world), scene.Status.Ok);
	testing.expect_value(t, o.packet.frame.ids[0], u32(2));
}
