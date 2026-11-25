package cooking_tests

import "core:math"
import "core:testing"
import physics "entasis:physics"
import cooking "entasis:cooking"
import simulation "entasis:internal/simulation"

cooking_world_description :: proc () -> physics.World_Description
{
	description := physics.world_description_default();
	description.gravity = {};
	description.threading.worker_count = 1;
	return description;
}

@(test)
cooked_hull_import_copies_topology_and_inertia :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&ctx);

	points: [64]physics.Vector3;
	corners: [8]physics.Vector3 = {
		{-1, -1, -1}, {1, -1, -1}, {-1, 1, -1}, {1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, 1},
	};
	for index: int = 0; index < len(corners); index += 1
	{
		points[index] = corners[index];
	}
	for index: int = 8; index < len(points); index += 1
	{
		points[index] = {f32(index % 7 - 3) * 0.125, f32(index % 11 - 5) * 0.0625, f32(index % 13 - 6) * 0.0625};
	}
	cooked, cook_status := cooking.cook_hull(&ctx, points[:]);
	if !testing.expect_value(t, cook_status, physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooked_hull_destroy(&cooked);
	testing.expect_value(t, cooked.hull.point_count, i32(8));

	direct_inertia, direct_status := simulation.convex_hull_inertia(&cooked.hull, 3);
	if !testing.expect_value(t, direct_status, physics.Status.Ok)
	{
		return;
	}

	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, cooking_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	handle, import_status := cooking.cooked_hull_import(&world, &cooked);
	if !testing.expect_value(t, import_status, physics.Status.Ok)
	{
		return;
	}
	// the imported world shape must outlive the compact cooking storage
	testing.expect_value(t, cooking.cooked_hull_destroy(&cooked), physics.Status.Ok);
	// reuse the same pool for different geometry before reading the world copy
	for index: int = 0; index < len(points); index += 1
	{
		points[index] = {points[index].x * 2, points[index].y * 2, points[index].z * 2};
	}
	replacement: cooking.Cooked_Hull;
	replacement_status: physics.Status;
	replacement, replacement_status = cooking.cook_hull(&ctx, points[:]);
	if !testing.expect_value(t, replacement_status, physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooked_hull_destroy(&replacement);
	registered_inertia, registered_status := physics.shape_registered_inertia(&world, handle, 3);
	testing.expect_value(t, registered_status, physics.Status.Ok);
	testing.expect_value(t, registered_inertia, direct_inertia);
	testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
}

@(test)
cooked_mesh_and_compound_import_support_world_queries :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&ctx);

	triangles := [2]physics.Triangle{
		physics.triangle({-2, 0, -2}, {2, 0, -2}, {2, 0, 2}),
		physics.triangle({-2, 0, -2}, {2, 0, 2}, {-2, 0, 2}),
	};
	invalid_values: [2]f32 = {math.nan_f32(), math.inf_f32(1)};
	for value in invalid_values
	{
		malformed: [2]physics.Triangle = triangles;
		malformed[1].c.x = value;
		bad_mesh: cooking.Cooked_Mesh;
		status: physics.Status;
		bad_mesh, status = cooking.cook_mesh(&ctx, malformed[:]);
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect(t, bad_mesh.owner == nil && bad_mesh.mesh.triangles.memory == nil);
		bad_mesh, status = cooking.cook_mesh(&ctx, triangles[:], {value, 1, 1});
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect(t, bad_mesh.owner == nil && bad_mesh.mesh.triangles.memory == nil);
	}
	overflow: cooking.Cooked_Mesh;
	scale_status: physics.Status;
	overflow, scale_status = cooking.cook_mesh(&ctx, triangles[:], {2e38, 1, 1});
	testing.expect_value(t, scale_status, physics.Status.Invalid_Description);
	testing.expect(t, overflow.owner == nil && overflow.mesh.triangle_bounds.memory == nil);
	reflected: cooking.Cooked_Mesh;
	reflected, scale_status = cooking.cook_mesh(&ctx, triangles[:], {-1, 1, 1});
	if !testing.expect_value(t, scale_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, cooking.cooked_mesh_destroy(&reflected), physics.Status.Ok);

	mesh, mesh_status := cooking.cook_mesh(&ctx, triangles[:]);
	if !testing.expect_value(t, mesh_status, physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooked_mesh_destroy(&mesh);

	children := [2]cooking.Cooked_Compound_Child{
		{local_pose=physics.pose({-1, 0, 0}), shape_slot=0},
		{local_pose=physics.pose({1, 0, 0}), shape_slot=1},
	};
	compound, compound_status := cooking.cook_compound(&ctx, children[:]);
	if !testing.expect_value(t, compound_status, physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooked_compound_destroy(&compound);

	world: physics.World;
	if !testing.expect_value(t, physics.world_init(&world, cooking_world_description()), physics.Status.Ok)
	{
		return;
	}
	defer physics.world_destroy(&world);

	mesh_handle, import_mesh_status := cooking.cooked_mesh_import(&world, &mesh);
	if !testing.expect_value(t, import_mesh_status, physics.Status.Ok)
	{
		return;
	}
	_, static_status := physics.static_add(
		&world, physics.static_body(mesh_handle, physics.pose({0, -1, 0})), .None,
	);
	if !testing.expect_value(t, static_status, physics.Status.Ok)
	{
		return;
	}
	hit, ray_status := physics.ray_cast_closest(
		&world, physics.ray({0, 2, 0}, {0, -1, 0}, 10),
	);
	testing.expect_value(t, ray_status, physics.Status.Ok);
	testing.expect(t, hit.t > 2 && hit.t < 4);

	sphere_handle, sphere_status := physics.shape_add(&world, physics.sphere(0.5));
	if !testing.expect_value(t, sphere_status, physics.Status.Ok)
	{
		return;
	}
	box_handle, box_status := physics.shape_add(&world, physics.box(1, 1, 1));
	if !testing.expect_value(t, box_status, physics.Status.Ok)
	{
		return;
	}
	compound_handle, import_compound_status := cooking.cooked_compound_import(
		&world, &compound, []physics.Shape_Handle{sphere_handle, box_handle},
	);
	if !testing.expect_value(t, import_compound_status, physics.Status.Ok)
	{
		return;
	}
	compound_static: physics.Static_Handle;
	compound_static_status: physics.Status;
	compound_static, compound_static_status = physics.static_add(
		&world, physics.static_body(compound_handle, physics.pose({0, 2, 0})), .None,
	);
	if !testing.expect_value(t, compound_static_status, physics.Status.Ok)
	{
		return;
	}
	compound_hit: physics.Ray_Hit;
	compound_ray_status: physics.Status;
	compound_hit, compound_ray_status = physics.ray_cast_closest(
		&world, physics.ray({-1, 4, 0}, {0, -1, 0}, 10),
	);
	if !testing.expect_value(t, compound_ray_status, physics.Status.Ok)
	{
		return;
	}
	hit_static: physics.Static_Handle;
	hit_static_status: physics.Status;
	hit_static, hit_static_status = physics.collidable_static_handle(compound_hit.collidable);
	testing.expect_value(t, hit_static_status, physics.Status.Ok);
	testing.expect_value(t, hit_static, compound_static);
	testing.expect(t, math.abs(compound_hit.t - 1.5) <= 0.001);
}

@(test)
cooking_context_rejects_destroy_with_live_assets :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok)
	{
		return;
	}
	points := [4]physics.Vector3{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
	cooked, status := cooking.cook_hull(&ctx, points[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Shape_In_Use);
	testing.expect_value(t, cooking.cooked_hull_destroy(&cooked), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
}
