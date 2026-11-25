package cooking_tests

import core_math "core:math"
import math "entasis:math"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import "core:testing"

// the analytic box tensor is independent of the triangle integration under test
mesh_mass_check_box :: proc (
	t: ^testing.T, ctx: ^cooking.Cooking_Context, size, offset: physics.Vector3,
	orientation: physics.Quaternion, mass: f32, winding: int,
)
{
	corners: [8]physics.Vector3 = {
		{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
	};
	for &corner in corners
	{
		corner = math.vector3_add(offset, math.quaternion_transform(
			math.vector3_scale(math.vector3_multiply(corner, size), 0.5), orientation,
		));
	}
	faces: [6][4]int = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 4, 7, 3},
		{1, 2, 6, 5}, {0, 1, 5, 4}, {3, 7, 6, 2}};
	triangles: [12]physics.Triangle;
	for face, index in faces
	{
		triangles[2*index] = physics.triangle(corners[face[0]], corners[face[1]], corners[face[2]]);
		triangles[2*index+1] = physics.triangle(corners[face[0]], corners[face[2]], corners[face[3]]);
	}
	if winding != 0
	{
		for &triangle in triangles
		{
			triangle.b, triangle.c = triangle.c, triangle.b;
		}
	}
	asset: cooking.Cooked_Mesh;
	status: physics.Status;
	asset, status = cooking.cook_mesh(ctx, triangles[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooked_mesh_destroy(&asset);
	properties: physics.Mesh_Mass_Properties;
	properties, status = cooking.cooked_mesh_closed_mass_properties(&asset, mass);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	expected_volume: f64 = f64(size.x)*f64(size.y)*f64(size.z);
	if winding == 0
	{
		expected_volume = -expected_volume;
	}
	testing.expectf(t, abs(f64(properties.volume)/expected_volume-1) < 5e-4,
		"box volume actual=%v expected=%v size=%v offset=%v", properties.volume, expected_volume, size, offset);
	testing.expect(t, math.vector3_length(math.vector3_subtract(properties.center, offset)) < 4e-7);
	testing.expect_value(t, properties.inertia.inverse_mass, 1/mass);
	testing.expect_value(t, physics.compound_mass_tensor_validate(properties.inertia.inverse_inertia_tensor), physics.Status.Ok);
	axes: [3]physics.Vector3 = {
		math.quaternion_transform({1, 0, 0}, orientation),
		math.quaternion_transform({0, 1, 0}, orientation),
		math.quaternion_transform({0, 0, 1}, orientation),
	};
	diagonal: [3]f64 = {
		f64(mass)*(f64(size.y)*f64(size.y)+f64(size.z)*f64(size.z))/12,
		f64(mass)*(f64(size.x)*f64(size.x)+f64(size.z)*f64(size.z))/12,
		f64(mass)*(f64(size.x)*f64(size.x)+f64(size.y)*f64(size.y))/12,
	};
	ordinary: [3][3]f64;
	for axis, index in axes
	{
		v: [3]f64 = {f64(axis.x), f64(axis.y), f64(axis.z)};
		for row: int = 0; row < 3; row += 1
		{
			for column: int = 0; column < 3; column += 1
			{
				ordinary[row][column] += diagonal[index]*v[row]*v[column];
			}
		}
	}
	tensor: physics.Symmetric3x3 = {f32(ordinary[0][0]), f32(ordinary[1][0]), f32(ordinary[1][1]),
		f32(ordinary[2][0]), f32(ordinary[2][1]), f32(ordinary[2][2])};
	testing.expect_value(t, physics.compound_mass_inverse_validate(tensor, properties.inertia.inverse_inertia_tensor), physics.Status.Ok);
	for triangle, index in triangles
	{
		actual: physics.Triangle = asset.mesh.triangles.memory[index];
		testing.expect_value(t, actual.a, math.vector3_subtract(triangle.a, properties.center));
		testing.expect_value(t, actual.b, math.vector3_subtract(triangle.b, properties.center));
		testing.expect_value(t, actual.c, math.vector3_subtract(triangle.c, properties.center));
	}
	_, centered, center_status := simulation.mesh_closed_center_of_mass(&asset.mesh);
	testing.expect_value(t, center_status, simulation.Physics_Status.Ok);
	testing.expect(t, math.vector3_length(centered) < 4e-7);
}

mesh_mass_check_invalid_inputs :: proc (t: ^testing.T, ctx: ^cooking.Cooking_Context)
{
	a: physics.Vector3 = {1, 2, 3};
	b: physics.Vector3 = {2, 2, 3};
	c: physics.Vector3 = {1, 3, 3};
	d: physics.Vector3 = {1, 2, 4};
	triangles: [4]physics.Triangle = {
		physics.triangle(a, c, b), physics.triangle(a, b, d),
		physics.triangle(a, d, c), physics.triangle(b, c, d),
	};
	for evaluate in ([2]proc (^cooking.Cooked_Mesh, f32, bool) -> (physics.Mesh_Mass_Properties, physics.Status){
		cooking.cooked_mesh_closed_mass_properties, cooking.cooked_mesh_open_mass_properties,
	})
	{
		for recenter in ([2]bool{false, true})
		{
			asset: cooking.Cooked_Mesh;
			status: physics.Status;
			asset, status = cooking.cook_mesh(ctx, triangles[:]);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			defer cooking.cooked_mesh_destroy(&asset);
			bounds: [4]math.Bounding_Box;
			for _, index in bounds
			{
				bounds[index] = asset.mesh.triangle_bounds.memory[index];
			}
			for mass in ([4]f32{core_math.nan_f32(), core_math.inf_f32(1), 0, -1})
			{
				_, status = evaluate(&asset, mass, recenter);
				testing.expect_value(t, status, physics.Status.Invalid_Argument);
				for triangle, index in triangles
				{
					testing.expect_value(t, asset.mesh.triangles.memory[index], triangle);
					testing.expect_value(t, asset.mesh.triangle_bounds.memory[index], bounds[index]);
				}
			}
			properties: physics.Mesh_Mass_Properties;
			properties, status = evaluate(&asset, 2, recenter);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, properties.inertia.inverse_mass, f32(0.5));
			testing.expect_value(t, physics.compound_mass_tensor_validate(properties.inertia.inverse_inertia_tensor), physics.Status.Ok);
		}
	}
}

@(test)
cooked_closed_mesh_mass_preserves_small_translated_solids :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooking_context_destroy(&ctx);
	mesh_mass_check_invalid_inputs(t, &ctx);
	sizes: [3]physics.Vector3 = {{1.6, 1.2, 1.4}, {0.0003, 0.02, 0.01}, {0.001, 0.004, 0.003}};
	masses: [3]f32 = {7, 8e-8, 1e-10};
	for size, index in sizes
	{
		for offset in ([2]physics.Vector3{{}, {0.219, -0.293, 0.756}})
		{
			for orientation in ([2]physics.Quaternion{{0, 0, 0, 1}, math.quaternion_from_axis_angle({0, 1, 0}, 0.7)})
			{
				for winding: int = 0; winding < 2; winding += 1
				{
					mesh_mass_check_box(t, &ctx, size, offset, orientation, masses[index], winding);
				}
			}
		}
	}
	flat: [1]physics.Triangle = {physics.triangle({0, 0, 0}, {1, 0, 0}, {0, 1, 0})};
	asset: cooking.Cooked_Mesh;
	status: physics.Status;
	asset, status = cooking.cook_mesh(&ctx, flat[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooked_mesh_destroy(&asset);
	_, status = cooking.cooked_mesh_closed_mass_properties(&asset, 1);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	testing.expect_value(t, asset.mesh.triangles.memory[0], flat[0]);
	_, status = cooking.cooked_mesh_closed_mass_properties(&asset, 0);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	// every face meets the triangle minimum, but solid volume is below cooking's floor
	tiny: [4]physics.Triangle = {
		physics.triangle({0, 0, 0}, {0, 0.001, 0}, {0.001, 0, 0}),
		physics.triangle({0, 0, 0}, {0.001, 0, 0}, {0, 0, 0.0003}),
		physics.triangle({0, 0, 0}, {0, 0, 0.0003}, {0, 0.001, 0}),
		physics.triangle({0.001, 0, 0}, {0, 0.001, 0}, {0, 0, 0.0003}),
	};
	tiny_asset: cooking.Cooked_Mesh;
	tiny_asset, status = cooking.cook_mesh(&ctx, tiny[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	defer cooking.cooked_mesh_destroy(&tiny_asset);
	_, status = cooking.cooked_mesh_closed_mass_properties(&tiny_asset, 1);
	testing.expect_value(t, status, physics.Status.Invalid_Description);
	for triangle, index in tiny
	{
		testing.expect_value(t, tiny_asset.mesh.triangles.memory[index], triangle);
	}

}
