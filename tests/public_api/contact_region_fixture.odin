package public_api_tests

import physics "entasis:physics"

import "core:testing"

// the plank initially overlaps the two inner supports
contact_region_fixture_add :: proc (
	world: ^physics.World, outer_support_x: f32 = 0,
) -> (physics.Body_Handle, physics.Static_Handle, physics.Status)
{
	block, status := physics.shape_add(world, physics.box(2, 1, 2));
	if status != .Ok
	{
		return {}, {}, status;
	}
	children := [4]physics.Compound_Child{
		physics.compound_child(block, physics.pose({-outer_support_x, 0, 0})),
		physics.compound_child(block, physics.pose({outer_support_x, 0, 0})),
		physics.compound_child(block, physics.pose({-1.5, 0, 0})),
		physics.compound_child(block, physics.pose({1.5, 0, 0})),
	};
	first := 0 if outer_support_x > 0 else 2;
	compound, compound_status := physics.shape_import_compound(world, children[first:]);
	if compound_status != .Ok
	{
		return {}, {}, compound_status;
	}
	floor, floor_status := physics.static_add(world, physics.static_body(compound, physics.pose()), .None);
	if floor_status != .Ok
	{
		return {}, {}, floor_status;
	}
	plank := physics.box(5.2, 1, 1.8);
	shape, shape_status := physics.shape_add(world, plank);
	if shape_status != .Ok
	{
		return {}, {}, shape_status;
	}
	inertia, inertia_status := physics.shape_inertia(plank, 1);
	if inertia_status != .Ok
	{
		return {}, {}, inertia_status;
	}
	body, body_status := physics.body_add(world, physics.body_dynamic(
		shape, inertia, physics.pose({0, 0.97, 0}), {}, physics.body_activity(-1, 255),
	));
	return body, floor, body_status;
}

contact_region_fixture_read :: proc (
	t: ^testing.T, world: ^physics.World, body: physics.Body_Handle,
) -> [2]physics.Solver_Contact_Data
{
	handles: [2]physics.Constraint_Handle;
	written, required, status := physics.body_constraints(world, body, handles[:]);
	data: [2]physics.Solver_Contact_Data;
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect_value(t, written, len(handles)) || !testing.expect_value(t, required, len(handles))
	{
		return data;
	}
	for handle, index in handles
	{
		value, read_status := physics.solver_contact_data(world, handle);
		if !testing.expect_value(t, read_status, physics.Status.Ok) ||
			!testing.expect_value(t, value.contact_count, u8(4))
		{
			return data;
		}
		data[index] = value;
	}
	testing.expect_value(t, data[0].pair_a, data[1].pair_a);
	testing.expect_value(t, data[0].pair_b, data[1].pair_b);
	testing.expect(t, data[0].constraint != data[1].constraint);
	return data;
}
