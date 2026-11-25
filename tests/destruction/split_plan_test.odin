package destruction_tests

import math "entasis:math"

import "base:intrinsics"

import core_math "core:math"
import "core:mem"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

// reference math uses full f64 matrices and analytic box moments. it neither
// integrates hull faces nor invokes production COM, parallel-axis or inversion
Split_Test_Matrix :: [3][3]f64;
Split_Test_Vector :: [3]f64;

split_test_rotation :: proc "contextless" (q: physics.Quaternion) -> Split_Test_Matrix
{
	x: f64 = f64(q.x);
	y: f64 = f64(q.y);
	z: f64 = f64(q.z);
	w: f64 = f64(q.w);
	return {
		{1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)},
		{2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)},
		{2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)},
	};
}

split_test_rotate_tensor :: proc "contextless" (r, a: Split_Test_Matrix) -> Split_Test_Matrix
{
	result: Split_Test_Matrix;
	for i: int = 0; i < 3; i += 1
	{
		for j: int = 0; j < 3; j += 1
		{
			for k: int = 0; k < 3; k += 1
			{
				for l: int = 0; l < 3; l += 1
				{
					result[i][j] += r[i][k] * a[k][l] * r[j][l];
				}
			}
		}
	}
	return result;
}

split_test_transform :: proc "contextless" (r: Split_Test_Matrix, v: Split_Test_Vector) -> Split_Test_Vector
{
	return {r[0][0]*v[0] + r[0][1]*v[1] + r[0][2]*v[2], r[1][0]*v[0] + r[1][1]*v[1] + r[1][2]*v[2], r[2][0]*v[0] + r[2][1]*v[1] + r[2][2]*v[2]};
}

split_test_cross :: proc "contextless" (a, b: Split_Test_Vector) -> Split_Test_Vector
{
	return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}

split_test_vector :: proc "contextless" (v: physics.Vector3) -> Split_Test_Vector
{
	return {f64(v.x), f64(v.y), f64(v.z)};
}

split_test_matrix :: proc "contextless" (m: physics.Symmetric3x3) -> Split_Test_Matrix
{
	return {{f64(m.xx), f64(m.yx), f64(m.zx)}, {f64(m.yx), f64(m.yy), f64(m.zy)}, {f64(m.zx), f64(m.zy), f64(m.zz)}};
}

split_test_invert :: proc "contextless" (m: Split_Test_Matrix) -> Split_Test_Matrix
{
	result: Split_Test_Matrix;
	determinant: f64;
	for column: int = 0; column < 3; column += 1
	{
		a: int = (column + 1) % 3;
		b: int = (column + 2) % 3;
		result[column][0] = m[1][a]*m[2][b] - m[1][b]*m[2][a];
		determinant += m[0][column] * result[column][0];
	}
	for row: int = 1; row < 3; row += 1
	{
		for column: int = 0; column < 3; column += 1
		{
			a: int = (column + 1) % 3;
			b: int = (column + 2) % 3;
			c: int = (row + 1) % 3;
			d: int = (row + 2) % 3;
			result[column][row] = m[c][a]*m[d][b] - m[c][b]*m[d][a];
		}
	}
	for i: int = 0; i < 3; i += 1
	{
		for j: int = 0; j < 3; j += 1
		{
			result[i][j] /= determinant;
		}
	}
	return result;
}

split_test_reference :: proc "contextless" (
	chunks: []destruction.Chunk, members: []destruction.Chunk_ID, half_size: physics.Vector3,
) -> (mass: f64, center: Split_Test_Vector, tensor: Split_Test_Matrix)
{
	for id in members
	{
		chunk: destruction.Chunk = chunks[int(id)];
		mass += f64(chunk.mass);
		center += split_test_vector(chunk.local_pose.position) * f64(chunk.mass);
	}
	center /= mass;
	for id in members
	{
		chunk: destruction.Chunk = chunks[int(id)];
		m: f64 = f64(chunk.mass);
		x: f64 = f64(half_size.x);
		y: f64 = f64(half_size.y);
		z: f64 = f64(half_size.z);
		local: Split_Test_Matrix = {{m*(y*y + z*z)/3, 0, 0}, {0, m*(x*x + z*z)/3, 0}, {0, 0, m*(x*x + y*y)/3}};
		rotated: Split_Test_Matrix = split_test_rotate_tensor(split_test_rotation(chunk.local_pose.orientation), local);
		r: Split_Test_Vector = split_test_vector(chunk.local_pose.position) - center;
		for i: int = 0; i < 3; i += 1
		{
			for j: int = 0; j < 3; j += 1
			{
				tensor[i][j] += rotated[i][j] - m*r[i]*r[j];
				if i == j
				{
					tensor[i][j] += m*(r[0]*r[0] + r[1]*r[1] + r[2]*r[2]);
				}
			}
		}
	}
	return;
}

split_test_parent :: proc "contextless" (
	chunks: []destruction.Chunk, members: []destruction.Chunk_ID, half_size: physics.Vector3,
	body_pose: physics.Rigid_Pose = {}, body_velocity: physics.Body_Velocity = {},
) -> physics.Body_State
{
	mass: f64;
	center: Split_Test_Vector;
	tensor: Split_Test_Matrix;
	mass, center, tensor = split_test_reference(chunks, members, half_size);
	inverse: Split_Test_Matrix = split_test_invert(tensor);
	return {
		pose=body_pose, velocity=body_velocity,
		local_inertia={inverse_mass=f32(1/mass), inverse_inertia_tensor={f32(inverse[0][0]), f32(inverse[1][0]), f32(inverse[1][1]), f32(inverse[2][0]), f32(inverse[2][1]), f32(inverse[2][2])}},
		collidable=physics.collidable(physics.shape_handle_invalid(), {mode=.Continuous}, 0.025, 0.3),
		activity=physics.body_activity(0.05, 12),
	};
}

split_test_close :: proc (t: ^testing.T, actual, expected, scale: f64, tolerance: f64 = 3e-5)
{
	testing.expectf(t, abs(actual - expected) <= tolerance * max(scale, abs(expected)), "actual=%.12g expected=%.12g scale=%.12g tolerance=%g", actual, expected, scale, tolerance);
}

Split_Test_State :: struct
{
	asset: destruction.Asset,
	instances: [1]destruction.Instance,
	id: destruction.Instance_ID,
	mass_backing: []physics.Compound_Mass_Child,
	mass_data: destruction.Split_Mass_Data,
	graph_backing: []u64,
	graph: destruction.Connectivity_Workspace,
	plan_backing: []u64,
	workspace: destruction.Split_Plan_Workspace,
}

split_test_setup :: proc (
	t: ^testing.T, state: ^Split_Test_State, ctx: ^cooking.Cooking_Context,
	shape_slots: []^cooking.Cooked_Hull, chunks: []destruction.Chunk, bonds: []destruction.Bond,
) -> destruction.Split_Status
{
	asset_status: destruction.Asset_Status;
	state.asset, asset_status = destruction.asset_create(ctx, {chunks=chunks, bonds=bonds, shape_slots=shape_slots});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return .Invalid_Asset;
	}
	instance_status: destruction.Instance_Status;
	state.id, instance_status = destruction.instance_reserve(state.instances[:], 0, ctx, &state.asset);
	if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
	{
		return .Capacity_Missing;
	}
	state.mass_backing = make([]physics.Compound_Mass_Child, len(chunks));
	status: destruction.Split_Status;
	state.mass_data, status = destruction.split_mass_prepare(&state.asset, state.mass_backing);
	if !testing.expect_value(t, status, destruction.Split_Status.Ok)
	{
		return status;
	}
	graph_layout: destruction.Connectivity_Layout;
	graph_status: destruction.Connectivity_Status;
	graph_layout, graph_status = destruction.connectivity_storage_layout(len(chunks), len(chunks), len(chunks));
	testing.expect_value(t, graph_status, destruction.Connectivity_Status.Ok);
	state.graph_backing = make([]u64, graph_layout.word_count);
	state.graph, graph_status = destruction.connectivity_workspace_bind(state.graph_backing, len(chunks), len(chunks), len(chunks));
	testing.expect_value(t, graph_status, destruction.Connectivity_Status.Ok);
	layout: destruction.Split_Plan_Layout;
	layout, status = destruction.split_plan_storage_layout(len(chunks), len(chunks));
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	state.plan_backing = make([]u64, layout.word_count);
	state.workspace, status = destruction.split_plan_workspace_bind(state.plan_backing, len(chunks), len(chunks));
	return status;
}

split_test_destroy :: proc (state: ^Split_Test_State)
{
	delete(state.plan_backing);
	delete(state.graph_backing);
	delete(state.mass_backing);
	damage_test_release_instances(state.instances[:]);
	if state.asset.state == .Ready
	{
		_ = destruction.asset_destroy(&state.asset);
	}
}

split_test_break :: proc (t: ^testing.T, state: ^Split_Test_State, bonds: []destruction.Bond_ID) -> []destruction.Component_Change
{
	ring: []destruction.Damage_Command = make([]destruction.Damage_Command, len(bonds));
	defer delete(ring);
	commands: []destruction.Damage_Command = make([]destruction.Damage_Command, len(bonds));
	defer delete(commands);
	for bond, index in bonds
	{
		commands[index] = {instance=state.id, bond=bond, amount=100};
	}
	queue: destruction.Damage_Queue;
	status: destruction.Damage_Status;
	queue, status = destruction.damage_queue_bind(state.instances[:], ring);
	testing.expect_value(t, status, destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_enqueue(&queue, commands), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, len(bonds)).status, destruction.Damage_Status.Ok);
	result: destruction.Connectivity_Result = destruction.connectivity_update(state.instances[:], state.id, &state.graph, max(int));
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
	return state.graph.changes[:result.published];
}

split_test_check_plan :: proc (
	t: ^testing.T, state: ^Split_Test_State, plan: destruction.Split_Plan, half_size: physics.Vector3,
)
{
	members: []destruction.Chunk_ID = state.workspace.members[:int(plan.member_count)];
	mass: f64;
	center: Split_Test_Vector;
	tensor: Split_Test_Matrix;
	mass, center, tensor = split_test_reference(state.asset.chunks, members, half_size);
	split_test_close(t, f64(plan.mass), mass, mass);
	parent_r: Split_Test_Matrix = split_test_rotation(plan.parent.pose.orientation);
	parent_v: Split_Test_Vector = split_test_vector(plan.parent.velocity.linear);
	omega: Split_Test_Vector = split_test_vector(plan.parent.velocity.angular);
	parent_world_tensor: Split_Test_Matrix = split_test_rotate_tensor(parent_r, tensor);
	expected_l: Split_Test_Vector = split_test_transform(parent_world_tensor, omega);
	linear: Split_Test_Vector;
	angular: Split_Test_Vector;
	weighted_r: Split_Test_Vector;
	piece_mass_sum: f64;
	energy: f64;
	expected_energy: f64;
	for axis: int = 0; axis < 3; axis += 1
	{
		expected_energy += 0.5 * (mass * parent_v[axis]*parent_v[axis] + omega[axis]*expected_l[axis]);
		split_test_close(t, split_test_vector(plan.local_center)[axis], (center - split_test_vector(plan.asset_origin))[axis], 1);
	}
	for piece in state.workspace.pieces[:int(plan.piece_count)]
	{
		piece_mass: f64;
		piece_center: Split_Test_Vector;
		piece_tensor: Split_Test_Matrix;
		start: int = int(piece.members.start);
		end: int = start + int(piece.members.count);
		piece_mass, piece_center, piece_tensor = split_test_reference(state.asset.chunks, members[start:end], half_size);
		split_test_close(t, f64(piece.mass), piece_mass, piece_mass);
		split_test_close(t, 1 / f64(piece.body.local_inertia.inverse_mass), piece_mass, piece_mass);
		r: Split_Test_Vector = split_test_transform(parent_r, piece_center - center);
		v: Split_Test_Vector = parent_v + split_test_cross(omega, r);
		actual_tensor: Split_Test_Matrix = split_test_invert(split_test_matrix(piece.body.local_inertia.inverse_inertia_tensor));
		tensor_scale: f64 = max(piece_tensor[0][0], max(piece_tensor[1][1], piece_tensor[2][2]));
		for i: int = 0; i < 3; i += 1
		{
			for j: int = 0; j < 3; j += 1
			{
				split_test_close(t, actual_tensor[i][j], piece_tensor[i][j], tensor_scale);
			}
			split_test_close(t, split_test_vector(piece.local_center)[i], (piece_center - split_test_vector(plan.asset_origin))[i], 1);
			split_test_close(t, split_test_vector(piece.body.pose.position)[i], (split_test_vector(plan.parent.pose.position) + r)[i], 1, 5e-7);
			split_test_close(t, split_test_vector(piece.body.velocity.linear)[i], v[i], 1);
		}
		testing.expect_value(t, piece.body.pose.orientation, plan.parent.pose.orientation);
		testing.expect_value(t, piece.body.velocity.angular, plan.parent.velocity.angular);
		testing.expect_value(t, piece.body.activity, plan.parent.activity);
		testing.expect_value(t, piece.body.collidable.shape, physics.shape_handle_invalid());
		testing.expect_value(t, piece.body.collidable.continuity, plan.parent.collidable.continuity);
		testing.expect_value(t, piece.body.collidable.minimum_speculative_margin, plan.parent.collidable.minimum_speculative_margin);
		testing.expect_value(t, piece.body.collidable.maximum_speculative_margin, plan.parent.collidable.maximum_speculative_margin);
		// conservation uses actual output velocities and tensor, and the local
		// relative COM to avoid attributing world-position f32 ULPs to momentum
		actual_r: Split_Test_Vector = split_test_transform(parent_r, split_test_vector(piece.local_center) - split_test_vector(plan.local_center));
		actual_v: Split_Test_Vector = split_test_vector(piece.body.velocity.linear);
		actual_m: f64 = f64(piece.mass);
		actual_world_tensor: Split_Test_Matrix = split_test_rotate_tensor(parent_r, actual_tensor);
		spin: Split_Test_Vector = split_test_transform(actual_world_tensor, omega);
		linear += actual_v * actual_m;
		angular += spin + split_test_cross(actual_r, actual_v * actual_m);
		weighted_r += actual_r * actual_m;
		piece_mass_sum += actual_m;
		for axis: int = 0; axis < 3; axis += 1
		{
			energy += 0.5 * (actual_m*actual_v[axis]*actual_v[axis] + omega[axis]*spin[axis]);
		}
	}
	split_test_close(t, piece_mass_sum, mass, mass);
	split_test_close(t, energy, expected_energy, max(expected_energy, mass), 2e-4);
	for axis: int = 0; axis < 3; axis += 1
	{
		split_test_close(t, weighted_r[axis], 0, mass, 1e-4);
		split_test_close(t, linear[axis], mass * parent_v[axis], mass, 1e-4);
		split_test_close(t, angular[axis], expected_l[axis], max(mass, abs(expected_l[axis])), 2e-4);
	}
}

@(test)
split_preserves_mass_com_and_rigid_motion :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	// cooked source center must not be applied again to chunk.local_pose
	testing.expect_value(t, cooking.cooked_hull_destroy(&fixture.hull), physics.Status.Ok);
	half_size: physics.Vector3 = {1, 2, 3};
	points: [8]physics.Vector3;
	for index: int = 0; index < 8; index += 1
	{
		points[index] = {50 + f32(2*(index&1)-1), -30 + 2*f32(2*((index>>1)&1)-1), 20 + 3*f32(2*((index>>2)&1)-1)};
	}
	cook_status: physics.Status;
	fixture.hull, cook_status = cooking.cook_hull(&fixture.ctx, points[:]);
	if !testing.expect_value(t, cook_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, fixture.hull.center, physics.Vector3{50, -30, 20});
	rotations: [4]physics.Quaternion = {{w=1}, {z=0.6, w=0.8}, math.quaternion_normalize({1, 2, 3, 4}), math.quaternion_normalize({-2, 1, 4, 3})};
	for variant: int = 0; variant < 24; variant += 1
	{
		state: Split_Test_State;
		defer split_test_destroy(&state);
		shift: f32 = f32((variant / 8) * 8192);
		chunks: [9]destruction.Chunk;
		chunks[0] = asset_test_chunk(destruction.CHUNK_ID_NONE, .None);
		chunks[0].mass = 99;
		bonds: [7]destruction.Bond;
		for index: int = 1; index < 9; index += 1
		{
			chunks[index] = asset_test_chunk(0);
			chunks[index].mass = f32(index) * 0.25;
			chunks[index].local_pose = physics.pose({shift + 3*f32(index), -shift + f32((index*7)%5), 0.5*shift + f32(index%3)}, rotations[(index + variant)%4]);
			if index < 8
			{
				bonds[index - 1] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index + 1));
			}
		}
		chunks[8].anchor = .World;
		if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
		{
			return;
		}
		parent: physics.Body_State = split_test_parent(chunks[:], state.instances[0].component_members, half_size,
			physics.pose({125 + f32(variant), -500, 700}, rotations[variant%4]), physics.velocity({4, -2, 3}, {1.2, -0.75, 2.3}));
		breaks: [2]destruction.Bond_ID = {2, 5};
		changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
		testing.expect_value(t, len(changes), 3);
		plan: destruction.Split_Plan;
		status: destruction.Split_Status;
		plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
		if !testing.expect_value(t, status, destruction.Split_Status.Ok)
		{
			return;
		}
		split_test_check_plan(t, &state, plan, half_size);
		testing.expect_value(t, state.workspace.pieces[2].anchor, destruction.Chunk_Anchor.World);
		testing.expect(t, state.workspace.pieces[2].body.local_inertia.inverse_mass > 0);
		// repeated fragmentation uses the prior piece's copied body snapshot,
		// not the original source body or a second application of the impact
		parent = state.workspace.pieces[0].body;
		second_break: [1]destruction.Bond_ID = {0};
		changes = split_test_break(t, &state, second_break[:]);
		plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
		if !testing.expect_value(t, status, destruction.Split_Status.Ok)
		{
			return;
		}
		split_test_check_plan(t, &state, plan, half_size);
	}
}

@(test)
split_capacity_identity_and_parent_rejections_preserve_instance :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	state: Split_Test_State;
	defer split_test_destroy(&state);
	chunks: [4]destruction.Chunk;
	bonds: [3]destruction.Bond;
	for index: int = 0; index < 4; index += 1
	{
		chunks[index] = asset_test_chunk();
		chunks[index].local_pose.position = {f32(index * 3), f32(index&1), 0};
		if index < 3
		{
			bonds[index] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index + 1));
		}
	}
	if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	parent: physics.Body_State = split_test_parent(chunks[:], state.instances[0].component_members, {1, 1, 1}, physics.pose(), physics.velocity({1, 2, 3}, {2, -3, 4}));
	breaks: [3]destruction.Bond_ID = {0, 1, 2};
	changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
	snapshot: []u8 = make([]u8, int(state.instances[0].storage.length));
	defer delete(snapshot);
	intrinsics.mem_copy_non_overlapping(raw_data(snapshot), raw_data(state.instances[0].storage.memory[:len(snapshot)]), min(len(snapshot), len(state.instances[0].storage.memory[:len(snapshot)])) * size_of((state.instances[0].storage.memory[:len(snapshot)])[0]));
	before: destruction.Instance = state.instances[0];
	before_parent: physics.Body_State = parent;
	for member_capacity: int = 0; member_capacity <= 4; member_capacity += 1
	{
		for piece_capacity: int = 0; piece_capacity <= 4; piece_capacity += 1
		{
			workspace: destruction.Split_Plan_Workspace;
			status: destruction.Split_Status;
			workspace, status = destruction.split_plan_workspace_bind(state.plan_backing, member_capacity, piece_capacity);
			testing.expect_value(t, status, destruction.Split_Status.Ok);
			plan: destruction.Split_Plan;
			plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, workspace);
			if member_capacity == 4 && piece_capacity == 4
			{
				testing.expect_value(t, status, destruction.Split_Status.Ok);
				testing.expect_value(t, plan.piece_count, i32(4));
			}
			else
			{
				testing.expect_value(t, status, destruction.Split_Status.Capacity_Missing);
				testing.expect_value(t, plan, destruction.Split_Plan{});
			}
		}
	}
	status: destruction.Split_Status;
	state.workspace, status = destruction.split_plan_workspace_bind(state.plan_backing, 4, 4);
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	for variant: int = 0; variant < 12; variant += 1
	{
		bad_parent: physics.Body_State = parent;
		switch variant
		{
			case 0: bad_parent.local_inertia.inverse_mass = 0;
			case 1: bad_parent.local_inertia.inverse_mass *= 2;
			case 2: bad_parent.local_inertia.inverse_inertia_tensor.xx *= 2;
			case 3: bad_parent.local_inertia.inverse_inertia_tensor.yx = 1e20;
			case 4: bad_parent.pose.orientation = {};
			case 5: bad_parent.pose.position.y = core_math.nan_f32();
			case 6: bad_parent.velocity.linear.x = core_math.inf_f32(1);
			case 7: bad_parent.velocity.angular.z = core_math.nan_f32();
			case 8: bad_parent.local_inertia.inverse_mass = core_math.inf_f32(1);
			case 9: bad_parent.local_inertia.inverse_inertia_tensor.zz = core_math.nan_f32();
			case 10: bad_parent.local_inertia.inverse_inertia_tensor.yy = -1;
			case 11: bad_parent.local_inertia.inverse_mass = -1;
		}
		plan: destruction.Split_Plan;
		plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, bad_parent, changes, state.workspace);
		testing.expectf(t, status == .Parent_Mismatch, "parent variant=%d status=%v", variant, status);
		testing.expect_value(t, plan, destruction.Split_Plan{});
	}
	for variant: int = 0; variant < 7; variant += 1
	{
		bad: [4]destruction.Component_Change;
		intrinsics.mem_copy_non_overlapping(raw_data(bad[:]), raw_data(changes), min(len(bad[:]), len(changes)) * size_of((changes)[0]));
		switch variant
		{
			case 0: bad[3].source = 1;
			case 1: bad[3].component = 4;
			case 2: bad[3].component = -1;
			case 3: bad[3] = bad[2];
			case 4: bad[3].range.start += 1;
			case 5: bad[0].component = 1;
			case 6: bad[3].range.count = 0;
		}
		plan: destruction.Split_Plan;
		plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, bad[:], state.workspace);
		testing.expectf(t, status == .Invalid_Changes, "change variant=%d status=%v", variant, status);
		testing.expect_value(t, plan, destruction.Split_Plan{});
	}
	plan: destruction.Split_Plan;
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes[:3], state.workspace);
	testing.expect_value(t, status, destruction.Split_Status.Parent_Mismatch);
	testing.expect_value(t, plan, destruction.Split_Plan{});
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, {}, parent, changes, state.workspace);
	testing.expect_value(t, status, destruction.Split_Status.Invalid_Asset);
	testing.expect_value(t, mem.compare(snapshot, state.instances[0].storage.memory[:len(snapshot)]), 0);
	testing.expect_value(t, state.instances[0].component_count, before.component_count);
	testing.expect_value(t, state.instances[0].dirty_count, before.dirty_count);
	testing.expect_value(t, parent, before_parent);
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	retained_piece: destruction.Split_Piece = state.workspace.pieces[0];
	retained_members: [4]destruction.Chunk_ID;
	intrinsics.mem_copy_non_overlapping(raw_data(retained_members[:]), raw_data(state.workspace.members[:4]), min(len(retained_members[:]), len(state.workspace.members[:4])) * size_of((state.workspace.members[:4])[0]));
	// D14 scratch and the mutable instance may be recycled after the physical
	// records/members have been copied. eventual World commit must still resolve
	// the generation. D15 does not claim a stale plan can be committed
	for index: int = 0; index < len(state.graph.changes); index += 1
	{
		state.graph.changes[index] = {};
	}
	testing.expect_value(t, destruction.instance_release(state.instances[:], state.id), destruction.Instance_Status.Ok);
	testing.expect_value(t, state.workspace.pieces[0], retained_piece);
	testing.expect_value(t, mem.compare(mem.slice_to_bytes(state.workspace.members[:4]), mem.slice_to_bytes(retained_members[:])), 0);
	old: destruction.Instance_ID = state.id;
	instance_status: destruction.Instance_Status;
	state.id, instance_status = destruction.instance_reserve(state.instances[:], 0, &fixture.ctx, &state.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	plan, status = destruction.split_plan_prepare(state.instances[:], old, {}, {}, nil, {});
	testing.expect_value(t, status, destruction.Split_Status.Stale_Instance);
	testing.expect_value(t, plan, destruction.Split_Plan{});
	layout: destruction.Split_Plan_Layout;
	layout, status = destruction.split_plan_storage_layout(max(int), max(int));
	testing.expect_value(t, status, destruction.Split_Status.Capacity_Missing);
	layout, status = destruction.split_plan_storage_layout(-1, 0);
	testing.expect_value(t, status, destruction.Split_Status.Invalid_Argument);
	layout, status = destruction.split_plan_storage_layout(4, 4);
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	_, status = destruction.split_plan_workspace_bind(state.plan_backing[:layout.word_count - 1], 4, 4);
	testing.expect_value(t, status, destruction.Split_Status.Capacity_Missing);
	_, status = destruction.split_plan_workspace_bind(nil, 0, 0);
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	_, status = destruction.split_mass_prepare(&state.asset, state.mass_backing[:3]);
	testing.expect_value(t, status, destruction.Split_Status.Capacity_Missing);
	_, status = destruction.split_mass_prepare(nil, nil);
	testing.expect_value(t, status, destruction.Split_Status.Invalid_Asset);
}

@(test)
split_single_component_and_pending_damage_do_not_request_replacement :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	state: Split_Test_State;
	defer split_test_destroy(&state);
	chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
	bonds: [3]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(1, 2), asset_test_bond(2, 0)};
	if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	breaks: [1]destruction.Bond_ID = {0};
	changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
	testing.expect_value(t, len(changes), 1);
	status: destruction.Split_Status;
	plan: destruction.Split_Plan;
	// an unsplit component requires neither a dynamic parent nor plan capacity
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, {}, changes, {});
	testing.expect_value(t, status, destruction.Split_Status.No_Split);
	testing.expect_value(t, plan, destruction.Split_Plan{});
	ring: [1]destruction.Damage_Command;
	commands: [1]destruction.Damage_Command = {{instance=state.id, bond=1, amount=100}};
	queue: destruction.Damage_Queue;
	damage_status: destruction.Damage_Status;
	queue, damage_status = destruction.damage_queue_bind(state.instances[:], ring[:]);
	testing.expect_value(t, damage_status, destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_enqueue(&queue, commands[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).status, destruction.Damage_Status.Ok);
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, {}, changes, {});
	testing.expect_value(t, status, destruction.Split_Status.Pending_Damage);
	testing.expect_value(t, plan, destruction.Split_Plan{});
}

@(test)
split_extreme_mass_is_retained_or_explicitly_rejected :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	masses: [7]f32 = {1e-30, 1e-12, 1, 1e12, 1e30, 1e-39, 2e38};
	for mass, variant in masses
	{
		state: Split_Test_State;
		defer split_test_destroy(&state);
		chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
		chunks[0].mass = mass;
		chunks[1].mass = mass;
		chunks[0].local_pose.position = {-2, 0, 0};
		chunks[1].local_pose.position = {2, 0, 0};
		bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
		if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
		{
			return;
		}
		parent: physics.Body_State = split_test_parent(chunks[:], state.instances[0].component_members, {1, 1, 1}, physics.pose({1e6, -1e6, 1e6}), physics.velocity({3, -1, 2}, {0.25, -0.5, 0.75}));
		breaks: [1]destruction.Bond_ID = {0};
		changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
		plan: destruction.Split_Plan;
		status: destruction.Split_Status;
		plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
		if variant < 5
		{
			if !testing.expectf(t, status == .Ok, "mass=%g status=%v", mass, status)
			{
				return;
			}
			split_test_check_plan(t, &state, plan, {1, 1, 1});
			testing.expect(t, state.workspace.pieces[0].mass > 0);
		}
		else
		{
			testing.expectf(t, status == .Parent_Mismatch || status == .Mass_Not_Representable, "mass=%g status=%v", mass, status);
			testing.expect_value(t, plan, destruction.Split_Plan{});
		}
		testing.expect_value(t, state.instances[0].component_count, i32(2));
		testing.expect_value(t, state.instances[0].bond_health[0], f32(0));
	}
	// a late piece failure after one valid piece must not publish a prefix
	state: Split_Test_State;
	defer split_test_destroy(&state);
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[1].mass = 1e-39;
	bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
	if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	parent: physics.Body_State = split_test_parent(chunks[:], state.instances[0].component_members, {1, 1, 1}, physics.pose());
	breaks: [1]destruction.Bond_ID = {0};
	changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
	plan: destruction.Split_Plan;
	status: destruction.Split_Status;
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
	testing.expect_value(t, status, destruction.Split_Status.Mass_Not_Representable);
	testing.expect_value(t, plan, destruction.Split_Plan{});
}

Split_Test_Job :: struct
{
	instances: []destruction.Instance,
	id: destruction.Instance_ID,
	mass_data: destruction.Split_Mass_Data,
	parent: physics.Body_State,
	changes: []destruction.Component_Change,
	workspace: destruction.Split_Plan_Workspace,
	errors: int,
	mass_sum: f64,
}

split_test_worker :: proc (data: rawptr)
{
	job: ^Split_Test_Job = (^Split_Test_Job)(data);
	for iteration: int = 0; iteration < 128; iteration += 1
	{
		plan: destruction.Split_Plan;
		status: destruction.Split_Status;
		plan, status = destruction.split_plan_prepare(job.instances, job.id, job.mass_data, job.parent, job.changes, job.workspace);
		if status != .Ok
		{
			job.errors += 1;
			return;
		}
		job.mass_sum += f64(plan.mass);
	}
}

@(test)
split_prepared_plans_make_zero_allocator_requests_and_support_disjoint_workers :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	state: Split_Test_State;
	defer split_test_destroy(&state);
	chunks: [16]destruction.Chunk;
	bonds: [15]destruction.Bond;
	for index: int = 0; index < len(chunks); index += 1
	{
		chunks[index] = asset_test_chunk();
		chunks[index].local_pose.position = {f32(index), f32(index%3), 0};
		if index < len(bonds)
		{
			bonds[index] = asset_test_bond(destruction.Chunk_ID(index), destruction.Chunk_ID(index + 1));
		}
	}
	if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	parent: physics.Body_State = split_test_parent(chunks[:], state.instances[0].component_members, {1, 1, 1}, physics.pose(), physics.velocity({3, 2, 1}, {0.5, 1.5, -1}));
	breaks: [3]destruction.Bond_ID = {3, 7, 11};
	changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
	probe: Asset_Allocation_Probe = {backing=context.allocator, fail_at=1};
	allocator: mem.Allocator = {procedure=asset_test_allocator, data=&probe};
	errors: int;
	{
		context.allocator = allocator;
		context.temp_allocator = allocator;
		prepared_status: destruction.Split_Status;
		state.mass_data, prepared_status = destruction.split_mass_prepare(&state.asset, state.mass_backing);
		if prepared_status != .Ok
		{
			errors += 1;
		}
		for iteration: int = 0; iteration < 128; iteration += 1
		{
			plan: destruction.Split_Plan;
			status: destruction.Split_Status;
			plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
			if status != .Ok || plan.member_count != 16 || plan.piece_count != 4
			{
				errors += 1;
			}
			_, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, {});
			if status != .Capacity_Missing
			{
				errors += 1;
			}
		}
	}
	testing.expect_value(t, errors, 0);
	testing.expect_value(t, probe.requests, 0);
	// only the immutable post-connectivity partition and mass cache are shared.
	// each reader owns separate output/scratch. there are no concurrent writers
	jobs: [4]Split_Test_Job;
	workers: [4]^thread.Thread;
	backing: [4][]u64;
	for index: int = 0; index < len(jobs); index += 1
	{
		backing[index] = make([]u64, len(state.plan_backing));
		workspace: destruction.Split_Plan_Workspace;
		status: destruction.Split_Status;
		workspace, status = destruction.split_plan_workspace_bind(backing[index], 16, 16);
		testing.expect_value(t, status, destruction.Split_Status.Ok);
		jobs[index] = {instances=state.instances[:], id=state.id, mass_data=state.mass_data, parent=parent, changes=changes, workspace=workspace};
	}
	started: int;
	for index: int = 0; index < len(jobs); index += 1
	{
		workers[index] = thread.create_and_start_with_data(&jobs[index], split_test_worker);
		if workers[index] == nil
		{
			break;
		}
		started += 1;
	}
	for index: int = 0; index < started; index += 1
	{
		thread.join(workers[index]);
		thread.destroy(workers[index]);
		testing.expect_value(t, jobs[index].errors, 0);
		testing.expect_value(t, jobs[index].mass_sum, f64(16*128));
	}
	for index: int = 0; index < len(backing); index += 1
	{
		delete(backing[index]);
	}
	testing.expect_value(t, started, 4);
}

@(test)
split_precomputed_inversion_respects_the_physical_error_budget :: proc (t: ^testing.T)
{
	// a positive-definite, rod-like tensor with condition number near 20000.
	// simply checking finite/SPD output does not admit an accurate inverse
	children: [1]physics.Compound_Mass_Child = {{mass=1, inertia_tensor={
		0.5353463888168335, -0.17018893361091614, 0.937664806842804,
		-0.46876421570777893, -0.17169451713562012, 0.5270888209342957,
	}}};
	testing.expect_value(t, physics.compound_mass_tensor_validate(children[0].inertia_tensor), physics.Status.Ok);
	properties: physics.Compound_Mass_Properties;
	status: physics.Status;
	properties, status = physics.compound_mass_properties_precomputed(children[:]);
	if status == .Ok
	{
		a: Split_Test_Matrix = split_test_matrix(children[0].inertia_tensor);
		b: Split_Test_Matrix = split_test_matrix(properties.inertia.inverse_inertia_tensor);
		for i: int = 0; i < 3; i += 1
		{
			for j: int = 0; j < 3; j += 1
			{
				value: f64;
				for k: int = 0; k < 3; k += 1
				{
					value += a[i][k] * b[k][j];
				}
				expected: f64 = 0;
				if i == j
				{
					expected = 1;
				}
				split_test_close(t, value, expected, 1, 2e-4);
			}
		}
	}
	else
	{
		testing.expect_value(t, status, physics.Status.Invalid_Description);
		testing.expect_value(t, properties, physics.Compound_Mass_Properties{});
	}
}

@(test)
split_high_ids_copy_only_the_requested_source :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	state: Split_Test_State;
	defer split_test_destroy(&state);
	count: int = 65540;
	chunks: []destruction.Chunk = make([]destruction.Chunk, count);
	defer delete(chunks);
	for index: int = 0; index < count; index += 1
	{
		chunks[index] = asset_test_chunk();
	}
	chunks[count - 2].local_pose.position = {-4, 1, 3};
	chunks[count - 1].local_pose.position = {4, -1, -3};
	bonds: [1]destruction.Bond = {asset_test_bond(destruction.Chunk_ID(count - 2), destruction.Chunk_ID(count - 1))};
	if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks, bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	source: destruction.Component_Range = state.instances[0].components[count - 2];
	members: []destruction.Chunk_ID = state.instances[0].component_members[int(source.start):int(source.start + source.count)];
	parent: physics.Body_State = split_test_parent(chunks, members, {1, 1, 1}, physics.pose(), physics.velocity({1, 2, 3}, {1, -1, 1}));
	breaks: [1]destruction.Bond_ID = {0};
	changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
	testing.expect_value(t, len(changes), 2);
	status: destruction.Split_Status;
	minimal: destruction.Split_Plan_Layout;
	minimal, status = destruction.split_plan_storage_layout(2, 2);
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	delete(state.plan_backing);
	state.plan_backing = make([]u64, minimal.word_count);
	state.workspace, status = destruction.split_plan_workspace_bind(state.plan_backing, 2, 2);
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	plan: destruction.Split_Plan;
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
	if !testing.expect_value(t, status, destruction.Split_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, plan.member_count, i32(2));
	testing.expect_value(t, plan.piece_count, i32(2));
	testing.expect_value(t, state.workspace.members[0], destruction.Chunk_ID(count - 2));
	testing.expect_value(t, state.workspace.members[1], destruction.Chunk_ID(count - 1));
	testing.expect_value(t, plan.source, destruction.Component_ID(count - 2));
	testing.expect_value(t, state.instances[0].components[0], destruction.Component_Range{start=0, count=1});
	split_test_check_plan(t, &state, plan, {1, 1, 1});
}

@(test)
split_mixed_cooked_slots_keep_independent_mass_properties :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	testing.expect_value(t, cooking.cooked_hull_destroy(&fixture.hull), physics.Status.Ok);
	half_sizes: [2]physics.Vector3 = {{1, 2, 3}, {2, 0.5, 1}};
	second: cooking.Cooked_Hull;
	slots: [2]^cooking.Cooked_Hull = {&fixture.hull, &second};
	for slot: int = 0; slot < 2; slot += 1
	{
		points: [8]physics.Vector3;
		for index: int = 0; index < 8; index += 1
		{
			points[index] = {
				f32(2*(index&1)-1)*half_sizes[slot].x + 50*f32(slot),
				f32(2*((index>>1)&1)-1)*half_sizes[slot].y - 20*f32(slot),
				f32(2*((index>>2)&1)-1)*half_sizes[slot].z + 10*f32(slot),
			};
		}
		status: physics.Status;
		slots[slot]^, status = cooking.cook_hull(&fixture.ctx, points[:]);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	defer cooking.cooked_hull_destroy(&second);
	state: Split_Test_State;
	defer split_test_destroy(&state);
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].mass = 2;
	chunks[0].local_pose.position = {-3, 0, 0};
	chunks[1].mass = 3;
	chunks[1].shape_slot = 1;
	chunks[1].local_pose.position = {3, 0, 0};
	bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
	if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	// analytic tensor around COM x=0.6. parallel-axis sum is 43.2 on Y/Z
	parent: physics.Body_State = physics.body_shapeless(
		{inverse_mass=0.2, inverse_inertia_tensor={xx=f32(1.0/(119.0/12)), yy=f32(1.0/(35.0/3 + 43.2)), zz=f32(1.0/(91.0/12 + 43.2))}},
		physics.pose({10, 0, 0}), physics.velocity({}, {0, 0, 2}),
	);
	breaks: [1]destruction.Bond_ID = {0};
	changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
	plan: destruction.Split_Plan;
	status: destruction.Split_Status;
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
	if !testing.expect_value(t, status, destruction.Split_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, plan.mass, f32(5));
	split_test_close(t, f64(state.workspace.pieces[0].body.pose.position.x), 6.4, 1);
	split_test_close(t, f64(state.workspace.pieces[1].body.pose.position.x), 12.4, 1);
	split_test_close(t, f64(state.workspace.pieces[0].body.velocity.linear.y), -7.2, 1);
	split_test_close(t, f64(state.workspace.pieces[1].body.velocity.linear.y), 4.8, 1);
	for index: int = 0; index < 2; index += 1
	{
		piece: destruction.Split_Piece = state.workspace.pieces[index];
		h: Split_Test_Vector = split_test_vector(half_sizes[index]);
		m: f64 = f64(chunks[index].mass);
		split_test_close(t, f64(piece.body.local_inertia.inverse_inertia_tensor.xx), 3 / (m * (h[1]*h[1] + h[2]*h[2])), 1);
		split_test_close(t, f64(piece.body.local_inertia.inverse_inertia_tensor.yy), 3 / (m * (h[0]*h[0] + h[2]*h[2])), 1);
		split_test_close(t, f64(piece.body.local_inertia.inverse_inertia_tensor.zz), 3 / (m * (h[0]*h[0] + h[1]*h[1])), 1);
	}
}

@(test)
split_parent_matching_checks_weak_inertia_axes :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	state: Split_Test_State;
	defer split_test_destroy(&state);
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position = {-100, 0, 0};
	chunks[1].local_pose.position = {100, 0, 0};
	bonds: [1]destruction.Bond = {asset_test_bond(0, 1)};
	if !testing.expect_value(t, split_test_setup(t, &state, &fixture.ctx, fixture.slots[:], chunks[:], bonds[:]), destruction.Split_Status.Ok)
	{
		return;
	}
	parent: physics.Body_State = split_test_parent(chunks[:], state.instances[0].component_members, {1, 1, 1}, physics.pose(), physics.velocity({}, {0, 1, 0}));
	breaks: [1]destruction.Bond_ID = {0};
	changes: []destruction.Component_Change = split_test_break(t, &state, breaks[:]);
	plan: destruction.Split_Plan;
	status: destruction.Split_Status;
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
	testing.expect_value(t, status, destruction.Split_Status.Ok);
	// this change is tiny relative to the dominant inverse-inertia coefficient,
	// but halves the parent's physical angular momentum on the Y axis
	parent.local_inertia.inverse_inertia_tensor.yy *= 2;
	plan, status = destruction.split_plan_prepare(state.instances[:], state.id, state.mass_data, parent, changes, state.workspace);
	testing.expect_value(t, status, destruction.Split_Status.Parent_Mismatch);
	testing.expect_value(t, plan, destruction.Split_Plan{});
}
