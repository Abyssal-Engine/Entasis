package physics_visuals

import "core:fmt"
import core_math "core:math"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"

SLICE_CONVEX_TEST_CELL_CAPACITY :: 8;

Slice_Convex_Test_Group :: struct
{
	shape: physics.Shape_Handle,
	properties: physics.Compound_Mass_Properties,
	leaf_count: int,
	leaves: [SLICE_CONVEX_TEST_CELL_CAPACITY]physics.Shape_Handle,
	children: [SLICE_CONVEX_TEST_CELL_CAPACITY]physics.Compound_Child,
	mass_children: [SLICE_CONVEX_TEST_CELL_CAPACITY]physics.Compound_Mass_Child,
}

Slice_Convex_Test_Fixture :: struct
{
	ctx: cooking.Cooking_Context,
	pool: memory.Buffer_Pool,
	source: cooking.Cooked_Hull,
	partition: slice_lab.Convex_Partition_Workspace,
	world: physics.World,
	points: [3]mesh_cut.Path_Point,
	frame: mesh_cut.Path_Frame,
	groups: [2]Slice_Convex_Test_Group,
}

slice_convex_test_create :: proc(f: ^Slice_Convex_Test_Fixture, rays: [][3]f32,
	sources: int = 1) -> physics.Status
{
	status: physics.Status = cooking.cooking_context_init_with_allocator(&f.ctx, context.allocator, 4096);
	if status != .Ok
	{
		return status;
	}
	if memory.buffer_pool_initialize_with_allocator(&f.pool, context.allocator, 4096) != .Ok
	{
		return .Capacity_Missing;
	}
	vertices: [8]physics.Vector3;
	for point, index in MESH_SLICE_BOX_POINTS
	{
		vertices[index] = {point.x, point.y, point.z};
	}
	f.source, status = cooking.cook_hull(&f.ctx, vertices[:]);
	if status != .Ok
	{
		return status;
	}
	frame_status: mesh_cut.Status;
	f.frame, frame_status = mesh_cut.path_frame({0, 0, -10}, rays, f.points[:]);
	if frame_status != .Ok
	{
		return .Invalid_Description;
	}
	status = slice_lab.convex_partition_workspace_reserve(&f.partition, &f.pool, sources,
		len(f.frame.points)-1, max(u64), &f.ctx);
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = simulation.convex_hull_inertia(&f.source.hull, 8);
	if status != .Ok
	{
		return status;
	}
	tensor: physics.Symmetric3x3;
	tensor, status = slice_lab.convex_cell_tensor(inertia.inverse_inertia_tensor);
	if status != .Ok
	{
		return status;
	}
	for index: int = 0; index < sources; index += 1
	{
		f.partition.sources.memory[index] = {hull=&f.source.hull,
			root_center={0, -3*f32(index), 0}, volume=8, mass=8, tensor=tensor};
	}
	kind: cooking.Convex_Cut_Kind;
	kind, status = slice_lab.convex_partition_prepare(&f.partition,
		f.partition.sources.memory[:sources], &f.frame, &f.ctx, &f.pool, max(u64));
	if status != .Ok || kind != .Split
	{
		return status if status != .Ok else .Invalid_Description;
	}
	description: physics.World_Description = physics.world_description_default();
	description.allocator = context.allocator;
	description.damping = {};
	description.solve.substeps, description.solve.velocity_iterations = 4, 1;
	status = physics.world_init_with_allocation_scope(&f.world, description, .All_Owned);
	if status != .Ok
	{
		return status;
	}
	for side in mesh_cut.Side
	{
		group: ^Slice_Convex_Test_Group = &f.groups[int(side)];
		group.shape, group.properties, group.leaf_count, status = slice_lab.convex_partition_import(
			&f.world, &f.partition, f.partition.sources.memory[:sources], side,
			group.leaves[:], group.children[:], group.mass_children[:]);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

slice_convex_test_destroy :: proc(f: ^Slice_Convex_Test_Fixture)
{
	if f.world != nil
	{
		_ = physics.world_destroy(&f.world);
	}
	if f.pool.state == .Ready
	{
		_ = slice_lab.convex_partition_workspace_destroy(&f.partition, &f.pool);
		_ = memory.buffer_pool_dispose(&f.pool);
	}
	if f.source.state == .Ready
	{
		_ = cooking.cooked_hull_destroy(&f.source);
	}
	if f.ctx.state == .Ready
	{
		_ = cooking.cooking_context_destroy(&f.ctx);
	}
}

slice_convex_test_contains :: proc "contextless" (f: ^Slice_Convex_Test_Fixture,
	output: slice_lab.Convex_Partition_Output, point: physics.Vector3, tolerance: f32 = 2e-5) -> int
{
	row: ^slice_lab.Convex_Partition_Row = &f.partition.rows.memory[output.row_index];
	hull: ^simulation.Convex_Hull = slice_lab.convex_partition_hull(&f.partition,
		f.partition.sources.memory[:f.partition.sources.length], output.row_index);
	local: physics.Vector3 = math.vector3_subtract(point, row.cell.root_center);
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		normal: physics.Vector3;
		offset: f32;
		normal, offset = simulation.convex_hull_get_face_plane(hull, face);
		if math.vector3_dot(normal, local)-offset > tolerance
		{
			return 0;
		}
	}
	return 1;
}

slice_convex_test_side :: proc "contextless" (frame: ^mesh_cut.Path_Frame,
	point: physics.Vector3) -> mesh_cut.Side
{
	projected: [3]f64 = mesh_cut.path_coordinates(frame, {point.x, point.y, point.z});
	progress: f64 = projected.x/projected.z;
	sector: int;
	for sector+2 < len(frame.points) && progress > frame.points[sector+1].u
	{
		sector += 1;
	}
	slope, intercept: f64 = mesh_cut.path_coefficients(frame, sector);
	return .Front if projected.y-slope*projected.x-intercept*projected.z >= 0 else .Back;
}

@(test)
visual_convex_slice_preserves_concave_gaps_and_coverage :: proc(t: ^testing.T)
{
	// this cooked thin tetrahedron's valid inverse loses conditioning in f32 cofactors
	inverse: physics.Symmetric3x3 = {6.3434812e7, 3.418615e8, 1.8594671e9,
		-2.3937368e7, -1.3016143e8, 9.678845e6};
	tensor: physics.Symmetric3x3;
	tensor_status: physics.Status;
	tensor, tensor_status = slice_lab.convex_cell_tensor(inverse);
	if !testing.expect_value(t, tensor_status, physics.Status.Ok) ||
		!testing.expect_value(t, physics.compound_mass_tensor_validate(tensor), physics.Status.Ok) ||
		!testing.expect_value(t, physics.compound_mass_inverse_validate(tensor, inverse), physics.Status.Ok)
	{
		return;
	}

	for rays_count: int = 2; rays_count <= 3; rays_count += 1
	{
		f: Slice_Convex_Test_Fixture;
		defer slice_convex_test_destroy(&f);
		straight: [2][3]f32 = {{-2, 0, 10}, {2, 0, 10}};
		curve: [3][3]f32 = {{-2, 0, 10}, {0, 0.75, 10}, {2, 0, 10}};
		rays: [][3]f32 = straight[:] if rays_count == 2 else curve[:];
		if !testing.expect_value(t, slice_convex_test_create(&f, rays), physics.Status.Ok)
		{
			return;
		}
		mass: f64;
		for side in mesh_cut.Side
		{
			group: ^Slice_Convex_Test_Group = &f.groups[int(side)];
			info: physics.Shape_Info;
			status: physics.Status;
			info, status = physics.shape_inspect(&f.world, group.shape);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, info.type_id,
				physics.SHAPE_TYPE_CONVEX_HULL if group.leaf_count == 1 else physics.SHAPE_TYPE_BIG_COMPOUND);
			testing.expect_value(t, group.leaf_count, 1 if rays_count == 2 else 2);
			mass += f64(group.properties.mass);
		}
		testing.expect(t, abs(mass-8) < 2e-5);
		paired: int;
		for output in f.partition.outputs.memory[:f.partition.output_count]
		{
			row: ^slice_lab.Convex_Partition_Row = &f.partition.rows.memory[output.row_index];
			hull: ^simulation.Convex_Hull = slice_lab.convex_partition_hull(&f.partition,
				f.partition.sources.memory[:1], output.row_index);
			for vertex: int = 0; vertex < int(hull.point_count); vertex += 1
			{
				point: physics.Vector3 = math.vector3_add(row.cell.root_center, simulation.convex_hull_get_point(hull, vertex));
				coordinates: [3]f64 = mesh_cut.path_coordinates(&f.frame, {point.x, point.y, point.z});
				progress: f64 = coordinates.x/coordinates.z;
				sector: int;
				for sector+2 < len(f.frame.points) && progress > f.frame.points[sector+1].u
				{
					sector += 1;
				}
				slope, intercept: f64 = mesh_cut.path_coefficients(&f.frame, sector);
				if abs(coordinates.y-slope*coordinates.x-intercept*coordinates.z) > 2e-5
				{
					continue;
				}
				matches: int;
				for other in f.partition.outputs.memory[:f.partition.output_count]
				{
					if other.side != output.side
					{
						matches += slice_convex_test_contains(&f, other, point);
					}
				}
				testing.expect(t, matches > 0);
				paired += 1;
			}
		}
		testing.expect(t, paired >= 8);

		for x in ([5]f32{-0.9, -0.45, 0.1, 0.55, 0.9})
		{
			for y in ([4]f32{-0.8, -0.3, 0.2, 0.88})
			{
				for z in ([3]f32{-0.7, 0.23, 0.81})
				{
					point: physics.Vector3 = {x, y, z};
					expected: mesh_cut.Side = slice_convex_test_side(&f.frame, point);
					count: int;
					for output in f.partition.outputs.memory[:f.partition.output_count]
					{
						if slice_convex_test_contains(&f, output, point) != 0
						{
							count += 1;
							testing.expect_value(t, output.side, expected);
						}
					}
					testing.expect_value(t, count, 1);
				}
			}
		}
		if rays_count == 3
		{
			side: mesh_cut.Side = slice_convex_test_side(&f.frame, {0, 0.95, 0});
			group: ^Slice_Convex_Test_Group = &f.groups[int(side)];
			for x, expected in ([3]f32{-0.9, 0, 0.9})
			{
				hit: physics.Shape_Ray_Hit;
				status: physics.Status;
				hit, status = physics.shape_ray(&f.world, group.shape,
					physics.pose(group.properties.center), physics.ray({x, 0.5, -3}, {0, 0, 1}, 6));
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, hit.state, simulation.Reference_State.Missing if expected == 1 else simulation.Reference_State.Present);
			}
		}
	}
	// a whole source subtree stays its exact ancestor despite slab classification
	restored: Slice_Convex_Test_Fixture;
	defer slice_convex_test_destroy(&restored);
	rays: [3][3]f32 = {{-2, 0, 10}, {0, 0.75, 10}, {2, 0, 10}};
	if !testing.expect_value(t, slice_convex_test_create(&restored, rays[:], 2), physics.Status.Ok)
	{
		return;
	}
	ancestors: int;
	volume: f64;
	for output in restored.partition.outputs.memory[:restored.partition.output_count]
	{
		row: ^slice_lab.Convex_Partition_Row = &restored.partition.rows.memory[output.row_index];
		volume += row.cell.volume;
		if row.source_index == 1
		{
			ancestors += 1;
			testing.expect_value(t, slice_lab.convex_partition_hull(&restored.partition,
				restored.partition.sources.memory[:2], output.row_index), &restored.source.hull);
		}
	}
	testing.expect_value(t, ancestors, 1);
	testing.expect(t, abs(volume-16) < 2e-5);
	slice_convex_test_visual_match(t);


}

@(test)
visual_convex_slice_internal_boundaries_preserve_contacts :: proc(t: ^testing.T)
{
	f: Slice_Convex_Test_Fixture;
	defer slice_convex_test_destroy(&f);
	rays: [3][3]f32 = {{-2, 0, 10}, {0, 0.75, 10}, {2, 0, 10}};
	if !testing.expect_value(t, slice_convex_test_create(&f, rays[:]), physics.Status.Ok)
	{
		return;
	}
	side: mesh_cut.Side = slice_convex_test_side(&f.frame, {0, 0.95, 0});
	group: ^Slice_Convex_Test_Group = &f.groups[int(side)];
	floor: physics.Static_Handle;
	status: physics.Status;
	floor, status = physics.static_add(&f.world, physics.static_body(group.shape,
		physics.pose(group.properties.center)), .None);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	probe_shape: physics.Shape_Handle;
	probe_shape, status = physics.shape_add(&f.world, physics.sphere(0.15));
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.sphere(0.15), 1);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	probe: physics.Body_Handle;
	probe, status = physics.body_add(&f.world, physics.body_dynamic(probe_shape, inertia,
		physics.pose({-0.8, 1.15, 0}), {linear={1, 0, 0}}, physics.body_activity(-1, 255)));
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	crossed: int;
	contact_steps: int;
	for step: int = 0; step < 150; step += 1
	{
		if !testing.expect_value(t, physics.world_step(&f.world, 1.0/60), physics.Status.Ok)
		{
			return;
		}
		body: physics.Body_State;
		body, status = physics.body_get(&f.world, probe);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		testing.expect(t, abs(body.pose.position.y-1.15) < 0.03);
		testing.expect(t, abs(body.velocity.linear.y) < 0.3);
		energy: f64 = 0.5*f64(math.vector3_length_squared(body.velocity.linear))+
			0.2*0.15*0.15*f64(math.vector3_length_squared(body.velocity.angular))+
			9.81*f64(body.pose.position.y-1.15);
		testing.expect(t, energy <= 0.56);
		constraints: [8]physics.Constraint_Info;
		written, total: int;
		written, total, status = physics.constraint_enumerate(&f.world, constraints[:]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		testing.expect(t, total <= len(constraints));
		for constraint in constraints[:written]
		{
			contacts: physics.Solver_Contact_Data;
			contacts, status = physics.solver_contact_data(&f.world, constraint.handle);
			if status == .Not_Found
			{
				continue;
			}
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			contact_steps += 1;
			for contact in contacts.contacts[:contacts.contact_count]
			{
				if contact.normal_impulse > 0
				{
					testing.expect(t, abs(contact.normal.y) > 0.98);
				}
				else if abs(contact.normal.y) <= 0.98
				{
					testing.expect(t, contact.depth < 0);
					testing.expect_value(t, contact.normal_impulse, f32(0));
				}
				testing.expect(t, contact.depth >= -0.05 && contact.depth <= 0.03);
			}
		}
		if body.pose.position.x > 0.65
		{
			crossed = 1;
			break;
		}
	}
	testing.expect_value(t, crossed, 1);
	testing.expect(t, contact_steps > 20);
	hit: physics.Shape_Ray_Hit;
	hit, status = physics.shape_ray(&f.world, group.shape, physics.pose(group.properties.center),
		physics.ray({0, 0.5, -3}, {0, 0, 1}, 6));
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, hit.state, simulation.Reference_State.Missing);
}

// consume the same one-target queue publication as case_step without advancing
// physics between the captured parent snapshot and the tested cut transaction
slice_convex_test_cut :: proc(owner: ^slice_lab.Case, target: int,
	origin: physics.Vector3, rays: []physics.Vector3, budget: u64 = max(u64)) -> physics.Status
{
	status: physics.Status = slice_lab.case_request_path(owner, target, origin, rays, budget);
	if status != .Ok
	{
		return status;
	}
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, target);
	next: int = node.pending_next;
	status = slice_lab.case_cut_next(owner);
	if status == .Ok
	{
		owner.pending_node, node.pending_next = next, -1;
		owner.pending_head += 1;
		if owner.pending_head == owner.pending_count
		{
			owner.path.scratch_byte_limit = 0;
		}
	}
	return status;
}

slice_convex_test_tensor :: proc "contextless" (inverse: physics.Symmetric3x3) -> [3][3]f64
{
	a, b, c, d, e, f: f64 = f64(inverse.xx), f64(inverse.yx), f64(inverse.yy),
		f64(inverse.zx), f64(inverse.zy), f64(inverse.zz);
	determinant: f64 = a*(c*f-e*e)-b*(b*f-d*e)+d*(b*e-c*d);
	return {{(c*f-e*e)/determinant, (d*e-b*f)/determinant, (b*e-c*d)/determinant},
		{(d*e-b*f)/determinant, (a*f-d*d)/determinant, (b*d-a*e)/determinant},
		{(b*e-c*d)/determinant, (b*d-a*e)/determinant, (a*c-b*b)/determinant}};
}

slice_convex_test_recut_history :: proc(t: ^testing.T, workers: int)
{
	owner: slice_lab.Case;
	defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.case_create(&owner, workers, .Convex_Compound), physics.Status.Ok)
	{
		return;
	}
	target: int = 4;
	for cut: int = 0; cut < 3; cut += 1
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
		parent_offset: physics.Vector3 = node.root_offset;
		pose: physics.Rigid_Pose = {position={10+f32(cut)*5, 12, -3},
			orientation=math.quaternion_from_axis_angle(math.vector3_normalize({1, 2, 3}), 0.27+f32(cut)*0.31)};
		velocity: physics.Body_Velocity = {linear={0.8, -0.2, 0.3}, angular={0.3, -0.15, 0.2}};
		if !testing.expect_value(t, physics.body_set_pose(&owner.world, node.body, pose), physics.Status.Ok) ||
			!testing.expect_value(t, physics.body_set_velocity(&owner.world, node.body, velocity), physics.Status.Ok)
		{
			return;
		}
		parent: physics.Body_State;
		status: physics.Status;
		parent, status = physics.body_get(&owner.world, node.body);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		straight: [2]physics.Vector3 = {{-1.5, 0, 20}, {1.5, 0, 20}};
		curve: [3]physics.Vector3 = {{-1.5, 0.15, 20}, {0, 0.45, 20}, {1.5, 0.15, 20}};
		vertical: [2]physics.Vector3 = {{0, -1.5, 20}, {0, 1.5, 20}};
		rays: []physics.Vector3 = straight[:] if cut == 0 else curve[:] if cut == 1 else vertical[:];
		before: int = owner.cut_count;
		status = slice_convex_test_cut(&owner, target, {0, 0, -20}, rays);
		if !testing.expect_value(t, status, physics.Status.Ok) ||
			!testing.expect_value(t, owner.cut_count, before+1)
		{
			fmt.printfln("CONVEX_RECUT_FAILURE workers=%d cut=%d target=%d operation=%q status=%v", workers, cut, target, owner.operation, status);
			return;
		}
		visual_slice_expect_child_colliders(t, &owner);
		mass: f64;
		weighted: [3]f64;
		tensor: [3][3]f64;
		for child, side in owner.latest_cut_children
		{
			published: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, child);
			body: physics.Body_State;
			body, status = physics.body_get(&owner.world, published.body);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, published.parent, target);
			testing.expect_value(t, published.root, 4);
			testing.expect_value(t, published.depth, u32(cut+1));
			testing.expect_value(t, body.pose.orientation, parent.pose.orientation);
			info: physics.Shape_Info;
			info, status = physics.shape_inspect(&owner.world, body.collidable.shape);
			testing.expect_value(t, status, physics.Status.Ok);
			if cut == 0
			{
				testing.expect_value(t, published.geometry, slice_lab.Node_Geometry.Hull);
				testing.expect_value(t, info.type_id, physics.SHAPE_TYPE_CONVEX_HULL);
			}
			else
			{
				testing.expect_value(t, published.geometry, slice_lab.Node_Geometry.Convex_Compound);
				testing.expect_value(t, info.type_id,
					physics.SHAPE_TYPE_CONVEX_HULL if published.cell_count == 1 else physics.SHAPE_TYPE_BIG_COMPOUND);
				testing.expect_value(t, published.cell_count, published.leaf_count);
				for &cell in published.cells.memory[:published.cell_count]
				{
					testing.expect_value(t, cooking.cooked_hull_validate(&cell.cooked), physics.Status.Ok);
				}
			}
			delta: physics.Vector3 = math.quaternion_transform(math.vector3_subtract(published.root_offset, parent_offset), parent.pose.orientation);
			testing.expect(t, math.vector3_length(math.vector3_subtract(body.pose.position,
				math.vector3_add(parent.pose.position, delta))) < 2e-5);
			if cut > 0
			{
				sign: f32 = 1 if side == 0 else -1;
				normal: physics.Vector3 = math.quaternion_transform(owner.request.normal, parent.pose.orientation);
				tangent: physics.Vector3 = math.quaternion_transform(owner.request.tangent, parent.pose.orientation);
				expected_linear: physics.Vector3 = math.vector3_add(math.vector3_add(parent.velocity.linear,
					math.vector3_cross(parent.velocity.angular, delta)), math.vector3_scale(normal, sign*0.35));
				expected_angular: physics.Vector3 = math.vector3_add(parent.velocity.angular, math.vector3_scale(tangent, sign*0.45));
				testing.expect(t, math.vector3_length(math.vector3_subtract(body.velocity.linear, expected_linear)) < 2e-5);
				testing.expect(t, math.vector3_length(math.vector3_subtract(body.velocity.angular, expected_angular)) < 2e-5);
			}
			m: f64 = 1/f64(body.local_inertia.inverse_mass);
			mass += m;
			d: [3]f64 = {f64(published.root_offset.x)-f64(parent_offset.x),
				f64(published.root_offset.y)-f64(parent_offset.y), f64(published.root_offset.z)-f64(parent_offset.z)};
			weighted += d*m;
			child_tensor: [3][3]f64 = slice_convex_test_tensor(body.local_inertia.inverse_inertia_tensor);
			length_squared: f64 = d.x*d.x+d.y*d.y+d.z*d.z;
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column < 3; column += 1
				{
					tensor[row][column] += child_tensor[row][column]+m*((length_squared if row == column else 0)-d[row]*d[column]);
				}
			}
		}
		parent_mass: f64 = 1/f64(parent.local_inertia.inverse_mass);
		testing.expect(t, abs(mass-parent_mass) < 2e-5*parent_mass);
		testing.expect(t, abs(weighted.x)+abs(weighted.y)+abs(weighted.z) < 2e-5*parent_mass);
		parent_tensor: [3][3]f64 = slice_convex_test_tensor(parent.local_inertia.inverse_inertia_tensor);
		for row: int = 0; row < 3; row += 1
		{
			for column: int = 0; column < 3; column += 1
			{
				testing.expect(t, abs(tensor[row][column]-parent_tensor[row][column]) <= 2e-4*parent_tensor[row][row]);
			}
		}
		testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
		for root: int = 0; root < slice_lab.ROOT_COUNT; root += 1
		{
			if root != 4
			{
				testing.expect_value(t, owner.root_nodes[root].state, slice_lab.Node_State.Live);
			}
		}
		target = owner.latest_cut_children[0];
		status = slice_lab.case_step(&owner);
		visual_slice_expect_child_colliders(t, &owner);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
	}
	testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	testing.expect_value(t, slice_lab.case_create(&owner, workers, .Convex_Compound), physics.Status.Ok);
	testing.expect_value(t, owner.cut_count, 0);
	testing.expect_value(t, owner.body_count, slice_lab.ROOT_COUNT+1);
}

@(test)
visual_convex_slice_recut_preserves_mass_and_motion :: proc(t: ^testing.T)
{
	for workers in ([2]int{1, 4})
	{
		slice_convex_test_recut_history(t, workers);
	}
}

Slice_Convex_Failure_Pool :: enum
{
	Clip,
	Cooking,
	Native,
}

slice_convex_test_failures :: proc(t: ^testing.T, phase: Slice_Convex_Failure_Pool)
{
	sites: int;
	for failure: int = 0; failure <= sites; failure += 1
	{
		owner: slice_lab.Case;
		defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, slice_lab.case_create(&owner, 1, .Convex_Compound), physics.Status.Ok)
		{
			return;
		}
		rays: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {0, 0.35, 20}, {1.5, 0.1, 20}};
		if !testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, rays[:]), physics.Status.Ok)
		{
			return;
		}
		parent: physics.Body_State;
		status: physics.Status;
		parent, status = physics.body_get(&owner.world, owner.root_nodes[4].body);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		probe: Slice_Allocation_Probe;
		switch phase
		{
		case .Clip:
			probe.backing = owner.storage_pool.allocator;
			owner.storage_pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
		case .Cooking:
			probe.backing = owner.source_context.pool.allocator;
			owner.source_context.pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
		case .Native:
			native: ^physics.Simulation;
			native, status = physics.world_borrow_simulation(&owner.world);
			if !testing.expect_value(t, status, physics.Status.Ok)
			{
				return;
			}
			native.bodies.minimum_constraint_capacity_per_body = 4097;
			probe.backing = owner.pool.allocator;
			owner.pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
		}
		probe.fail_at = failure;
		assets: int = owner.source_context.live_assets;
		before_bytes: u64 = memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)+
			memory.buffer_pool_total_allocated_byte_count(&owner.source_context.pool);
		// every preparation attempt clears old diagnostic identities before allocation
		owner.convex.last_rejection = .Root_Center_Not_Representable;
		owner.convex.last_cooking_rejection = .Inverse_Product_Not_Preserved;
		status = slice_lab.case_cut_next(&owner);
		probe.fail_at = 0;
		testing.expect_value(t, owner.convex.last_rejection, slice_lab.Convex_Partition_Rejection_Reason.None);
		testing.expect_value(t, owner.convex.last_cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
		if failure == 0
		{
			sites = probe.requests;
			testing.expect(t, sites > 0);
			if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, owner.cut_count, 1)
			{
				return;
			}
		}
		else
		{
			testing.expect(t, probe.requests >= failure);
			testing.expect(t, status == .Capacity_Missing || status == .Invalid_Description);
			testing.expect_value(t, owner.cut_count, 0);
			testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
			testing.expect_value(t, owner.root_nodes[4].state, slice_lab.Node_State.Live);
			testing.expect_value(t, owner.source_context.live_assets, assets);
			testing.expect_value(t, owner.convex.row_count, 0);
			current: physics.Body_State;
			current, status = physics.body_get(&owner.world, owner.root_nodes[4].body);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, current, parent);
			testing.expect(t, memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)+
				memory.buffer_pool_total_allocated_byte_count(&owner.source_context.pool) >= before_bytes);
		}
		testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	}
	fmt.printfln("CONVEX_FAILURE_SITES phase=%v sites=%d", phase, sites);
}

@(test)
visual_convex_slice_failure_preserves_parent_and_owners :: proc(t: ^testing.T)
{
	slice_convex_test_preserves_cooked_tensor(t);
	slice_convex_test_decline_preserves_parent(t);
	slice_convex_test_exact_root_center_decline(t);
	slice_convex_test_exact_recentered_volume_decline(t);
	for phase in Slice_Convex_Failure_Pool
	{
		slice_convex_test_failures(t, phase);
	}
	exact: u64;
	status: physics.Status;
	exact, status = slice_convex_test_budget(t, max(u64));
	if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect(t, exact > 0)
	{
		return;
	}
	_, status = slice_convex_test_budget(t, exact-1);
	testing.expect_value(t, status, physics.Status.Capacity_Missing);
	_, status = slice_convex_test_budget(t, exact);
	testing.expect_value(t, status, physics.Status.Ok);
	// zero request budget rejects new scratch before publishing any request
	owner: slice_lab.Case;
	defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.case_create(&owner, 1, .Convex_Compound), physics.Status.Ok)
	{
		return;
	}
	rays: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {0, 0.35, 20}, {1.5, 0.1, 20}};
	before: u64 = memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)+
		memory.buffer_pool_total_allocated_byte_count(&owner.source_context.pool);
	testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, rays[:], 0), physics.Status.Capacity_Missing);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Empty);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)+
		memory.buffer_pool_total_allocated_byte_count(&owner.source_context.pool), before);
	if !testing.expect_value(t, slice_convex_test_cut(&owner, 4, {0, 0, -20}, rays[:]), physics.Status.Ok) ||
		!testing.expect_value(t, owner.cut_count, 1)
	{
		return;
	}
	// a retained native leaf reference blocks retirement after its body/root prefix
	target: int = owner.latest_cut_children[0];
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
	if !testing.expect(t, node.leaf_count > 1)
	{
		return;
	}
	blocker: physics.Static_Handle;
	blocker, status = physics.static_add(&owner.world,
		physics.static_body(node.native_leaves.memory[node.leaf_count-1], physics.pose({100, 100, 100})), .None);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	straight: [2]physics.Vector3 = {{0, -1.5, 20}, {0, 1.5, 20}};
	if !testing.expect_value(t, slice_lab.case_request_path(&owner, target, {0, 0, -20}, straight[:]), physics.Status.Ok)
	{
		return;
	}
	before_cuts: int = owner.cut_count;
	status = slice_lab.case_cut_next(&owner);
	testing.expect_value(t, status, physics.Status.Shape_In_Use);
	testing.expect_value(t, owner.cut_count, before_cuts);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Retirement_Blocked);
	_, status = physics.body_get(&owner.world, node.body);
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, node.native_leaves.memory[0], physics.shape_handle_invalid());
	testing.expect(t, node.native_leaves.memory[node.leaf_count-1] != physics.shape_handle_invalid());
	testing.expect_value(t, physics.static_remove(&owner.world, blocker), physics.Status.Ok);
	testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	testing.expect_value(t, owner.state, slice_lab.Case_State.Empty);
}

// this captured source and slab produce a valid ordinary tensor whose rounded
// inverse cannot be inverted back to f32 within the unchanged product budget
slice_convex_test_preserves_cooked_tensor :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool, context.allocator, 4096), memory.Memory_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
	points: [12]physics.Vector3 = {
		{-0.11471395, -0.0142814815, -0.40105176}, {-0.108585864, 0.013908207, -0.3847239},
		{-0.11471395, -0.13182658, -0.463526}, {-0.14852442, -0.1709525, -0.47689867},
		{-0.12993625, -0.108994246, -0.13327838}, {-0.1476013, -0.1711764, -0.4772203},
		{0.09173144, -0.061347947, 0.32363623}, {-0.010339148, 0.008136012, 0.59479356},
		{-0.07852811, 0.08097912, -0.34247765}, {0.10589433, 0.11062398, -0.2862352},
		{0.18577693, 0.102874756, 0.15745424}, {0.0039262734, 0.050371833, 0.57593614},
	};
	starts: [8]i32 = {0, 4, 9, 13, 17, 22, 27, 32};
	indices: [36]i32 = {3, 0, 2, 5, 8, 9, 2, 0, 1, 3, 4, 1, 0, 6, 10, 11, 7, 1,
		4, 7, 11, 8, 10, 6, 5, 2, 9, 5, 6, 7, 4, 3, 8, 11, 10, 9};
	hull: simulation.Convex_Hull;
	if !testing.expect_value(t, simulation.convex_hull_create(&hull, raw_data(points[:]), len(points),
		raw_data(starts[:]), len(starts), raw_data(indices[:]), len(indices), &ctx.pool), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, simulation.convex_hull_dispose(&hull, &ctx.pool), physics.Status.Ok);
	workspace: slice_lab.Convex_Partition_Workspace;
	defer testing.expect_value(t, slice_lab.convex_partition_workspace_destroy(&workspace, &pool), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.convex_partition_workspace_reserve(&workspace, &pool, 1, 1, max(u64), &ctx), physics.Status.Ok)
	{
		return;
	}
	mass: f32 = 0.029075328260660172;
	inertia: physics.Body_Inertia;
	status: physics.Status;
	inertia, status = simulation.convex_hull_inertia(&hull, mass);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	tensor: physics.Symmetric3x3;
	tensor, status = slice_lab.convex_cell_tensor(inertia.inverse_inertia_tensor);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	workspace.sources.memory[0] = {hull=&hull, volume=cooking.fracture_recipe_volume(&hull), mass=mass, tensor=tensor};
	n: [3]f64 = {f64(f32(-0.8533841)), f64(f32(-0.31681597)), f64(f32(-0.41424063))};
	offset: f64 = -0.25515986425586146;
	plane_points: [2]mesh_cut.Path_Point = {{-1, 0}, {1, 0}};
	frame: mesh_cut.Path_Frame = {origin=n*(offset/mesh_cut.path_dot(n, n)), v=n, points=plane_points[:]};
	kind: cooking.Convex_Cut_Kind;
	kind, status = slice_lab.convex_partition_prepare(&workspace, workspace.sources.memory[:1], &frame, &ctx, &pool, max(u64), .Plane);
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect_value(t, kind, cooking.Convex_Cut_Kind.Split)
	{
		return;
	}
	expected: physics.Symmetric3x3 = {3.7259997753835705e-8, -2.05485939375194e-9, 4.362686212289191e-8,
		1.5989018109507924e-8, 4.710765999504929e-9, 7.585097883122671e-9};
	captured_inverse: physics.Symmetric3x3 = {3.727277e10, 1.0975382e10, 3.2563924e9,
		-8.538551e10, -2.5157972e10, 1.9574484e11};
	matched: int;
	for output in workspace.outputs.memory[:workspace.output_count]
	{
		if output.side == .Back
		{
			cell: ^slice_lab.Convex_Cell = &workspace.rows.memory[output.row_index].cell;
			testing.expect_value(t, cell.tensor, expected);
			testing.expect_value(t, physics.compound_mass_tensor_validate(cell.tensor), physics.Status.Ok);
			testing.expect_value(t, physics.compound_mass_inverse_validate(cell.tensor, captured_inverse), physics.Status.Ok);
			matched += 1;
		}
	}
	testing.expect_value(t, matched, 1);
	testing.expect_value(t, workspace.last_rejection, slice_lab.Convex_Partition_Rejection_Reason.None);
	testing.expect_value(t, workspace.last_cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, workspace.output_count, 2);
	testing.expect_value(t, ctx.live_assets, 2);
}

// the retained step992 source reaches the root-position admission after cooking
slice_convex_test_exact_root_center_decline :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool, context.allocator, 4096), memory.Memory_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
	points: [4]physics.Vector3 = {
		{0.0012155455, 0.0057763904, 0.005192071}, {0.0040103067, -2.6986003e-05, 0.005192071},
		{-0.005057905, -0.0016839355, -0.04954976}, {-0.0001679454, -0.004065469, 0.03916563},
	};
	starts: [4]i32 = {0, 3, 6, 9};
	indices: [12]i32 = {2, 0, 1, 1, 0, 3, 3, 0, 2, 1, 3, 2};
	hull: simulation.Convex_Hull;
	if !testing.expect_value(t, simulation.convex_hull_create(&hull, raw_data(points[:]), len(points),
		raw_data(starts[:]), len(starts), raw_data(indices[:]), len(indices), &ctx.pool), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, simulation.convex_hull_dispose(&hull, &ctx.pool), physics.Status.Ok);
	workspace: slice_lab.Convex_Partition_Workspace;
	defer testing.expect_value(t, slice_lab.convex_partition_workspace_destroy(&workspace, &pool), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.convex_partition_workspace_reserve(&workspace, &pool, 1, 1, max(u64), &ctx), physics.Status.Ok)
	{
		return;
	}
	mass: f32 = 9.4971079533934244e-7;
	inertia: physics.Body_Inertia;
	status: physics.Status;
	inertia, status = simulation.convex_hull_inertia(&hull, mass);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	tensor: physics.Symmetric3x3;
	tensor, status = slice_lab.convex_cell_tensor(inertia.inverse_inertia_tensor);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	root: physics.Vector3 = {0.7146348, 0.4418916, -0.005192071};
	placement: cooking.Fracture_Recipe_Status;
	_, placement = cooking.fracture_child_pose(&hull, physics.pose(root), {0.00024959538, 7.670591e-05, 0.0027646348});
	testing.expect_value(t, placement, cooking.Fracture_Recipe_Status.Geometry_Rejected);
	workspace.sources.memory[0] = {hull=&hull, root_center=root, volume=6.484086680154952e-7, mass=mass, tensor=tensor};
	n: [3]f64 = {f64(f32(-0.8066506)), f64(f32(0.49888614)), f64(f32(0.31702116))};
	offset: f64 = -0.005322520013050003;
	plane_points: [2]mesh_cut.Path_Point = {{-1, 0}, {1, 0}};
	root64: [3]f64 = {f64(root.x), f64(root.y), f64(root.z)};
	frame: mesh_cut.Path_Frame = {origin=root64+n*(offset/mesh_cut.path_dot(n, n)), v=n, points=plane_points[:]};
	assets: int = ctx.live_assets;
	kind: cooking.Convex_Cut_Kind;
	kind, status = slice_lab.convex_partition_prepare(&workspace, workspace.sources.memory[:1], &frame, &ctx, &pool, max(u64), .Plane);
	testing.expect_value(t, kind, cooking.Convex_Cut_Kind.Split);
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, workspace.last_rejection, slice_lab.Convex_Partition_Rejection_Reason.Root_Center_Not_Representable);
	testing.expect_value(t, workspace.last_cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, workspace.last_clip_status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, workspace.row_count, 0);
	testing.expect_value(t, workspace.output_count, 0);
	testing.expect_value(t, ctx.live_assets, assets);
	// pure-producer argument rejection clears both identities before reserve
	workspace.last_cooking_rejection = .Recentered_Volume_Not_Preserved;
	kind, status = slice_lab.convex_partition_prepare(&workspace, nil, &frame, &ctx, &pool, max(u64), .Plane);
	testing.expect_value(t, kind, cooking.Convex_Cut_Kind.Unspecified);
	testing.expect_value(t, status, physics.Status.Invalid_Argument);
	testing.expect_value(t, workspace.last_rejection, slice_lab.Convex_Partition_Rejection_Reason.None);
	testing.expect_value(t, workspace.last_cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, ctx.live_assets, assets);
}

// the retained step1965 source rejects actual narrowing loss after a valid clip
slice_convex_test_exact_recentered_volume_decline :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool, context.allocator, 4096), memory.Memory_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, memory.buffer_pool_dispose(&pool), memory.Memory_Status.Ok);
	points: [18]physics.Vector3 = {
		{-0.116331205, -0.019415364, -0.18623884}, {-0.11172943, -0.00032016402, -0.16994928},
		{-0.0984416, 0.059831858, -0.19943134}, {-0.097405255, 0.063227504, -0.18195619},
		{-0.11653231, -0.0788447, -0.18609054}, {-0.035175208, -0.062434345, -0.24608643},
		{-0.00042774156, 0.10166987, 0.08507156}, {-0.08426471, 0.055348698, -0.20988594},
		{-0.029284034, -0.06130241, -0.24737974}, {-0.035175208, -0.051015083, -0.24608643},
		{0.034665234, -0.051772464, -0.11214478}, {-0.046738315, 0.06680537, -0.123305276},
		{-0.03830868, -0.04187081, 0.09503029}, {-0.04088411, -0.06964534, 0.086164534},
		{0.03344129, 0.10978036, 0.1830556}, {0.17219824, 0.033884823, 0.25895455},
		{0.09739164, -0.04550565, 0.18729448}, {0.16496864, 0.043101713, 0.25634474},
	};
	starts: [11]i32 = {0, 3, 9, 13, 18, 21, 26, 31, 37, 41, 48};
	indices: [54]i32 = {5, 9, 8, 5, 4, 0, 2, 7, 9, 2, 0, 1, 3, 0, 4, 13, 12, 1,
		16, 10, 15, 1, 12, 14, 6, 3, 3, 6, 11, 7, 2, 10, 16, 13, 4, 5, 8, 14,
		17, 11, 6, 9, 7, 11, 17, 15, 10, 8, 17, 14, 12, 13, 16, 15};
	hull: simulation.Convex_Hull;
	if !testing.expect_value(t, simulation.convex_hull_create(&hull, raw_data(points[:]), len(points),
		raw_data(starts[:]), len(starts), raw_data(indices[:]), len(indices), &ctx.pool), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, simulation.convex_hull_dispose(&hull, &ctx.pool), physics.Status.Ok);
	workspace: slice_lab.Convex_Partition_Workspace;
	defer testing.expect_value(t, slice_lab.convex_partition_workspace_destroy(&workspace, &pool), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.convex_partition_workspace_reserve(&workspace, &pool, 1, 1, max(u64), &ctx), physics.Status.Ok)
	{
		return;
	}
	mass: f32 = 0.0075855040922760963;
	inertia: physics.Body_Inertia;
	status: physics.Status;
	inertia, status = simulation.convex_hull_inertia(&hull, mass);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	tensor: physics.Symmetric3x3;
	tensor, status = slice_lab.convex_cell_tensor(inertia.inverse_inertia_tensor);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	root: physics.Vector3 = {-0.2859707, -0.05488421, -0.6095937};
	workspace.sources.memory[0] = {hull=&hull, root_center=root, volume=0.0051789511442045695, mass=mass, tensor=tensor};
	source: slice_lab.Convex_Partition_Source = workspace.sources.memory[0];
	n: [3]f64 = {f64(f32(-1.3345)), f64(f32(0.09056919)), f64(f32(0.4738105))};
	offset: f64 = -0.10387828020322853;
	plane_points: [2]mesh_cut.Path_Point = {{-1, 0}, {1, 0}};
	root64: [3]f64 = {f64(root.x), f64(root.y), f64(root.z)};
	frame: mesh_cut.Path_Frame = {origin=root64+n*(offset/mesh_cut.path_dot(n, n)), v=n, points=plane_points[:]};
	assets: int = ctx.live_assets;
	kind: cooking.Convex_Cut_Kind;
	kind, status = slice_lab.convex_partition_prepare(&workspace, workspace.sources.memory[:1], &frame, &ctx, &pool, max(u64), .Plane);
	testing.expect_value(t, kind, cooking.Convex_Cut_Kind.Split);
	testing.expect_value(t, status, physics.Status.Not_Found);
	testing.expect_value(t, workspace.last_rejection, slice_lab.Convex_Partition_Rejection_Reason.None);
	testing.expect_value(t, workspace.last_cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.Recentered_Volume_Not_Preserved);
	testing.expect_value(t, workspace.last_clip_status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, workspace.row_count, 0);
	testing.expect_value(t, workspace.output_count, 0);
	testing.expect_value(t, ctx.live_assets, assets);
	testing.expect_value(t, workspace.sources.memory[0], source);
	for point, index in points
	{
		testing.expect_value(t, simulation.convex_hull_get_point(&hull, index), point);
	}
	for start, index in starts
	{
		testing.expect_value(t, hull.face_start_indices.memory[index], start);
	}
	for vertex, index in indices
	{
		testing.expect_value(t, hull.face_vertex_indices.memory[index], vertex);
	}
}

// a symmetric box yields an exactly centered slab before the narrowing check
slice_convex_test_replace_root_with_box :: proc(t: ^testing.T, owner: ^slice_lab.Case, root: int) -> physics.Status
{
	points: [8]physics.Vector3;
	for point, index in MESH_SLICE_BOX_POINTS
	{
		points[index] = {point.x, point.y, point.z};
	}
	box: cooking.Cooked_Hull;
	status: physics.Status;
	box, status = cooking.cook_hull(&owner.source_context, points[:]);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	defer if box.state == .Ready
	{
		testing.expect_value(t, cooking.cooked_hull_destroy(&box), physics.Status.Ok);
	}
	inertia: physics.Body_Inertia;
	inertia, status = simulation.convex_hull_inertia(&box.hull, slice_lab.ROOT_MASS);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	node: ^slice_lab.Fracture_Node = &owner.root_nodes[root];
	if !testing.expect_value(t, destruction.session_unregister(&owner.session, node.token), destruction.Session_Status.Ok)
	{
		return .Invalid_Description;
	}
	shape: physics.Shape_Handle;
	shape, status = physics.shape_import_convex_hull(&owner.world, &box.hull);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	status = physics.body_set_shape(&owner.world, node.body, shape);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		testing.expect_value(t, physics.shape_remove(&owner.world, shape), physics.Status.Ok);
		return status;
	}
	old: physics.Shape_Handle = owner.original_shapes[root];
	owner.original_shapes[root] = shape;
	if !testing.expect_value(t, physics.shape_remove(&owner.world, old), physics.Status.Ok) ||
		!testing.expect_value(t, cooking.cooked_hull_destroy(&owner.roots[root]), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_inertia(&owner.world, node.body, inertia), physics.Status.Ok)
	{
		return .Invalid_Description;
	}
	owner.roots[root], box = box, {};
	registration: destruction.Session_Status;
	node.token, registration = destruction.session_register(&owner.session, {geometry=&owner.roots[root],
		body=node.body, ownership=.Borrowed, material=physics.material_default(), application=u64(root)});
	if !testing.expect_value(t, registration, destruction.Session_Status.Ok)
	{
		return .Invalid_Description;
	}
	geometry: destruction.Session_Geometry;
	geometry, _ = destruction.session_geometry(&owner.session, node.token);
	node.source, node.face_kinds, node.mass, node.root_offset = geometry.hull, geometry.faces, geometry.mass, owner.roots[root].center;
	return .Ok;
}

// cooking COM and accumulated root placement each decline a complete target
// both scenarios retain the original visual/native frame and snapshot lifecycle
slice_convex_test_decline_preserves_parent :: proc(t: ^testing.T)
{
	reasons: [2]slice_lab.Convex_Partition_Rejection_Reason = {.None, .Root_Center_Not_Representable};
	cooking_reasons: [2]cooking.Cooked_Cut_Rejection_Reason = {.Center_Not_Representable, .None};
	for expected_reason, scenario in reasons
	{
		owner: slice_lab.Case;
		defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, slice_lab.case_create(&owner, 1, .Convex_Compound), physics.Status.Ok)
		{
			return;
		}
		half_width: f32 = (1.0/4096+1.0/16_777_216)/2;
		target: int;
		if expected_reason == .None
		{
			straight: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {1.2, 0.1, 20}, {1.5, 0.1, 20}};
			if !testing.expect_value(t, slice_convex_test_cut(&owner, 3, {0, 0, -20}, straight[:]), physics.Status.Ok) ||
				!testing.expect_value(t, owner.cut_count, 1)
			{
				return;
			}
			target = owner.latest_cut_children[0];
		}
		else
		{
			if slice_convex_test_replace_root_with_box(t, &owner, 3) != .Ok
			{
				return;
			}
			// the outlying middle ray avoids splitting the box at an internal slab
			vertical: [3]physics.Vector3 = {{0, -1.5, 20}, {0, 1.2, 20}, {0, 1.5, 20}};
			if !testing.expect_value(t, slice_convex_test_cut(&owner, 3, {0.25-half_width, 0, -20}, vertical[:]), physics.Status.Ok) ||
				!testing.expect_value(t, owner.cut_count, 1)
			{
				return;
			}
			target = owner.latest_cut_children[0];
			other: int = owner.latest_cut_children[1];
			if slice_lab.case_node(&owner, other).root_offset.x > slice_lab.case_node(&owner, target).root_offset.x
			{
				target = other;
			}
			vertical_pair: [2]physics.Vector3 = {{0, -1.5, 20}, {0, 1.5, 20}};
			if !testing.expect_value(t, slice_convex_test_cut(&owner, target, {0.25+half_width, 0, -20}, vertical_pair[:]), physics.Status.Ok) ||
				!testing.expect_value(t, owner.cut_count, 2)
			{
				return;
			}
			target = owner.latest_cut_children[0];
			other = owner.latest_cut_children[1];
			if abs(slice_lab.case_node(&owner, other).root_offset.x-0.25) < abs(slice_lab.case_node(&owner, target).root_offset.x-0.25)
			{
				target = other;
			}
		}
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
		if !testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Convex_Compound) ||
			!testing.expect_value(t, node.cell_count, 1) ||
			!testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok)
		{
			return;
		}
		parent: physics.Body_State;
		status: physics.Status;
		parent, status = physics.body_get(&owner.world, node.body);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		cell_before: slice_lab.Convex_Cell = node.cells.memory[0];
		hull: ^simulation.Convex_Hull = &node.cells.memory[0].cooked.hull;
		points: []physics.Vector3 = make([]physics.Vector3, hull.point_count);
		starts: []i32 = make([]i32, hull.face_start_indices.length);
		indices: []i32 = make([]i32, hull.face_vertex_indices.length);
		defer delete(points);
		defer delete(starts);
		defer delete(indices);
		for value, index in hull.face_start_indices.memory[:hull.face_start_indices.length]
		{
			starts[index] = value;
		}
		for value, index in hull.face_vertex_indices.memory[:hull.face_vertex_indices.length]
		{
			indices[index] = value;
		}
		normal: physics.Vector3 = math.vector3_normalize({1, 2, 3});
		forward: physics.Vector3 = math.vector3_normalize(math.vector3_cross(normal, {0, 1, 0}));
		support: physics.Vector3 = simulation.convex_hull_get_point(hull, 0);
		lower, upper: physics.Vector3 = support, support;
		for index: int = 0; index < int(hull.point_count); index += 1
		{
			point: physics.Vector3 = simulation.convex_hull_get_point(hull, index);
			points[index] = point;
			lower = {min(lower.x, point.x), min(lower.y, point.y), min(lower.z, point.z)};
			upper = {max(upper.x, point.x), max(upper.y, point.y), max(upper.z, point.z)};
			if math.vector3_dot(normal, point) > math.vector3_dot(normal, support)
			{
				support = point;
			}
		}
		width: f32 = max(upper.x-lower.x, upper.y-lower.y, upper.z-lower.z);
		origin: physics.Vector3;
		rays: [3]physics.Vector3;
		ray_count: int;
		expected_operation: string;
		if expected_reason == .None
		{
			origin = math.vector3_subtract(math.vector3_add(cell_before.root_center, support),
				math.vector3_add(math.vector3_scale(normal, width*1e-4), math.vector3_scale(forward, 20)));
			rays = {math.vector3_subtract(math.vector3_scale(forward, 20), math.vector3_scale(normal, 2)),
				math.vector3_scale(forward, 20), math.vector3_add(math.vector3_scale(forward, 20), math.vector3_scale(normal, 2))};
			ray_count = 3;
			expected_operation = "convex cooking representation decline";
		}
		else
		{
			if !testing.expect_value(t, node.root_offset.x, f32(0.25)) ||
				!testing.expect_value(t, cell_before.root_center.x, f32(0.25)) ||
				!testing.expect_value(t, lower.x, -half_width) ||
				!testing.expect_value(t, upper.x, half_width) ||
				!testing.expect(t, len(node.visual.vertices) > 0)
			{
				return;
			}
			// visible vertices keep the same source-root slab as the native box
			visual_lower, visual_upper: f32 = node.visual.vertices[0].position.x,
				node.visual.vertices[0].position.x;
			for vertex in node.visual.vertices
			{
				x: f32 = vertex.position.x;
				visual_lower, visual_upper = min(visual_lower, x), max(visual_upper, x);
			}
			visual_limit: f64 = 32*f64(core_math.F32_EPSILON)*f64(width);
			testing.expect(t, abs(f64(visual_lower)-f64(0.25-half_width)) <= visual_limit);
			testing.expect(t, abs(f64(visual_upper)-f64(0.25+half_width)) <= visual_limit);
			origin = {0.25, 0, -20};
			rays = {{0, -1.5, 20}, {0, 1.5, 20}, {}};
			ray_count = 2;
			expected_operation = "convex root center not representable decline";
		}
		visual: mesh_cut.Mesh = node.visual;
		vertices: []mesh_cut.Vertex = make([]mesh_cut.Vertex, len(visual.vertices));
		exterior: []u32 = make([]u32, len(visual.exterior));
		interior: []u32 = make([]u32, len(visual.interior));
		parts: []u8 = make([]u8, len(visual.parts));
		defer delete(vertices);
		defer delete(exterior);
		defer delete(interior);
		defer delete(parts);
		for value, index in visual.vertices
		{
			vertices[index] = value;
		}
		for value, index in visual.exterior
		{
			exterior[index] = value;
		}
		for value, index in visual.interior
		{
			interior[index] = value;
		}
		for part, index in visual.parts
		{
			parts[index] = u8(part);
		}
		native: ^physics.Simulation;
		native, status = physics.world_borrow_simulation(&owner.world);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(native);
		active: [simulation.MAXIMUM_SHAPE_TYPE_COUNT]int;
		references: [simulation.MAXIMUM_SHAPE_TYPE_COUNT][]i32;
		defer for reference in references
		{
			delete(reference);
		}
		for &batch, index in registry.batches[:registry.registered_type_count]
		{
			active[index] = batch.active_count;
			references[index] = make([]i32, batch.slot_count);
			for value, slot in batch.references.memory[:batch.slot_count]
			{
				references[index][slot] = value;
			}
		}
		before: slice_lab.Fracture_Node = node^;
		assets: int = owner.source_context.live_assets;
		counts: [6]int = {owner.node_count, owner.cut_count, int(owner.topology_revision), owner.body_count,
			owner.convex_body_count, owner.latest_cut_parent};
		children: [2]int = owner.latest_cut_children;
		if !testing.expect_value(t, slice_convex_test_cut(&owner, target, origin, rays[:ray_count]), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.convex.last_rejection, expected_reason);
		testing.expect_value(t, owner.convex.last_cooking_rejection, cooking_reasons[scenario]);
		testing.expect_value(t, owner.operation, expected_operation);
		testing.expect_value(t, node.state, before.state);
		testing.expect_value(t, node.body, before.body);
		testing.expect_value(t, node.shape, before.shape);
		testing.expect_value(t, node.root_offset, before.root_offset);
		testing.expect_value(t, node.mass, before.mass);
		testing.expect_value(t, node.cell_count, before.cell_count);
		testing.expect_value(t, node.leaf_count, before.leaf_count);
		testing.expect_value(t, node.native_leaves.memory[0], before.native_leaves.memory[0]);
		testing.expect_value(t, node.cells.memory[0].root_center, cell_before.root_center);
		testing.expect_value(t, node.cells.memory[0].mass, cell_before.mass);
		testing.expect_value(t, node.cells.memory[0].volume, cell_before.volume);
		testing.expect_value(t, node.cells.memory[0].tensor, cell_before.tensor);
		testing.expect_value(t, node.cells.memory[0].cooked.center, cell_before.cooked.center);
		testing.expect_value(t, node.cells.memory[0].cooked.owner, cell_before.cooked.owner);
		testing.expect_value(t, node.cells.memory[0].cooked.state, cell_before.cooked.state);
		testing.expect_value(t, node.cells.memory[0].cooked.hull.points.memory, cell_before.cooked.hull.points.memory);
		for point, index in points[:hull.point_count]
		{
			testing.expect_value(t, simulation.convex_hull_get_point(hull, index), point);
		}
		for value, index in starts[:hull.face_start_indices.length]
		{
			testing.expect_value(t, hull.face_start_indices.memory[index], value);
		}
		for value, index in indices[:hull.face_vertex_indices.length]
		{
			testing.expect_value(t, hull.face_vertex_indices.memory[index], value);
		}
		current: physics.Body_State;
		current, status = physics.body_get(&owner.world, node.body);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, current, parent);
		testing.expect_value(t, owner.source_context.live_assets, assets);
		testing.expect_value(t, [6]int{owner.node_count, owner.cut_count, int(owner.topology_revision), owner.body_count,
			owner.convex_body_count, owner.latest_cut_parent}, counts);
		testing.expect_value(t, owner.latest_cut_children, children);
		testing.expect_value(t, raw_data(node.visual.vertices), raw_data(visual.vertices));
		testing.expect_value(t, node.visual.ownership, visual.ownership);
		for vertex, index in vertices
		{
			testing.expect_value(t, node.visual.vertices[index], vertex);
		}
		for value, index in exterior
		{
			testing.expect_value(t, node.visual.exterior[index], value);
		}
		for value, index in interior
		{
			testing.expect_value(t, node.visual.interior[index], value);
		}
		for value, index in parts
		{
			testing.expect_value(t, u8(node.visual.parts[index]), value);
		}
		for &batch, index in registry.batches[:registry.registered_type_count]
		{
			testing.expect_value(t, batch.active_count, active[index]);
			testing.expect_value(t, batch.slot_count, len(references[index]));
			for value, slot in references[index]
			{
				testing.expect_value(t, batch.references.memory[slot], value);
			}
		}
		testing.expect_value(t, owner.convex.row_count, 0);
		testing.expect_value(t, owner.convex.output_count, 0);
		testing.expect_value(t, owner.convex.op_count, 0);
		testing.expect_value(t, owner.convex_publication.cell_count, [2]int{});
		testing.expect_value(t, owner.convex_publication.leaf_count, [2]int{});
		testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Empty);
		testing.expect_value(t, owner.path.ray_count, 0);
		testing.expect_value(t, owner.path.scratch_byte_limit, u64(0));
		testing.expect_value(t, owner.path.added, 0);
		testing.expect_value(t, owner.pending_head, owner.pending_count);
		testing.expect_value(t, owner.pending_node, -1);
		testing.expect_value(t, node.pending_next, -1);
		for side: int = 0; side < 2; side += 1
		{
			testing.expect_value(t, owner.path.shapes[side], physics.shape_handle_invalid());
			testing.expect_value(t, owner.path.bodies[side], physics.body_handle_invalid());
			testing.expect_value(t, owner.pending_visual[side].ownership, mesh_cut.Ownership.Empty);
		}
		testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
		// this miss returns before the pure partition producer and must clear the
		// previous target's reason while consuming its own pending request
		behind: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {0, 0.1, 20}, {1.5, 0.1, 20}};
		behind_origin: physics.Vector3 = {0, 0, 20};
		if expected_reason == .Root_Center_Not_Representable
		{
			behind_origin.x = 0.25;
		}
		if !testing.expect_value(t, slice_convex_test_cut(&owner, target, behind_origin, behind[:]), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.operation, "convex endpoint target miss");
		testing.expect_value(t, owner.convex.last_rejection, slice_lab.Convex_Partition_Rejection_Reason.None);
		testing.expect_value(t, owner.convex.last_cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
		testing.expect_value(t, owner.cut_count, counts[1]);
		testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Empty);
		testing.expect_value(t, owner.pending_head, owner.pending_count);
		testing.expect_value(t, owner.pending_node, -1);
		subsequent: [2]physics.Vector3 = {{0, -1.5, 20}, {0, 1.5, 20}};
		subsequent_origin: physics.Vector3 = {0, 0, -20};
		if expected_reason == .Root_Center_Not_Representable
		{
			subsequent = {{-1.5, 0, 20}, {1.5, 0, 20}};
			subsequent_origin.x = 0.25;
		}
		if !testing.expect_value(t, slice_convex_test_cut(&owner, target, subsequent_origin, subsequent[:]), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.cut_count, counts[1]+1);
		testing.expect_value(t, owner.latest_cut_parent, target);
		testing.expect_value(t, owner.convex.last_rejection, slice_lab.Convex_Partition_Rejection_Reason.None);
		testing.expect_value(t, owner.convex.last_cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
		testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	}
}

slice_convex_test_budget :: proc(t: ^testing.T, budget: u64) -> (u64, physics.Status)
{
	owner: slice_lab.Case;
	defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	status: physics.Status = slice_lab.case_create(&owner, 1, .Convex_Compound);
	if status != .Ok
	{
		return 0, status;
	}
	before: u64 = memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)+
		memory.buffer_pool_total_allocated_byte_count(&owner.source_context.pool);
	parent: physics.Body_State;
	parent, status = physics.body_get(&owner.world, owner.root_nodes[4].body);
	if status != .Ok
	{
		return 0, status;
	}
	rays: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {0, 0.35, 20}, {1.5, 0.1, 20}};
	status = slice_convex_test_cut(&owner, 4, {0, 0, -20}, rays[:], budget);
	allocated: u64 = memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool)+
		memory.buffer_pool_total_allocated_byte_count(&owner.source_context.pool);
	if status != .Ok
	{
		current: physics.Body_State;
		lookup_status: physics.Status;
		current, lookup_status = physics.body_get(&owner.world, owner.root_nodes[4].body);
		testing.expect_value(t, lookup_status, physics.Status.Ok);
		testing.expect_value(t, current, parent);
		testing.expect_value(t, owner.cut_count, 0);
		testing.expect_value(t, owner.convex.row_count, 0);
	}
	else
	{
		testing.expect_value(t, owner.cut_count, 1);
		testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	}
	return allocated-before, status;
}

slice_convex_test_visual_match :: proc(t: ^testing.T)
{
	owners: [2]slice_lab.Case;
	defer
	{
		for &owner in owners
		{
			testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
		}
	}
	rays: [3]physics.Vector3 = {{-1.5, 0.1, 20}, {0, 0.35, 20}, {1.5, 0.1, 20}};
	for index: int = 0; index < len(owners); index += 1
	{
		owner: ^slice_lab.Case = &owners[index];
		if !testing.expect_value(t, slice_lab.case_create(owner, 1,
			.Mesh if index == 0 else .Convex_Compound), physics.Status.Ok) ||
			!testing.expect_value(t, slice_convex_test_cut(owner, 6, {0, 0, -20}, rays[:]), physics.Status.Ok) ||
			!testing.expect_value(t, owner.cut_count, 1)
		{
			return;
		}
	}
	for side: int = 0; side < 2; side += 1
	{
		a: ^mesh_cut.Mesh = &slice_lab.case_node(&owners[0], owners[0].latest_cut_children[side]).visual;
		b: ^mesh_cut.Mesh = &slice_lab.case_node(&owners[1], owners[1].latest_cut_children[side]).visual;
		if !testing.expect_value(t, len(a.vertices), len(b.vertices)) ||
			!testing.expect_value(t, len(a.parts), len(b.parts))
		{
			return;
		}
		for vertex, index in a.vertices
		{
			testing.expect_value(t, vertex, b.vertices[index]);
			testing.expect_value(t, a.parts[index], b.parts[index]);
		}
		for indices, surface in ([2][]u32{a.exterior, a.interior})
		{
			other: []u32 = b.exterior if surface == 0 else b.interior;
			if !testing.expect_value(t, len(indices), len(other))
			{
				return;
			}
			for value, index in indices
			{
				testing.expect_value(t, value, other[index]);
			}
		}
	}
}
