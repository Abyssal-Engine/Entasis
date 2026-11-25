package physics_visuals

import "core:testing"
import "core:fmt"
import math "entasis:math"
import memory "entasis:memory"
import slice_lab "entasis_examples:showcases/destruction_slice"
import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
visual_slice_curved_bodies_preserve_path_and_target_identity :: proc(t: ^testing.T)
{
	owner: slice_lab.Case;
	defer slice_lab.case_destroy(&owner);
	if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
	{
		return;
	}
	rays: [5]physics.Vector3 = {{-1.6, -0.35, 20}, {-0.5, 0.25, 20},
		{0, 0.4, 20}, {0.5, 0.25, 20}, {1.6, -0.35, 20}};
	origin: physics.Vector3 = {0, 0, -20};
	root_rays: [5]physics.Vector3 = rays;
	parent: physics.Body_Handle = owner.root_nodes[4].body;
	if !testing.expect_value(t, slice_lab.case_request_path(&owner, 4, origin, rays[:]), physics.Status.Ok)
	{
		return;
	}
	first: physics.Vector3 = owner.path.rays.memory[0];
	for &ray in rays
	{
		ray = {0, 0, 1};
	}
	testing.expect_value(t, slice_lab.case_request_path(&owner, 3, {4, 5, -20}, rays[:]), physics.Status.Capacity_Missing);
	testing.expect_value(t, owner.path.origin, origin);
	testing.expect_value(t, owner.path.ray_count, 5);
	testing.expect_value(t, owner.path.rays.memory[0], first);
	testing.expect(t, abs(first.x) > 0.01);
	testing.expect_value(t, owner.pending_node, 4);
	// queued root intent survives a different execution pose and continued motion
	if !testing.expect_value(t, physics.body_set_pose(&owner.world, parent,
		{position={11, 12, 7}, orientation=math.quaternion_from_axis_angle({0, 1, 0}, 0.63)}), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&owner.world, parent,
			{linear={0.9, -0.4, 0.2}, angular={0.3, 0.2, -0.4}}), physics.Status.Ok)
	{
		return;
	}
	step_status: physics.Status = slice_lab.case_step(&owner);
	if step_status != .Ok
	{
		fmt.eprintf("curved native step failed: operation=%s status=%v\n", owner.operation, step_status);
	}
	if !testing.expect_value(t, step_status, physics.Status.Ok) ||
		!testing.expect_value(t, owner.cut_count, 1)
	{
		return;
	}
	visual_slice_expect_child_colliders(t, &owner);
	testing.expect_value(t, owner.root_nodes[4].state, slice_lab.Node_State.Retired);
	testing.expect_value(t, owner.root_nodes[4].body, parent);
	testing.expect_value(t, owner.root_nodes[3].state, slice_lab.Node_State.Live);
	testing.expect_value(t, owner.root_nodes[5].state, slice_lab.Node_State.Live);
	identity_status: destruction.Session_Status;
	_, identity_status = destruction.session_body_identity(&owner.session, parent);
	testing.expect_value(t, identity_status, destruction.Session_Status.Stale);
	children: [2]int = owner.latest_cut_children;
	mass: f64;
	for child in children
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, child);
		testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Mesh);
		mesh_slice_closed(t, &node.proxy, 1e-8);
		testing.expect_value(t, slice_lab.case_body_node(&owner, node.body), child);
		info: physics.Shape_Info;
		status: physics.Status;
		info, status = physics.shape_inspect(&owner.world, node.shape);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, info.type_id, physics.SHAPE_TYPE_MESH);
		volume: f32;
		center: physics.Vector3;
		volume, center, status = physics.mesh_closed_center_of_mass(&owner.world, node.shape);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect(t, volume > 0);
		testing.expect(t, math.vector3_length(center) < 1e-4);
		body: physics.Body_State;
		body, status = physics.body_get(&owner.world, node.body);
		testing.expect_value(t, status, physics.Status.Ok);
		mass += 1/f64(body.local_inertia.inverse_mass);
		// a bent cap must retain several face normals, rather than its endpoint plane
		first_normal: [3]f32 = node.proxy.vertices[node.proxy.interior[0]].normal;
		normal_changes: int;
		for index in node.proxy.interior
		{
			normal: [3]f32 = node.proxy.vertices[index].normal;
			if first_normal.x*normal.x+first_normal.y*normal.y+first_normal.z*normal.z < 0.99
			{
				normal_changes += 1;
			}
			point: [3]f32 = node.proxy.vertices[index].position;
			distance: f32 = 100;
			for segment: int = 0; segment+1 < len(root_rays); segment += 1
			{
				plane: physics.Vector3 = math.vector3_normalize(math.vector3_cross(root_rays[segment], root_rays[segment+1]));
				distance = min(distance, abs(math.vector3_dot(plane,
					math.vector3_subtract({point.x, point.y, point.z}, origin))));
			}
			testing.expect(t, distance < 2e-5);
		}
		testing.expect(t, normal_changes > 0);
	}
	testing.expect(t, abs(mass-f64(slice_lab.ROOT_MASS)) < 1e-4);
	testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	// the first real mesh/mesh physics step needs its collision work admitted
	post_cut_status: physics.Status = slice_lab.case_step(&owner);
	visual_slice_expect_child_colliders(t, &owner);
	if post_cut_status != .Ok
	{
		fmt.eprintf("post-cut physics failed: operation=%s status=%v child_capacity=%d\n",
			owner.operation, post_cut_status, owner.description.capacity.collision_child_pairs);
	}
	if !testing.expect_value(t, post_cut_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.cut_count, 1);
	testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	// two samples preserve native hull cuts even after case and session IDs diverge
	straight: [2]physics.Vector3 = {{-1.5, 0, 20}, {1.5, 0, 20}};
	if !testing.expect_value(t, slice_lab.case_request_path(&owner, 3, {0, 0, -20}, straight[:]), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_pose(&owner.world, owner.root_nodes[3].body,
			{position={14, 15, -6}, orientation=math.quaternion_from_axis_angle({1, 0, 0}, -0.8)}), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&owner.world, owner.root_nodes[3].body,
			{linear={-0.2, 0.4, 0.3}, angular={0.1, -0.2, 0.3}}), physics.Status.Ok)
	{
		return;
	}
	step_status = slice_lab.case_step(&owner);
	if !testing.expect_value(t, step_status, physics.Status.Ok) ||
		!testing.expect_value(t, owner.cut_count, 2)
	{
		return;
	}
	visual_slice_expect_child_colliders(t, &owner);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Empty);
	testing.expect_value(t, owner.path.ray_count, 0);
	for child in owner.latest_cut_children
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, child);
		testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Hull);
		testing.expect_value(t, slice_lab.case_body_node(&owner, node.body), child);
		testing.expect(t, node.token.object != u64(child+1));
		cap_points: int;
		for kind, face in node.face_kinds
		{
			if kind == .Exterior
			{
				continue;
			}
			start: int = int(node.source.hull.face_start_indices.memory[face]);
			end: int = int(node.source.hull.face_start_indices.memory[face+1]) if face+1 < len(node.face_kinds) else int(node.source.hull.face_vertex_indices.length);
			for corner: int = start; corner < end; corner += 1
			{
				point: physics.Vector3 = math.vector3_add(node.root_offset,
					simulation.convex_hull_get_point(&node.source.hull, int(node.source.hull.face_vertex_indices.memory[corner])));
				testing.expect(t, abs(point.y) < 2e-5);
				cap_points += 1;
			}
		}
		testing.expect(t, cap_points > 0);
	}
	// a second frozen curve recuts the moving mesh with its original root frame
	recut: [5]physics.Vector3 = {{-0.1, -1.6, 20}, {0.15, -0.4, 20},
		{0.2, 0, 20}, {0.15, 0.4, 20}, {-0.1, 1.6, 20}};
	if !testing.expect_value(t, slice_lab.case_request_path(&owner, children[0], origin, recut[:]), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_pose(&owner.world, slice_lab.case_node(&owner, children[0]).body,
			{position={-12, 11, 9}, orientation=math.quaternion_from_axis_angle({0, 0, 1}, -0.7)}), physics.Status.Ok)
	{
		return;
	}
	recut_status: physics.Status = slice_lab.case_step(&owner);
	if recut_status != .Ok
	{
		fmt.eprintf("curved child recut failed: operation=%s status=%v\n", owner.operation, recut_status);
	}
	if !testing.expect_value(t, recut_status, physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, owner.cut_count, 3);
	visual_slice_expect_child_colliders(t, &owner);
	testing.expect_value(t, slice_lab.case_node(&owner, children[0]).state, slice_lab.Node_State.Retired);
	testing.expect_value(t, slice_lab.case_node(&owner, children[1]).state, slice_lab.Node_State.Live);
	for child in owner.latest_cut_children
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, child);
		testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Mesh);
		mesh_slice_closed(t, &node.proxy, 1e-8);
		testing.expect_value(t, slice_lab.case_body_node(&owner, node.body), child);
	}
	testing.expect_value(t, slice_lab.case_request_path(&owner, 4, origin, straight[:]), physics.Status.Not_Found);
	testing.expect_value(t, owner.cut_count, 3);
	// plane requests also admit repair scratch for an existing mesh descendant
	testing.expect_value(t, memory.buffer_pool_return(&owner.storage_pool, &owner.path.proxy_vertices), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(&owner.storage_pool, &owner.path.proxy_faces), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(&owner.storage_pool, &owner.path.proxy_links), memory.Memory_Status.Ok);
	testing.expect_value(t, memory.buffer_pool_return(&owner.storage_pool, &owner.path.proxy_identities), memory.Memory_Status.Ok);
	plane_node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, children[1]);
	if !testing.expect_value(t, plane_node.geometry, slice_lab.Node_Geometry.Mesh) ||
		!testing.expect_value(t, physics.body_set_pose(&owner.world, plane_node.body,
			{position={5, 9, 14}, orientation=math.quaternion_from_axis_angle({0, 0, 1}, 0.7)}), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&owner.world, plane_node.body,
			{linear={0.5, -0.4, 0.6}, angular={0.3, 0.2, 0.1}}), physics.Status.Ok)
	{
		return;
	}
	plane_body: physics.Body_State;
	plane_status: physics.Status;
	plane_body, plane_status = physics.body_get(&owner.world, plane_node.body);
	if !testing.expect_value(t, plane_status, physics.Status.Ok)
	{
		return;
	}
	plane_request: slice_lab.Slice_Request = {normal={0, 1, 0}, tangent={1, 0, 0},
		offset=f64(plane_body.pose.position.y), minimum=plane_body.pose.position.x-10,
		maximum=plane_body.pose.position.x+10};
	if !testing.expect_value(t, slice_lab.case_request_slice(&owner, &plane_request, children[1]), physics.Status.Ok)
	{
		return;
	}
	step_status = slice_lab.case_step(&owner);
	if !testing.expect_value(t, step_status, physics.Status.Ok) ||
		!testing.expect_value(t, owner.cut_count, 4)
	{
		return;
	}
	visual_slice_expect_child_colliders(t, &owner);
	testing.expect_value(t, plane_node.state, slice_lab.Node_State.Retired);
	for child in owner.latest_cut_children
	{
		testing.expect_value(t, slice_lab.case_node(&owner, child).geometry, slice_lab.Node_Geometry.Mesh);
	}
	testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	testing.expect_value(t, owner.state, slice_lab.Case_State.Empty);
}

visual_slice_expect_child_colliders :: proc(t: ^testing.T, owner: ^slice_lab.Case)
{
	for child in owner.latest_cut_children
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, child);
		body, body_status := physics.body_get(&owner.world, node.body);
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		info, shape_status := physics.shape_inspect(&owner.world, body.collidable.shape);
		if !testing.expect_value(t, shape_status, physics.Status.Ok)
		{
			return;
		}
		if !testing.expectf(t, info.type_id == physics.SHAPE_TYPE_CONVEX_HULL || info.type_id == physics.SHAPE_TYPE_MESH ||
			info.type_id == physics.SHAPE_TYPE_BIG_COMPOUND, "unexpected Slice collider type %v", info.type_id)
		{
			return;
		}
	}
}

@(test)
visual_slice_path_rejects_invalid_input_before_mutating_owners :: proc(t: ^testing.T)
{
	owner: slice_lab.Case;
	defer slice_lab.case_destroy(&owner);
	if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
	{
		return;
	}
	rays: [3]physics.Vector3 = {{-1.5, 0, 20}, {}, {1.5, 0, 20}};
	testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, rays[:]), physics.Status.Invalid_Argument);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Empty);
	testing.expect_value(t, owner.pending_count, 0);
	testing.expect_value(t, owner.session.object_count, slice_lab.ROOT_COUNT);
	testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
	// a reversal is rejected while the original pieces and cut queue remain intact
	reversed: [4]physics.Vector3 = {{-1.5, 0, 20}, {0.5, 0, 20}, {-0.5, 0, 20}, {1.5, 0, 20}};
	testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, reversed[:]), physics.Status.Not_Found);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Empty);
	testing.expect_value(t, owner.pending_count, 0);
	// insufficient new backing is rejected before publication or pool growth
	valid: [3]physics.Vector3 = {{-1.5, 0, 20}, {0, 0.25, 20}, {1.5, 0, 20}};
	before: u64 = memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool);
	testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, valid[:], 0), physics.Status.Capacity_Missing);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool), before);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Empty);
	testing.expect_value(t, owner.pending_count, 0);
	if !testing.expect_value(t, slice_lab.case_record_prepare(&owner), physics.Status.Ok) ||
		!testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, valid[:]), physics.Status.Ok)
	{
		return;
	}
	// a later admission failure discards staged halves without publishing them
	// or changing the source, then the same request can use retained capacity
	owner.path.scratch_byte_limit = 0;
	testing.expect_value(t, slice_lab.case_path_cut_next(&owner), physics.Status.Capacity_Missing);
	testing.expect_value(t, owner.cut_count, 0);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Requested);
	testing.expect_value(t, slice_lab.case_node(&owner, 4).state, slice_lab.Node_State.Live);
	for proxy in owner.path.proxies
	{
		testing.expect_value(t, proxy.ownership, mesh_cut.Ownership.Empty);
	}
	owner.path.scratch_byte_limit = max(u64);
	for frame: int = 0; frame < 16 && owner.cut_count == 0; frame += 1
	{
		if !testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok)
		{
			return;
		}
	}
	if !testing.expect_value(t, owner.cut_count, 1)
	{
		return;
	}
	if !testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok)
	{
		return;
	}
	// an equivalent intact root reuses all admitted scratch with no growth budget
	before = memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool);
	testing.expect_value(t, slice_lab.case_request_path(&owner, 5, {0, 0, -20}, valid[:], 0), physics.Status.Ok);
	testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&owner.storage_pool), before);
	testing.expect_value(t, slice_lab.case_check(&owner), physics.Status.Ok);
	visual_slice_path_pool_limits(t, valid[:]);
	visual_slice_temporary_allocation_refusal(t);
}

visual_slice_path_pool_limits :: proc(t: ^testing.T, rays: []physics.Vector3)
{
	request_bytes, triangle_block, cooking_bytes: u64;
	triangle_power: int;
	for phase in 0 ..< 7
	{
		owner: slice_lab.Case;
		defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok) ||
			!testing.expect_value(t, slice_lab.case_record_prepare(&owner), physics.Status.Ok)
		{
			return;
		}
		parent: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, 4);
		parent_body: physics.Body_Handle = parent.body;
		parent_shape: physics.Shape_Handle = parent.shape;
		before: u64 = slice_lab.case_path_admitted_bytes(&owner);
		allowance: u64 = max(u64);
		if phase != 0 && phase < 5
		{
			allowance = request_bytes+triangle_block;
			if phase > 1
			{
				allowance += cooking_bytes;
			}
			if phase < 3
			{
				allowance -= 1;
			}
		}
		if !testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, rays, allowance), physics.Status.Ok)
		{
			return;
		}
		queued_bytes: u64 = slice_lab.case_path_admitted_bytes(&owner);
		if phase == 0
		{
			request_bytes = queued_bytes-before;
		}
		else
		{
			testing.expect_value(t, queued_bytes, before+request_bytes);
			available: int;
			status: memory.Memory_Status;
			available, status = memory.buffer_pool_available_slot_count(&owner.storage_pool, triangle_power);
			testing.expect_value(t, status, memory.Memory_Status.Ok);
			testing.expect_value(t, available, 0);
		}
		ceiling: u64 = owner.path.scratch_byte_limit;
		if phase == 1 || phase == 2 || phase >= 4
		{
			pool: ^memory.Buffer_Pool = &owner.source_context.pool;
			probe: Slice_Allocation_Probe = {backing=pool.allocator, fail_at=1};
			if phase >= 4
			{
				pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
			}
			denial: slice_lab.Case_Admission;
			testing.expect_value(t, slice_lab.case_step(&owner, admission=&denial if phase != 6 else nil), physics.Status.Capacity_Missing);
			pool.allocator = probe.backing;
			if phase >= 4
			{
				testing.expect(t, probe.requests > 0);
				testing.expect_value(t, denial, slice_lab.Case_Admission{outcome=.Out_Of_Memory if phase != 6 else .None});
			}
			else
			{
				testing.expect_value(t, denial.outcome, slice_lab.Case_Admission_Outcome.Budget_Exceeded);
				testing.expect_value(t, denial.required, denial.available+1);
			}
			if phase == 1
			{
				testing.expect_value(t, owner.operation, "path mesh triangle scratch admission");
				testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner), queued_bytes);
			}
			else
			{
				testing.expect(t, owner.operation == "path front mesh cooking" || owner.operation == "path back mesh cooking");
				testing.expect(t, slice_lab.case_path_admitted_bytes(&owner) <= ceiling);
			}
			testing.expect_value(t, owner.cut_count, 0);
			testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
			testing.expect_value(t, owner.pending_node, 4);
			testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Requested);
			testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
			testing.expect_value(t, parent.body, parent_body);
			testing.expect_value(t, parent.shape, parent_shape);
			for proxy in owner.path.proxies
			{
				testing.expect_value(t, proxy.ownership, mesh_cut.Ownership.Empty);
			}
			continue;
		}
		if !testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok) ||
			!testing.expect_value(t, owner.cut_count, 1)
		{
			return;
		}
		testing.expect_value(t, owner.latest_cut_parent, 4);
		testing.expect_value(t, parent.state, slice_lab.Node_State.Retired);
		testing.expect_value(t, owner.pending_head, owner.pending_count);
		testing.expect_value(t, owner.path.scratch_byte_limit, u64(0));
		for child, side in owner.latest_cut_children
		{
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, child);
			testing.expect_value(t, node.state, slice_lab.Node_State.Live);
			testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Mesh);
			if phase == 0
			{
				count: int = (len(node.proxy.exterior)+len(node.proxy.interior))/3;
				power: int;
				status: memory.Memory_Status;
				power, status = memory.buffer_pool_power_for_count(physics.Triangle, count);
				testing.expect_value(t, status, memory.Memory_Status.Ok);
				if side == 0
				{
					triangle_power = power;
					triangle_block = u64(owner.storage_pool.pools[power].block_size);
				}
				else
				{
					testing.expect_value(t, power, triangle_power);
				}
			}
		}
		if phase == 0
		{
			cooking_bytes = slice_lab.case_path_admitted_bytes(&owner)-queued_bytes-triangle_block;
			testing.expect(t, cooking_bytes > 0);
		}
		if phase == 0
		{
			// the first ordinary step after publishing Mesh children needs a collision buffer
			power: int;
			status: memory.Memory_Status;
			power, status = memory.buffer_pool_power_for_count(slice_lab.Slice_Collision_Body, owner.body_count);
			testing.expect_value(t, status, memory.Memory_Status.Ok);
			idle_before: u64 = slice_lab.case_path_admitted_bytes(&owner);
			testing.expect_value(t, owner.collision_bodies.length, i32(0));
			testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok);
			testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner),
				idle_before+u64(owner.storage_pool.pools[power].block_size));
		}
		else
		{
			testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner), ceiling);
			visual_slice_demo_collision_budget(t, &owner);
		}
	}
	visual_slice_mesh_output_budget(t, rays);
	visual_slice_proxy_replacement_budget(t);
	visual_slice_convex_cooking_refusal(t);
}

visual_slice_convex_cooking_refusal :: proc (t: ^testing.T)
{
	allowance: u64 = max(u64);
	for failure in 0 ..< 2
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
		parent: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, 4);
		body: physics.Body_Handle = parent.body;
		before: u64 = slice_lab.case_storage_bytes(&owner);
		pool: ^memory.Buffer_Pool = &owner.source_context.pool;
		probe: Slice_Allocation_Probe = {backing=pool.allocator, fail_at=failure};
		pool.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
		denial: slice_lab.Case_Admission;
		status: physics.Status = slice_lab.case_step(&owner, allowance, &denial);
		pool.allocator = probe.backing;
		if !testing.expect(t, probe.requests > 0)
		{
			return;
		}
		if failure == 0
		{
			if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect_value(t, owner.cut_count, 1)
			{
				return;
			}
			allowance = slice_lab.case_storage_bytes(&owner)-before;
			continue;
		}
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, denial, slice_lab.Case_Admission{outcome=.Out_Of_Memory});
		testing.expect_value(t, owner.operation, "convex partition preparation");
		testing.expect_value(t, owner.cut_count, 0);
		testing.expect_value(t, owner.pending_node, 4);
		testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
		testing.expect_value(t, parent.body, body);
		testing.expect_value(t, owner.convex.row_count, 0);
		testing.expect(t, slice_lab.case_storage_bytes(&owner) <= before+allowance);
	}
}

visual_slice_demo_collision_budget :: proc(t: ^testing.T, owner: ^slice_lab.Case)
{
	targets :: 3;
	before: u64 = slice_lab.case_path_admitted_bytes(owner);
	power, status := memory.buffer_pool_power_for_count(slice_lab.Slice_Collision_Body, owner.body_count);
	if !testing.expect_value(t, status, memory.Memory_Status.Ok)
	{
		return;
	}
	available, availability := memory.buffer_pool_available_slot_count(&owner.storage_pool, power);
	if !testing.expect_value(t, availability, memory.Memory_Status.Ok) || !testing.expect_value(t, available, 0)
	{
		return;
	}
	block: u64 = u64(owner.storage_pool.pools[power].block_size);
	parents: [targets]physics.Body_Handle = {owner.root_nodes[0].body, owner.root_nodes[1].body, owner.root_nodes[2].body};
	testing.expect_value(t, slice_lab.case_demo_slice(owner, 0, block-1), physics.Status.Capacity_Missing);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(owner), before);
	testing.expect_value(t, owner.pending_head, owner.pending_count);
	if !testing.expect_value(t, slice_lab.case_demo_slice(owner, 0), physics.Status.Ok) ||
		!testing.expect_value(t, owner.pending_count, targets)
	{
		return;
	}
	tick, head, target: int = owner.tick, owner.pending_head, owner.pending_node;
	denial: slice_lab.Case_Admission;
	testing.expect_value(t, slice_lab.case_step(owner, block-1, &denial), physics.Status.Capacity_Missing);
	testing.expect_value(t, owner.operation, "mesh collision capacity");
	testing.expect_value(t, denial.outcome, slice_lab.Case_Admission_Outcome.Budget_Exceeded);
	testing.expect_value(t, denial.required, block);
	testing.expect_value(t, denial.available, block-1);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(owner), before);
	testing.expect_value(t, owner.tick, tick);
	testing.expect_value(t, owner.pending_head, head);
	testing.expect_value(t, owner.pending_node, target);
	for body, index in parents
	{
		testing.expect_value(t, owner.root_nodes[index].body, body);
		testing.expect_value(t, owner.root_nodes[index].state, slice_lab.Node_State.Live);
	}
	// isolate the exact-fit collision take from the Hull allocations that follow it
	testing.expect_value(t, slice_lab.case_collision_prepare(owner, {pool_limit=before+block, step_limit=max(u64)}), physics.Status.Ok);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(owner), before+block);
	for index in 0 ..< targets
	{
		if !testing.expect_value(t, slice_lab.case_step(owner), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.cut_count, index+2);
		testing.expect_value(t, owner.root_nodes[index].state, slice_lab.Node_State.Retired);
	}
	testing.expect_value(t, owner.pending_head, owner.pending_count);
	testing.expect_value(t, owner.path.scratch_byte_limit, u64(0));
	testing.expect_value(t, slice_lab.case_step(owner), physics.Status.Ok);
}

visual_slice_mesh_output_budget :: proc(t: ^testing.T, rays: []physics.Vector3)
{
	owner: slice_lab.Case;
	defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok) ||
		!testing.expect_value(t, slice_lab.case_request_path(&owner, 4, {0, 0, -20}, rays), physics.Status.Ok)
	{
		return;
	}
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, 4);
	body, status := physics.body_get(&owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect_value(t, slice_lab.case_path_prepare(&owner, node, body, slice_lab.UNBOUNDED_CASE_BUDGET), physics.Status.Ok)
	{
		return;
	}
	output: u64 = slice_lab.case_staged_bytes(&owner);
	if !testing.expect(t, output > 0) ||
		!testing.expect_value(t, slice_lab.case_path_discard(&owner), physics.Status.Ok)
	{
		return;
	}
	before: u64 = slice_lab.case_storage_bytes(&owner);
	backing: u64 = slice_lab.case_path_admitted_bytes(&owner);
	denial: slice_lab.Case_Admission;
	testing.expect_value(t, slice_lab.case_step(&owner, output-1, &denial), physics.Status.Capacity_Missing);
	testing.expect_value(t, owner.operation, "path visual split");
	testing.expect_value(t, denial.outcome, slice_lab.Case_Admission_Outcome.Budget_Exceeded);
	testing.expect_value(t, denial.required, denial.available+1);
	testing.expect_value(t, node.state, slice_lab.Node_State.Live);
	testing.expect_value(t, owner.cut_count, 0);
	testing.expect_value(t, slice_lab.case_storage_bytes(&owner), before);
	if !testing.expect_value(t, slice_lab.case_step(&owner, output, &denial), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, denial.outcome, slice_lab.Case_Admission_Outcome.None);
	testing.expect_value(t, node.state, slice_lab.Node_State.Retired);
	testing.expect_value(t, owner.cut_count, 1);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner), backing);
	testing.expect_value(t, slice_lab.case_storage_bytes(&owner), before+output);
}

visual_slice_proxy_replacement_budget :: proc(t: ^testing.T)
{
	target :: 6;
	owner: slice_lab.Case;
	defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
	{
		return;
	}
	parent: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
	source, source_status := slice_lab.case_path_hull_mesh(parent);
	if !testing.expect_value(t, source_status, physics.Status.Ok)
	{
		return;
	}
	// use the first cut of the existing wider zigzag history
	origin, rays, ray_count := mesh_path_zigzag_rays(&source, 1, 0);
	mesh_cut.destroy(&source);
	body, body_status := physics.body_get(&owner.world, parent.body);
	if !testing.expect_value(t, body_status, physics.Status.Ok) ||
		!testing.expect_value(t, slice_lab.case_request_path(&owner, target, origin, rays[:ray_count]), physics.Status.Ok) ||
		!testing.expect_value(t, slice_lab.case_path_prepare(&owner, parent, body, slice_lab.UNBOUNDED_CASE_BUDGET), physics.Status.Ok)
	{
		return;
	}
	final_bytes: u64 = slice_lab.case_staged_bytes(&owner);
	repaired: [2]u64 = {mesh_cut.bytes(&owner.path.proxies[0]), mesh_cut.bytes(&owner.path.proxies[1])};
	if !testing.expect_value(t, slice_lab.case_path_discard(&owner), physics.Status.Ok)
	{
		return;
	}
	backing: u64 = slice_lab.case_path_admitted_bytes(&owner);
	admission: slice_lab.Case_Admission;
	budget: slice_lab.Case_Budget = {pool_limit=max(u64), step_limit=backing+final_bytes, admission=&admission};
	// the unrepaired outputs are larger than their final retained replacements
	if !testing.expect_value(t, slice_lab.case_path_cut_next(&owner, budget), physics.Status.Capacity_Missing) ||
		!testing.expect_value(t, owner.operation, "path visual split") ||
		!testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.Budget_Exceeded)
	{
		return;
	}
	budget.step_limit += admission.required-admission.available;
	admission = {};
	body_handle, shape_handle := parent.body, parent.shape;
	if !testing.expect_value(t, slice_lab.case_path_cut_next(&owner, budget), physics.Status.Capacity_Missing)
	{
		return;
	}
	testing.expect_value(t, owner.operation, "path proxy minimum features");
	testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.Budget_Exceeded);
	testing.expect_value(t, admission.available, u64(0));
	testing.expect(t, admission.required == repaired[0] || admission.required == repaired[1]);
	testing.expect_value(t, owner.cut_count, 0);
	testing.expect_value(t, owner.pending_node, target);
	testing.expect_value(t, owner.path.state, slice_lab.Path_Cut_State.Requested);
	testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
	testing.expect_value(t, parent.body, body_handle);
	testing.expect_value(t, parent.shape, shape_handle);
	testing.expect_value(t, slice_lab.case_staged_bytes(&owner), u64(0));
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner), backing);
	budget.step_limit += admission.required;
	admission = {};
	if !testing.expect_value(t, slice_lab.case_path_cut_next(&owner, budget), physics.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.None);
	testing.expect_value(t, owner.cut_count, 1);
	testing.expect_value(t, parent.state, slice_lab.Node_State.Retired);
	testing.expect_value(t, slice_lab.case_path_admitted_bytes(&owner), backing);
	testing.expect_value(t, slice_lab.case_storage_bytes(&owner), backing+final_bytes);
}

visual_slice_temporary_allocation_refusal :: proc(t: ^testing.T)
{
	for phase in 0 ..< 4
	{
		owner: slice_lab.Case;
		defer testing.expect_value(t, slice_lab.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, slice_lab.case_create(&owner), physics.Status.Ok)
		{
			return;
		}
		target: int = 4;
		rays: [3]physics.Vector3 = {{-1.5, 0, 20}, {0, 0.25, 20}, {1.5, 0, 20}};
		if !testing.expect_value(t, slice_lab.case_request_path(&owner, target, {0, 0, -20}, rays[:]), physics.Status.Ok)
		{
			return;
		}
		if phase%2 != 0
		{
			if !testing.expect_value(t, slice_lab.case_step(&owner), physics.Status.Ok) ||
				!testing.expect_value(t, owner.cut_count, 1)
			{
				return;
			}
			target = owner.latest_cut_children[0];
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
			origin: physics.Vector3;
			recut: [13]physics.Vector3;
			count: int;
			origin, recut, count = mesh_path_zigzag_rays(&node.proxy, 0, 1);
			if !testing.expect_value(t, slice_lab.case_request_path(&owner, target, origin, recut[:count]), physics.Status.Ok)
			{
				return;
			}
		}
		parent: ^slice_lab.Fracture_Node = slice_lab.case_node(&owner, target);
		body: physics.Body_Handle = parent.body;
		shape: physics.Shape_Handle = parent.shape;
		tick, cuts, nodes, pending: int = owner.tick, owner.cut_count, owner.node_count, owner.pending_head;
		probe: Slice_Allocation_Probe = {backing=context.allocator, fail_at=1};
		context.allocator = {procedure=visual_slice_fail_allocator, data=&probe};
		admission: slice_lab.Case_Admission;
		status: physics.Status = slice_lab.case_step(&owner, admission=&admission if phase < 2 else nil);
		context.allocator = probe.backing;
		testing.expect_value(t, status, physics.Status.Capacity_Missing);
		testing.expect_value(t, admission.outcome, slice_lab.Case_Admission_Outcome.Out_Of_Memory if phase < 2 else .None);
		testing.expect_value(t, owner.operation, "path proxy shell" if phase%2 == 0 else "path proxy split");
		testing.expect(t, probe.requests > 0);
		testing.expect_value(t, owner.tick, tick+1);
		testing.expect_value(t, owner.cut_count, cuts);
		testing.expect_value(t, owner.node_count, nodes);
		testing.expect_value(t, owner.pending_node, target);
		testing.expect_value(t, owner.pending_head, pending);
		testing.expect_value(t, parent.state, slice_lab.Node_State.Live);
		testing.expect_value(t, parent.body, body);
		testing.expect_value(t, parent.shape, shape);
		testing.expect_value(t, slice_lab.case_staged_bytes(&owner), u64(0));
	}
}
