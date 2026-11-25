package physics_visuals

import "core:log"
import "core:testing"
import assets "entasis_examples:showcases/destruction_assets"
import bridge_art "entasis_examples:showcases/destruction_assets/connectivity_bridge"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import art "entasis_examples:showcases/destruction_connectivity/presentation"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import observation "entasis_tools:physics/observation"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

Bridge_Test_Surface :: struct
{
	entity, bed: u32,
	cap_count: int,
	detail_area: f64,
}

connectivity_test_face :: proc(hull: ^physics.Convex_Hull, indices: [3]int) -> int
{
	for first, face in hull.face_start_indices.memory[:hull.face_start_indices.length]
	{
		end: i32 = hull.face_start_indices.memory[face+1] if face+1 < int(hull.face_start_indices.length) else i32(hull.face_vertex_indices.length);
		found: int;
		for point in hull.face_vertex_indices.memory[first:end]
		{
			if int(point) == indices[0] || int(point) == indices[1] || int(point) == indices[2]
			{
				found += 1;
			}
		}
		if found == 3
		{
			return face;
		}
	}
	return -1;
}

connectivity_test_surface :: proc(t: ^testing.T, s: ^scenarios.Session, owner: ^connectivity.Case,
	chunk: destruction.Chunk_ID) -> Bridge_Test_Surface
{
	result: Bridge_Test_Surface = {entity=scene.NO_ENTITY, bed=scene.NO_ENTITY};
	token: destruction.Fracture_Token = owner.member_tokens[chunk];
	state: destruction.Session_Geometry;
	native_status: destruction.Session_Status;
	state, native_status = destruction.session_geometry(&owner.session, token);
	if !testing.expect_value(t, native_status, destruction.Session_Status.Ok)
	{
		return result;
	}
	faces: []destruction.Session_Face_Kind;
	faces, native_status = destruction.session_chunk_faces(&owner.session, token, chunk);
	if !testing.expect_value(t, native_status, destruction.Session_Status.Ok)
	{
		return result;
	}
	stone: destruction.Chunk = state.asset.chunks[chunk];
	hull: ^physics.Convex_Hull = &state.asset.shape_slots[stone.shape_slot].hull;
	part: int = -1;
	for member, index in state.members
	{
		if member == chunk
		{
			part = index;
			break;
		}
	}
	p: ^scene.Scene_Packet = &s.observation.packet;
	handle: physics.Body_Handle = owner.member_bodies[chunk];
	pose: scene.Pose;
	for entity_id, index in p.frame.ids
	{
		entity: scene.Entity = p.entities[entity_id];
		if entity.kind == .Body && entity.source_handle == handle.value
		{
			result.entity, pose = entity_id, p.frame.poses[index];
		}
		if entity.kind == .Static && entity.source_handle == owner.floor.value
		{
			result.bed = entity_id;
		}
	}
	if !testing.expect(t, part >= 0 && result.entity != scene.NO_ENTITY && result.bed != scene.NO_ENTITY)
	{
		return result;
	}
	body: physics.Body_State;
	body_status: physics.Status;
	body, body_status = physics.body_get(&owner.world, handle);
	if !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return result;
	}
	compound: ^scene.Geometry = &p.geometries[p.entities[result.entity].geometry];
	if !testing.expect(t, compound.kind == .Compound && part < len(compound.children))
	{
		return result;
	}
	member: scene.Geometry_Child = compound.children[part];
	piece: ^scene.Geometry = &p.geometries[member.geometry];
	if !testing.expect_value(t, piece.kind, scene.Geometry_Kind.Compound)
	{
		return result;
	}
	identity: destruction.Session_Shape_Identity = state.slot_identities[stone.shape_slot];
	origin: destruction.Chunk_ID = state.authored_chunk_ids[chunk];
	@(static, rodata)
	detail_ranges: [len(bridge_art.DETAIL_RANGES)]bridge_art.Piece = bridge_art.DETAIL_RANGES;
	@(static, rodata)
	detail_meshes: [len(bridge_art.DETAIL_MESHES)]bridge_art.Mesh = bridge_art.DETAIL_MESHES;
	detail: bridge_art.Piece = detail_ranges[origin];
	points: int = int(hull.point_count);
	tris: []int = make([]int, len(faces));
	counts: []u8 = make([]u8, points*points);
	cap_points: []u8 = make([]u8, points);
	defer delete(tris);
	defer delete(counts);
	defer delete(cap_points);
	volume: f64;
	detail_leaves: int;
	expected_pose: scene.Pose = observation.copy_pose(body.pose);
	expected_pose.position -= scene.pose_transform({orientation=expected_pose.orientation}, observation.copy_vector(state.local_center));
	for section in piece.children
	{
		leaf: ^scene.Geometry = &p.geometries[section.geometry];
		if !testing.expect_value(t, leaf.kind, scene.Geometry_Kind.Triangles)
		{
			return result;
		}
		leaf_pose: scene.Pose = scene.pose_compose(scene.pose_compose(pose, member.pose), section.pose);
		if section.part >= art.DETAIL_PART_FIRST
		{
			style: u32 = section.part-art.DETAIL_PART_FIRST;
			source_index: int = -1;
			for source, index in detail_meshes[detail.first_mesh:detail.first_mesh+detail.mesh_count]
			{
				if source.style == style
				{
					source_index = int(detail.first_mesh)+index;
					break;
				}
			}
			if !testing.expect(t, source_index >= 0)
			{
				return result;
			}
			detail_leaves += 1;
			asset_pose: scene.Pose = scene.pose_compose(observation.copy_pose(stone.local_pose), section.pose);
			result.detail_area += connectivity_test_detail_leaf(t, leaf, detail_meshes[source_index],
				identity.sequence, asset_pose, leaf_pose, expected_pose);
			continue;
		}
		for index: int = 0; index < len(leaf.indices); index += 3
		{
			vertices: [3]physics.Vector3;
			welded: [3]int = {-1, -1, -1};
			for corner in 0 ..< 3
			{
				vertex: u32 = leaf.indices[index+corner];
				position: scene.Vec3 = leaf.vertices[vertex];
				vertices[corner] = {position.x, position.y, position.z};
				for native in 0 ..< int(hull.point_count)
				{
					point: physics.Vector3 = physics.convex_hull_get_point(hull, native);
					if vertices[corner] == point
					{
						welded[corner] = native;
						break;
					}
				}
				if !testing.expectf(t, welded[corner] >= 0, "bridge member %d section %d lacks exact native vertex %v",
					chunk, section.part, vertices[corner])
				{
					return result;
				}
			}
			face: int = connectivity_test_face(hull, welded);
			if !testing.expectf(t, face >= 0, "bridge member %d section %d triangle %d spans unrelated vertices %v",
				chunk, section.part, index/3, welded)
			{
				return result;
			}
			tris[face] += 1;
			cross: physics.Vector3 = math.vector3_cross(math.vector3_subtract(vertices[1], vertices[0]),
				math.vector3_subtract(vertices[2], vertices[0]));
			normal: physics.Vector3 = math.vector3_normalize(cross);
			native_normal, _ := simulation.convex_hull_get_face_plane(hull, face);
			testing.expect(t, math.vector3_dot(normal, native_normal) >= .999);
			native_part: art.Bridge_Art_Part = .Core if faces[face] == .Fracture else .Stone;
			testing.expect_value(t, section.part, u32(native_part));
			volume += f64(math.vector3_dot(vertices[0], math.vector3_cross(vertices[1], vertices[2])))/6;
			for corner in 0 ..< 3
			{
				vertex: u32 = leaf.indices[index+corner];
				native: int = welded[corner];
				counts[native*points+welded[(corner+1)%3]] += 1;
				point_in_asset: physics.Vector3 = math.vector3_add(stone.local_pose.position,
					math.quaternion_transform(vertices[corner], stone.local_pose.orientation));
				expected_world: physics.Vector3 = math.vector3_add(body.pose.position, math.quaternion_transform(
					math.vector3_subtract(point_in_asset, state.local_center), body.pose.orientation));
				world: scene.Vec3 = scene.pose_transform(leaf_pose, leaf.vertices[vertex]);
				testing.expect(t, math.vector3_length(math.vector3_subtract({world.x, world.y, world.z}, expected_world)) <= 1e-4);
				if faces[face] == .Fracture && cap_points[native] == 0
				{
					result.cap_count += 1;
					cap_points[native] = 1;
				}
			}
		}
	}
	if identity.sequence == 0
	{
		testing.expect_value(t, detail_leaves, int(detail.mesh_count));
	}
	exterior_faces: int;
	for kind in faces
	{
		exterior_faces += 1 if kind != .Fracture else 0;
	}
	if exterior_faces == 0
	{
		testing.expect_value(t, detail_leaves, 0);
	}
	testing.expect(t, volume > 0);
	starts: []i32 = hull.face_start_indices.memory[:hull.face_start_indices.length];
	for start, face in starts
	{
		end: i32 = starts[face+1] if face+1 < len(starts) else i32(hull.face_vertex_indices.length);
		expected: int = int(end-start)-2;
		testing.expectf(t, tris[face] == expected, "bridge member %d face %d published %d triangles, expected %d",
			chunk, face, tris[face], expected);
	}
	for a in 0 ..< int(hull.point_count)
	{
		for b in 0 ..< int(hull.point_count)
		{
			testing.expect(t, counts[a*points+b] <= 1 && counts[a*points+b] == counts[b*points+a] && (a != b || counts[a*points+b] == 0));
		}
	}
	return result;
}

Bridge_Test_Child :: struct
{
	body: physics.Body_Handle,
	id: destruction.Session_Shape_Identity,
	member: destruction.Chunk_ID,
	face: int,
	point, normal: physics.Vector3,
	face_area, chord: f32,
	area: f64,
}

connectivity_test_exposed_face :: proc(owner: ^connectivity.Case, token: destruction.Fracture_Token,
	member: destruction.Chunk_ID, view: destruction.Session_Geometry, state: physics.Body_State,
	child: ^Bridge_Test_Child)
{
	chunk: destruction.Chunk = view.asset.chunks[member];
	hull: ^physics.Convex_Hull = &view.asset.shape_slots[chunk.shape_slot].hull;
	faces, status := destruction.session_chunk_faces(&owner.session, token, member);
	if status != .Ok
	{
		return;
	}
	for kind, face in faces
	{
		if kind != .Exterior
		{
			continue;
		}
		ring := observation.fracture_face_range(hull, face);
		local: physics.Vector3;
		area: f32;
		start: physics.Vector3 = physics.convex_hull_get_point(hull, int(ring[0]));
		last: physics.Vector3 = start;
		for vertex in ring
		{
			point: physics.Vector3 = physics.convex_hull_get_point(hull, int(vertex));
			local = math.vector3_add(local, point);
			area += math.vector3_length(math.vector3_cross(math.vector3_subtract(last, start), math.vector3_subtract(point, start)))/2;
			last = point;
		}
		local = math.vector3_scale(local, 1/f32(len(ring)));
		normal, _ := physics.convex_hull_get_face_plane(hull, face);
		chord: f32 = assets.fracture_impact_depth(hull, local, math.vector3_scale(normal, -1));
		if area*chord <= child.face_area*child.chord
		{
			continue;
		}
		local = math.vector3_subtract(physics.rigid_pose_transform(local, chunk.local_pose), view.local_center);
		normal = math.quaternion_transform(normal, chunk.local_pose.orientation);
		world: physics.Vector3 = physics.rigid_pose_transform(local, state.pose);
		direction: physics.Vector3 = math.quaternion_transform(normal, state.pose.orientation);
		ray: physics.Ray = physics.ray(math.vector3_add(world, math.vector3_scale(direction, 3)), math.vector3_scale(direction, -1), 6);
		target, hit := connectivity.case_target(owner, ray);
		if hit != .Ok || target.token != token || target.chunk != member || math.vector3_length(math.vector3_subtract(world, target.point)) >= .002
		{
			continue;
		}
		muzzle: physics.Vector3 = math.vector3_add(ray.origin, math.vector3_scale(ray.direction, connectivity.PROJECTILE_MUZZLE_OFFSET));
		swept, sweep_status := physics.sweep_closest(&owner.world, owner.projectile_shape, physics.pose(muzzle),
			physics.velocity(ray.direction), 3, connectivity.case_masonry_query_filter(owner));
		handle, body_status := physics.collidable_body_handle(swept.collidable);
		if sweep_status != .Ok || body_status != .Ok || handle != child.body
		{
			continue;
		}
		part: int = int(swept.sweep.child_b);
		if len(view.members) == 1 || (part >= 0 && part < len(view.members) && view.members[part] == member)
		{
			child.point, child.normal, child.face_area, child.chord = local, normal, area, chord;
		}
	}
}

connectivity_test_descendant_surfaces :: proc(t: ^testing.T, s: ^scenarios.Session, owner: ^connectivity.Case,
	origin: destruction.Chunk_ID, sequence: u64, predecessor_area: f64, minimum_leaves: int = 3) -> Bridge_Test_Child
{
	next: Bridge_Test_Child = {body=physics.body_handle_invalid()};
	total: f64;
	leaves: int;
	for token, index in owner.tokens[:owner.token_count]
	{
		view, status := destruction.session_geometry(&owner.session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return next;
		}
		for member in view.members
		{
			chunk: destruction.Chunk = view.asset.chunks[member];
			id: destruction.Session_Shape_Identity = view.slot_identities[chunk.shape_slot];
			if view.authored_chunk_ids[member] != origin || id.sequence != sequence
			{
				continue;
			}
			surface: Bridge_Test_Surface = connectivity_test_surface(t, s, owner, member);
			testing.expect(t, surface.cap_count >= 3);
			total += surface.detail_area;
			leaves += 1;
			if surface.detail_area > 0
			{
				handle: physics.Body_Handle = owner.body_handles[index];
				body, body_status := physics.body_get(&owner.world, handle);
				if testing.expect_value(t, body_status, physics.Status.Ok) &&
					connectivity.PROJECTILE_SPEED/(1/connectivity.PROJECTILE_MASS+body.local_inertia.inverse_mass) > connectivity.PROJECTILE_BREAK_IMPULSE
				{
					candidate: Bridge_Test_Child = {body=handle, id=id, member=member, area=surface.detail_area,
						face_area=next.face_area, chord=next.chord};
					connectivity_test_exposed_face(owner, token, member, view, body, &candidate);
					if candidate.face_area*candidate.chord > next.face_area*next.chord
					{
						next = candidate;
					}
				}
			}
		}
	}
	testing.expect(t, leaves >= minimum_leaves);
	testing.expectf(t, abs(total-predecessor_area) <= max(.001, .001*predecessor_area),
		"raised detail area before partition=%f, across %d current leaves=%f", predecessor_area, leaves, total);
	return next;
}

connectivity_test_visible_hit :: proc(t: ^testing.T, s: ^scenarios.Session, owner: ^connectivity.Case,
	ray: physics.Ray, focus: f32) -> scene.Status
{
	before: int = owner.shot_impact_count;
	if !testing.expect_value(t, connectivity.case_launch(owner, ray, focus), physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	for _ in 0 ..< connectivity.PROJECTILE_LIFETIME
	{
		status: scene.Status = scenarios.session_step(s, {mode=.Live});
		if !testing.expectf(t, status == .Ok, "visible shot tick=%d operation=%s status=%v", owner.tick, owner.operation, status)
		{
			return status;
		}
		if owner.shot_impact_count > before
		{
			return .Ok;
		}
	}
	testing.expectf(t, owner.shot_impact_count > before, "no solved contact in the visible shot");
	return .Invalid_Data;
}

@(test)
connectivity_test_bridge_observation :: proc(t: ^testing.T)
{
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Connectivity, nil, input=.Live, workers=2);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	targets: [len(assets.BRIDGE_DEMO_TARGETS)]destruction.Chunk_ID = assets.BRIDGE_DEMO_TARGETS;
	connectivity_test_observed_material(t, recipe, targets[0], 0);
	connectivity_test_observed_material(t, recipe, 227, .20);
}

connectivity_test_observed_material :: proc(t: ^testing.T, recipe: scenarios.Recipe, stone: destruction.Chunk_ID, lateral: f32)
{
	s: scenarios.Session;
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	if !testing.expect_value(t, scenarios.session_create(&s, recipe, scene.DEFAULT_BUDGET, .Current), scene.Status.Ok)
	{
		return;
	}
	owner: ^connectivity.Case = s.owner.(^connectivity.Case);
	view, native_status := destruction.session_geometry(&owner.session, owner.member_tokens[stone]);
	if !testing.expect_value(t, native_status, destruction.Session_Status.Ok)
	{
		return;
	}
	probe: Bridge_Test_Publication = {t=t, session=&s, consumer_context=owner.publication_context, consumer=owner.publication_consumer,
		target=view.slot_identities[view.asset.chunks[stone].shape_slot]};
	defer log.infof("Bridge observed material %d: %d native leaves, %d pure interior, %d raised vertices", stone, probe.leaves,
		probe.pure_interior, probe.trim_vertices);
	owner.publication_context, owner.publication_consumer = &probe, connectivity_test_published_detail;
	testing.expect_value(t, s.step_timing.iterations, i32(1));
	testing.expect_value(t, s.step_timing.substeps, i32(4));
	intact: Bridge_Test_Surface = connectivity_test_surface(t, &s, owner, stone);
	testing.expect(t, intact.detail_area > 0);
	testing.expect_value(t, intact.cap_count, 0);
	testing.expect_value(t, owner.runtime_cut_count, 0);
	testing.expect_value(t, connectivity_test_projectile_count(owner, .Idle), connectivity.PROJECTILE_COUNT);
	ray: physics.Ray = connectivity.case_target_ray(stone);
	if lateral != 0
	{
		surface, target_status := connectivity.case_target(owner, ray);
		if !testing.expect_value(t, target_status, physics.Status.Ok) || !testing.expect_value(t, surface.chunk, stone)
		{
			return;
		}
		direction: physics.Vector3 = math.vector3_normalize({lateral, 0, ray.direction.z});
		ray = physics.ray(math.vector3_subtract(surface.point, math.vector3_scale(direction, 3)), direction, 6);
	}
	target, aim_status := connectivity.case_target(owner, ray);
	if !testing.expect_value(t, aim_status, physics.Status.Ok) || !testing.expect_value(t, target.chunk, stone)
	{
		return;
	}
	focus: f32 = math.vector3_length(math.vector3_subtract(connectivity.case_aim_point(stone), ray.origin)) if lateral == 0 else
		math.vector3_dot(math.vector3_subtract(target.point, ray.origin), ray.direction);
	if connectivity_test_visible_hit(t, &s, owner, ray, focus) != .Ok
	{
		return;
	}
	if !testing.expect_value(t, probe.matches, 1) || !testing.expect(t, probe.leaves >= 3 && probe.trim_vertices > 0)
	{
		return;
	}
	testing.expect_value(t, owner.released, connectivity.Release_State.Attached);
	testing.expect(t, owner.supported_payload_members > 0);
	epoch: u64 = s.observation.packet.definition_epoch;
	if !testing.expect_value(t, observation.observation_compact(&s.observation, .Before_Growth,
		s.bridge_projectile_entities[:]), scene.Status.Ok) || !testing.expect_value(t, scenarios.session_observe(&s), scene.Status.Ok)
	{
		return;
	}
	testing.expect(t, s.observation.packet.definition_epoch > epoch || epoch > 1);
	next: Bridge_Test_Child = connectivity_test_descendant_surfaces(t, &s, owner, stone, probe.sequence, intact.detail_area);
	if lateral != 0
	{
		testing.expect(t, abs(math.vector3_dot(ray.direction, owner.cut_normal)) < .999);
		return;
	}
	for generation in 2 ..= 3
	{
		if !testing.expect(t, next.body != physics.body_handle_invalid())
		{
			return;
		}
		pose: physics.Rigid_Pose = {position={0, 12, -32*f32(generation)},
			orientation=math.quaternion_from_axis_angle({0, 1, 0}, .27*f32(generation))};
		testing.expect_value(t, physics.body_set_pose(&owner.world, next.body, pose), physics.Status.Ok);
		testing.expect_value(t, physics.body_set_velocity(&owner.world, next.body, {}), physics.Status.Ok);
		probe.target = next.id;
		prior_matches: int = probe.matches;
		if generation == 2
		{
			point: physics.Vector3 = physics.rigid_pose_transform(next.point, pose);
			normal: physics.Vector3 = math.quaternion_transform(next.normal, pose.orientation);
			ray = physics.ray(math.vector3_add(point, math.vector3_scale(normal, 3)), math.vector3_scale(normal, -1), 6);
			recut, target_status := connectivity.case_target(owner, ray);
			if !testing.expect_value(t, target_status, physics.Status.Ok) || !testing.expect_value(t, recut.chunk, next.member) ||
				connectivity_test_visible_hit(t, &s, owner, ray, 3) != .Ok
			{
				return;
			}
		}
		else if connectivity_test_detail_partition(t, &s, owner, next, .Whole_Shard) != .Ok
		{
			return;
		}
		if !testing.expectf(t, probe.matches == prior_matches+1,
			"generation %d material=%d area=%f chord=%f predecessor=%v",
			generation, next.member, next.face_area, next.chord, owner.cut_predecessor)
		{
			return;
		}
		next = connectivity_test_descendant_surfaces(t, &s, owner, stone, probe.sequence, next.area);
	}
	connectivity_test_interior_remainder(t, &s, owner, &probe, stone);
}
