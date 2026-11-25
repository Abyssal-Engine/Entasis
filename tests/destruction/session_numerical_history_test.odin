package destruction_tests

import "core:fmt"
import "core:math"
import "core:slice"
import "core:testing"
import "core:time"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import entasis_math "entasis:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import threading "entasis:threading"

NUMERICAL_HISTORY_REQUESTS :: 24;

NUMERICAL_HISTORY_CAPACITY :: 2 + 8 * NUMERICAL_HISTORY_REQUESTS;

NUMERICAL_HISTORY_SEEDS :: [3]u32{0x75319531, 0x9e3779b9, 0xa511e9b3};

Numerical_History_Solid :: enum
{
	Box, Anisotropic_Box, Prism,
}

Numerical_History_Partition :: enum
{
	Single, Multiple,
}

Numerical_History :: struct
{
	source: Asset_Test_Fixture,
	asset: destruction.Asset,
	world: physics.World,
	session: destruction.Session,
	root: destruction.Fracture_Token,
}

Numerical_History_View :: struct
{
	body: physics.Body_Handle,
	state: physics.Body_State,
	bounds: physics.Bounding_Box,
	geometry: destruction.Session_Geometry,
}

numerical_history_init :: proc (
	history: ^Numerical_History, route: destruction.Session_Operation, solid: Numerical_History_Solid,
	dispatcher: ^threading.Thread_Dispatcher,
) -> destruction.Session_Status
{
	status := cooking.cooking_context_init_with_allocator(&history.source.ctx, context.allocator, 128);
	if status != .Ok
	{
		return .Capacity_Missing;
	}
	half_depths: [3]f32 = {1, 1.25, 1.5};
	half_depth: f32 = half_depths[int(solid)];
	profile: [6]physics.Vector2 = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {}, {}};
	count: int = 4;
	#partial switch solid
	{
	case .Anisotropic_Box:
		profile = {{-1.5, -0.75}, {1.5, -0.75}, {1.5, 0.75}, {-1.5, 0.75}, {}, {}};
	case .Prism:
		profile = {{-1, -0.5}, {-0.5, -1.25}, {1, -0.5}, {1, 0.5}, {0.5, 1.25}, {-1, 0.5}};
		count = 6;
	}
	points: [12]physics.Vector3;
	ring: [6]physics.Vector3;
	area: f32;
	for point, index in profile[:count]
	{
		points[index] = {point.x, point.y, -half_depth};
		points[count + index] = {point.x, point.y, half_depth};
		ring[index] = {point.x, point.y, 0};
		next: physics.Vector2 = profile[(index + 1) % count];
		area += (point.x * next.y - point.y * next.x) * 0.5;
	}
	history.source.hull, status = cooking.cook_hull(&history.source.ctx, points[:2 * count]);
	if status != .Ok
	{
		return .Invalid_Argument;
	}
	history.source.slots[0] = &history.source.hull;
	description := physics.world_description_default();
	description.allocator, description.gravity = context.allocator, {};
	status = physics.world_init_with_allocation_scope(&history.world, description, .All_Owned);
	if status != .Ok
	{
		return .Invalid_World;
	}
	admitted := destruction.session_init(&history.session, {world=&history.world, allocator=context.allocator,
		worker_count=2, dispatcher=dispatcher, jobs_per_worker=256, bytes_per_worker=1 << 29});
	if admitted != .Ok
	{
		return admitted;
	}
	variant: f32 = f32(solid);
	pose := physics.pose({4 + variant, 6 - variant, -3 + 2 * variant},
		entasis_math.quaternion_from_axis_angle({0, 1, 0}, variant * 0.35));
	velocity := physics.velocity({0.45, -0.2, 0.35}, {-0.125, 0.1, 0.2});
	if route == .Cut
	{
		inertia, inertia_status := simulation.convex_hull_inertia(&history.source.hull.hull, 2);
		if inertia_status != .Ok
		{
			return .Invalid_Argument;
		}
		shape, shape_status := physics.shape_import_convex_hull(&history.world, &history.source.hull.hull);
		if shape_status != .Ok
		{
			return .Capacity_Missing;
		}
		body, body_status := physics.body_add(&history.world, physics.body_dynamic(shape, inertia, pose, velocity));
		if body_status != .Ok
		{
			_ = physics.shape_remove(&history.world, shape);
			return .Capacity_Missing;
		}
		history.root, admitted = destruction.session_register(&history.session, {geometry=&history.source.hull,
			body=body, ownership=.Transferred, material=physics.material_default()});
		if admitted != .Ok
		{
			_ = physics.body_remove(&history.world, body);
			_ = physics.shape_remove(&history.world, shape);
		}
		return admitted;
	}
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position.z, chunks[1].local_pose.position.z = -half_depth, half_depth;
	if route == .Member_Fracture
	{
		chunks[0].anchor = .World;
	}
	bonds: [1]destruction.Bond = {{a=0, b=1, area=area, normal={0, 0, 1}, strength=2 * area}};
	asset_status: destruction.Asset_Status;
	history.asset, asset_status = destruction.asset_create(&history.source.ctx,
		{chunks=chunks[:], bonds=bonds[:], shape_slots=history.source.slots[:]});
	if asset_status != .Ok
	{
		return .Invalid_Argument;
	}
	interfaces: [1]destruction.Bond_Interface = {{vertices=ring[:count]}};
	history.root, admitted = destruction.session_create_compound(&history.session, {asset=&history.asset,
		interfaces=interfaces[:], pose=pose, velocity=velocity, material=physics.material_default()});
	return admitted;
}

numerical_history_destroy :: proc(t: ^testing.T, history: ^Numerical_History)
{
	testing.expect_value(t, destruction.session_destroy(&history.session), destruction.Session_Status.Ok);
	if history.world != nil
	{
		testing.expect_value(t, physics.world_destroy(&history.world), physics.Status.Ok);
	}
	if history.asset.state == .Ready
	{
		testing.expect_value(t, destruction.asset_destroy(&history.asset), destruction.Asset_Status.Ok);
	}
	if history.source.hull.state == .Ready
	{
		testing.expect_value(t, cooking.cooked_hull_destroy(&history.source.hull), physics.Status.Ok);
	}
	if history.source.ctx.state == .Ready
	{
		testing.expect_value(t, cooking.cooking_context_destroy(&history.source.ctx), physics.Status.Ok);
	}
}

numerical_history_next :: proc "contextless" (state: ^u32) -> u32
{
	value: u32 = state^;
	value ~= value << 13;
	value ~= value >> 17;
	value ~= value << 5;
	state^ = value;
	return value;
}

numerical_history_projection :: proc "contextless" (
	geometry: destruction.Session_Geometry, normal: physics.Vector3, selected: destruction.Chunk_ID,
) -> (f64, f64)
{
	hull: ^cooking.Cooked_Hull = geometry.hull;
	lower, upper: f64 = math.F64_MAX, -math.F64_MAX;
	if hull != nil
	{
		for index in 0 ..< int(hull.hull.point_count)
		{
			point := physics.convex_hull_get_point(&hull.hull, index);
			dot := f64(normal.x) * f64(point.x) + f64(normal.y) * f64(point.y) + f64(normal.z) * f64(point.z);
			lower, upper = min(lower, dot), max(upper, dot);
		}
		return lower, upper;
	}
	for member in geometry.members
	{
		if selected != destruction.CHUNK_ID_NONE && selected != member
		{
			continue;
		}
		chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
		hull = geometry.asset.shape_slots[int(chunk.shape_slot)];
		for index in 0 ..< int(hull.hull.point_count)
		{
			point := physics.rigid_pose_transform(physics.convex_hull_get_point(&hull.hull, index), chunk.local_pose);
			relative := entasis_math.vector3_subtract(point, geometry.local_center);
			dot := f64(normal.x) * f64(relative.x) + f64(normal.y) * f64(relative.y) + f64(normal.z) * f64(relative.z);
			lower, upper = min(lower, dot), max(upper, dot);
		}
	}
	return lower, upper;
}

numerical_history_planes :: proc "contextless" (
	view: Numerical_History_View, phase: int, selected: destruction.Chunk_ID, seed: ^u32,
	planes: ^[6]cooking.Convex_Clip_Plane,
) -> int
{
	normal: physics.Vector3 = {1, 0, 0} if phase == 0 else {0, 1, 0};
	fraction: f64 = 0.5;
	if phase >= 2
	{
		angle: f32 = f32(i32(numerical_history_next(seed) % 21) - 10) * 0.025;
		slope: f32 = f32(i32(numerical_history_next(seed) % 13) - 6) * 0.015625;
		normal = entasis_math.vector3_normalize({math.cos(angle), math.sin(angle), slope});
		if numerical_history_next(seed) & 1 != 0
		{
			normal = {normal.y, normal.x, normal.z};
		}
		fraction = 0.38 + f64(numerical_history_next(seed) % 25) * 0.01;
	}
	lower, upper := numerical_history_projection(view.geometry, normal, selected);
	span: f64 = upper - lower;
	// keep some misses in the prescribed requests to exercise observation after
	// an admitted no-cut. the plane comes from the same current support span
	if phase == 2 || (phase > 2 && numerical_history_next(seed) % 7 == 0)
	{
		fraction = -0.25;
	}
	planes[0] = {normal=normal, offset=lower + span * fraction};
	if selected == destruction.CHUNK_ID_NONE
	{
		return 1;
	}
	across := entasis_math.vector3_normalize(entasis_math.vector3_cross({0, 0, 1}, normal));
	vertical := entasis_math.vector3_cross(normal, across);
	directions: [5]physics.Vector3 = {
		entasis_math.vector3_scale(normal, -1), across, entasis_math.vector3_scale(across, -1),
		vertical, entasis_math.vector3_scale(vertical, -1),
	};
	for direction, index in directions
	{
		lo, hi := numerical_history_projection(view.geometry, direction, selected);
		planes[index + 1] = {normal=direction, offset=hi + (hi - lo) * 0.25};
	}
	return 6;
}

// place three distinct convex combinations in the low-projection part of the
// current member. a prescribed miss keeps its original plane and all sites
numerical_history_sites :: proc "contextless" (
	geometry: destruction.Session_Geometry, member: destruction.Chunk_ID, plane: cooking.Convex_Clip_Plane,
) -> [3]physics.Vector3
{
	chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
	hull: ^physics.Convex_Hull = &geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
	pose: physics.Rigid_Pose = chunk.local_pose;
	pose.position = entasis_math.vector3_subtract(pose.position, geometry.local_center);
	minimum: f32 = math.F32_MAX;
	near: physics.Vector3;
	for index: int = 0; index < int(hull.point_count); index += 1
	{
		point: physics.Vector3 = physics.rigid_pose_transform(physics.convex_hull_get_point(hull, index), pose);
		projection: f32 = entasis_math.vector3_dot(point, plane.normal);
		if projection < minimum
		{
			near, minimum = point, projection;
		}
	}
	sites: [3]physics.Vector3;
	for &site, index in sites
	{
		point: physics.Vector3 = physics.rigid_pose_transform(physics.convex_hull_get_point(hull, index), pose);
		site = entasis_math.vector3_add(entasis_math.vector3_scale(near, 0.70),
			entasis_math.vector3_add(entasis_math.vector3_scale(point, 0.20), entasis_math.vector3_scale(pose.position, 0.10)));
	}
	return sites;
}

numerical_history_hull_matches :: proc "contextless" (a, b: ^physics.Convex_Hull) -> physics.Status
{
	if a.point_count != b.point_count ||
		!slice.equal(a.face_start_indices.memory[:int(a.face_start_indices.length)], b.face_start_indices.memory[:int(b.face_start_indices.length)]) ||
		!slice.equal(a.face_vertex_indices.memory[:int(a.face_vertex_indices.length)], b.face_vertex_indices.memory[:int(b.face_vertex_indices.length)])
	{
		return .Invalid_Description;
	}
	for index in 0 ..< int(a.point_count)
	{
		if physics.convex_hull_get_point(a, index) != physics.convex_hull_get_point(b, index)
		{
			return .Invalid_Description;
		}
	}
	return .Ok;
}

Numerical_History_Member_Geometry :: struct
{
	chunk: destruction.Chunk_ID,
	local_pose: physics.Rigid_Pose,
	points: []physics.Vector3,
	face_starts, face_indices: []i32,
}

numerical_history_member_pose :: proc "contextless" (
	chunk: destruction.Chunk, origin, center: physics.Vector3,
) -> physics.Rigid_Pose
{
	position: physics.Vector3 = entasis_math.vector3_subtract(entasis_math.vector3_subtract(chunk.local_pose.position, origin), center);
	return physics.pose(position, chunk.local_pose.orientation);
}

numerical_history_copy_member_geometry :: proc (
	chunk: destruction.Chunk_ID, local_pose: physics.Rigid_Pose, hull: ^physics.Convex_Hull,
) -> Numerical_History_Member_Geometry
{
	points: []physics.Vector3 = make([]physics.Vector3, int(hull.point_count));
	for &point, index in points
	{
		point = physics.convex_hull_get_point(hull, index);
	}
	return {
		chunk=chunk, local_pose=local_pose, points=points,
		face_starts=slice.clone(hull.face_start_indices.memory[:int(hull.face_start_indices.length)]),
		face_indices=slice.clone(hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)]),
	};
}

numerical_history_copy_geometry :: proc (geometry: destruction.Session_Geometry) -> []Numerical_History_Member_Geometry
{
	if geometry.hull != nil
	{
		snapshot: []Numerical_History_Member_Geometry = make([]Numerical_History_Member_Geometry, 1);
		snapshot[0] = numerical_history_copy_member_geometry(destruction.CHUNK_ID_NONE, physics.pose({}), &geometry.hull.hull);
		return snapshot;
	}
	snapshot: []Numerical_History_Member_Geometry = make([]Numerical_History_Member_Geometry, len(geometry.members));
	origin, center := destruction.component_geometry_frame(geometry.asset, geometry.members);
	for id, index in geometry.members
	{
		chunk: destruction.Chunk = geometry.asset.chunks[int(id)];
		pose: physics.Rigid_Pose = numerical_history_member_pose(chunk, origin, center);
		snapshot[index] = numerical_history_copy_member_geometry(id, pose, &geometry.asset.shape_slots[int(chunk.shape_slot)].hull);
	}
	return snapshot;
}

numerical_history_match_saved_member :: proc (
	t: ^testing.T, token: destruction.Fracture_Token, mode: destruction.Session_Execution,
	saved: Numerical_History_Member_Geometry, current_id: destruction.Chunk_ID,
	local_pose: physics.Rigid_Pose, hull: ^physics.Convex_Hull,
) -> physics.Status
{
	starts: []i32 = hull.face_start_indices.memory[:int(hull.face_start_indices.length)];
	indices: []i32 = hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)];
	if !testing.expectf(t, saved.local_pose == local_pose, "mode=%v token=%v member=%v→%v local pose saved=%v current=%v",
		mode, token, saved.chunk, current_id, saved.local_pose, local_pose) ||
		!testing.expectf(t, len(saved.points) == int(hull.point_count) && len(saved.face_starts) == len(starts) &&
			len(saved.face_indices) == len(indices),
			"mode=%v token=%v member=%v→%v geometry counts saved=%v current=%v",
			mode, token, saved.chunk, current_id, [3]int{len(saved.points), len(saved.face_starts), len(saved.face_indices)},
			[3]int{int(hull.point_count), len(starts), len(indices)})
	{
		return .Invalid_Description;
	}
	for point, index in saved.points
	{
		actual: physics.Vector3 = physics.convex_hull_get_point(hull, index);
		if !testing.expectf(t, actual == point, "mode=%v token=%v member=%v→%v point=%d saved=%v current=%v",
			mode, token, saved.chunk, current_id, index, point, actual)
		{
			return .Invalid_Description;
		}
	}
	for start, index in saved.face_starts
	{
		if !testing.expectf(t, starts[index] == start, "mode=%v token=%v member=%v→%v face start=%d saved=%v current=%v",
			mode, token, saved.chunk, current_id, index, start, starts[index])
		{
			return .Invalid_Description;
		}
	}
	for vertex, index in saved.face_indices
	{
		if !testing.expectf(t, indices[index] == vertex, "mode=%v token=%v member=%v→%v face vertex=%d saved=%v current=%v",
			mode, token, saved.chunk, current_id, index, vertex, indices[index])
		{
			return .Invalid_Description;
		}
	}
	return .Ok;
}

numerical_history_match_saved_geometry :: proc (
	t: ^testing.T, token: destruction.Fracture_Token, mode: destruction.Session_Execution,
	snapshot: []Numerical_History_Member_Geometry, current: destruction.Session_Geometry,
	revision: ^destruction.Asset_Revision,
) -> physics.Status
{
	if current.hull != nil
	{
		if !testing.expectf(t, len(snapshot) == 1 && snapshot[0].chunk == destruction.CHUNK_ID_NONE && revision == nil,
			"mode=%v token=%v changed geometry kind to a direct convex", mode, token)
		{
			return .Invalid_Description;
		}
		return numerical_history_match_saved_member(t, token, mode, snapshot[0], destruction.CHUNK_ID_NONE,
			physics.pose({}), &current.hull.hull);
	}
	if !testing.expectf(t, len(current.members) == len(snapshot) &&
		(revision == nil || current.asset == &revision.asset),
		"mode=%v token=%v current revision or member count differs: saved=%d current=%d",
		mode, token, len(snapshot), len(current.members))
	{
		return .Invalid_Description;
	}
	origin, center := destruction.component_geometry_frame(current.asset, current.members);
	for saved in snapshot
	{
		current_id: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
		matches: int;
		for id in current.members
		{
			parent: destruction.Chunk_ID = revision.chunk_parents[int(id)] if revision != nil else id;
			if parent == saved.chunk
			{
				current_id = id;
				matches += 1;
			}
		}
		if !testing.expectf(t, matches == 1, "mode=%v token=%v old member=%v current matches=%d",
			mode, token, saved.chunk, matches)
		{
			return .Invalid_Description;
		}
		chunk: destruction.Chunk = current.asset.chunks[int(current_id)];
		pose: physics.Rigid_Pose = numerical_history_member_pose(chunk, origin, center);
		status: physics.Status = numerical_history_match_saved_member(t, token, mode, saved, current_id, pose,
			&current.asset.shape_slots[int(chunk.shape_slot)].hull);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

// the snapshot index is the source revision's bond ID
Numerical_History_Bond_Health :: struct
{
	component_owner: destruction.Fracture_Token,
	health: f32,
}

numerical_history_component_bond :: proc "contextless" (
	view: destruction.Session_Component_View, bond: destruction.Bond,
) -> collections.Presence_Status
{
	members := view.geometry.members;
	return .Present if slice.contains(members, bond.a) && slice.contains(members, bond.b) else .Missing;
}

numerical_history_snapshot_health :: proc (
	t: ^testing.T, session: ^destruction.Session, tokens: []destruction.Fracture_Token,
	asset: ^destruction.Asset, snapshot: []Numerical_History_Bond_Health,
) -> physics.Status
{
	for token in tokens
	{
		view, status := destruction.session_component_view(session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expectf(t, view.geometry.asset == asset, "history components must share the source revision, token=%v", token)
		{
			return .Invalid_Description;
		}
		for bond, id in asset.bonds
		{
			if numerical_history_component_bond(view, bond) == .Present
			{
				snapshot[id] = {token, view.bond_health[id]};
			}
		}
	}
	return .Ok;
}

numerical_history_preserve_health :: proc (
	t: ^testing.T, session: ^destruction.Session, tokens: []destruction.Fracture_Token,
	snapshot: []Numerical_History_Bond_Health, change: destruction.Session_Change, mode: destruction.Session_Execution,
) -> (int, physics.Status)
{
	revision: ^destruction.Asset_Revision = change.asset_revision;
	comparisons: int;
	for token in tokens
	{
		if revision != nil && token == change.parent
		{
			continue;
		}
		view, status := destruction.session_component_view(session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expectf(t, revision == nil || view.geometry.asset == &revision.asset,
				"mode=%v sibling=%v is missing the current asset revision", mode, token)
		{
			return comparisons, .Invalid_Description;
		}
		for old, old_id in snapshot
		{
			if old.component_owner != token
			{
				continue;
			}
			current_id: int = old_id;
			if revision != nil
			{
				matches: int;
				for parent, id in revision.bond_parents
				{
					if parent == destruction.Bond_ID(old_id)
					{
						current_id = id;
						matches += 1;
					}
				}
				if !testing.expectf(t, matches == 1,
					"mode=%v sibling=%v old_bond=%d health=%v surviving_descendants=%d",
					mode, token, old_id, old.health, matches)
				{
					return comparisons, .Invalid_Description;
				}
			}
			bonds := view.geometry.asset.bonds;
			if !testing.expectf(t, current_id < len(bonds) && numerical_history_component_bond(view, bonds[current_id]) == .Present,
				"mode=%v component=%v old_bond=%d current_bond=%d lost component membership", mode, token, old_id, current_id)
			{
				return comparisons, .Invalid_Description;
			}
			actual: f32 = view.bond_health[current_id];
			if !testing.expectf(t, actual == old.health, "mode=%v component=%v old_bond=%d current_bond=%d health: old=%v current=%v",
				mode, token, old_id, current_id, old.health, actual)
			{
				return comparisons, .Invalid_Description;
			}
			comparisons += 1;
		}
	}
	return comparisons, .Ok;
}

numerical_history_pair_health :: proc (
	t: ^testing.T, histories: ^[2]Numerical_History, token: destruction.Fracture_Token,
) -> physics.Status
{
	caller, caller_status := destruction.session_component_view(&histories[0].session, token);
	mailbox, mailbox_status := destruction.session_component_view(&histories[1].session, token);
	if !testing.expect_value(t, caller_status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, mailbox_status, destruction.Session_Status.Ok)
	{
		return .Invalid_Description;
	}
	caller_bonds, mailbox_bonds := caller.geometry.asset.bonds, mailbox.geometry.asset.bonds;
	caller_count, mailbox_count: int;
	for bond, id in caller_bonds
	{
		if numerical_history_component_bond(caller, bond) == .Missing
		{
			continue;
		}
		if !testing.expectf(t, id < len(mailbox_bonds) && bond == mailbox_bonds[id] &&
			numerical_history_component_bond(mailbox, mailbox_bonds[id]) == .Present,
			"component=%v bond=%d differs in the paired execution modes", token, id)
		{
			return .Invalid_Description;
		}
		if !testing.expectf(t, caller.bond_health[id] == mailbox.bond_health[id],
			"component=%v bond=%d health: Caller=%v Mailbox=%v", token, id, caller.bond_health[id], mailbox.bond_health[id])
		{
			return .Invalid_Description;
		}
		caller_count += 1;
	}
	for bond in mailbox_bonds
	{
		if numerical_history_component_bond(mailbox, bond) == .Present
		{
			mailbox_count += 1;
		}
	}
	if !testing.expect_value(t, mailbox_count, caller_count)
	{
		return .Invalid_Description;
	}
	return .Ok;
}

numerical_history_view :: proc (
	t: ^testing.T, h: ^Numerical_History, token: destruction.Fracture_Token,
) -> (Numerical_History_View, physics.Status)
{
	body, body_status := destruction.session_body(&h.session, token);
	identity, identity_status := destruction.session_body_identity(&h.session, body);
	geometry, geometry_status := destruction.session_geometry(&h.session, token);
	state, native_status := physics.body_get(&h.world, body);
	bounds, bounds_status := physics.body_bounds(&h.world, body);
	if !testing.expectf(t, body_status == .Ok && identity_status == .Ok && identity == token &&
		geometry_status == .Ok && native_status == .Ok && bounds_status == .Ok,
		"live token=%v route=%v resolved=%v geometry=%v body=%v bounds=%v",
		token, body_status, identity_status, geometry_status, native_status, bounds_status)
	{
		return {}, .Invalid_Argument;
	}
	if !testing.expect(t, simulation.constraint_positive_finite(geometry.mass) == .Present &&
		simulation.constraint_vector3_finite(state.pose.position) == .Present &&
		simulation.constraint_vector3_finite(bounds.min) == .Present &&
		simulation.constraint_vector3_finite(bounds.max) == .Present)
	{
		return {}, .Invalid_Description;
	}
	if geometry.hull != nil
	{
		hull, borrow := physics.shape_borrow_typed(&h.world, state.collidable.shape, physics.Convex_Hull);
		if !testing.expect_value(t, borrow, physics.Status.Ok) ||
			!testing.expect_value(t, numerical_history_hull_matches(hull, &geometry.hull.hull), physics.Status.Ok)
		{
			return {}, .Invalid_Description;
		}
	}
	else
	{
		view, view_status := destruction.session_component_view(&h.session, token);
		if !testing.expect_value(t, view_status, destruction.Session_Status.Ok)
		{
			return {}, .Invalid_Description;
		}
		origin, center := destruction.component_geometry_frame(geometry.asset, geometry.members);
		if len(geometry.members) == 1
		{
			// a centered singleton with identity local rotation stages as a hull
			chunk: destruction.Chunk = geometry.asset.chunks[int(geometry.members[0])];
			hull, borrow := physics.shape_borrow_typed(&h.world, state.collidable.shape, physics.Convex_Hull);
			if !testing.expect_value(t, borrow, physics.Status.Ok) ||
				!testing.expect_value(t, numerical_history_member_pose(chunk, origin, center), physics.pose({})) ||
				!testing.expect_value(t, numerical_history_hull_matches(hull, &geometry.asset.shape_slots[int(chunk.shape_slot)].hull), physics.Status.Ok)
			{
				return {}, .Invalid_Description;
			}
		}
		else
		{
			compound, borrow := physics.shape_borrow_typed(&h.world, state.collidable.shape, physics.Compound);
			if !testing.expect_value(t, borrow, physics.Status.Ok) ||
				!testing.expect_value(t, int(compound.children.length), len(geometry.members))
			{
				return {}, .Invalid_Description;
			}
			for member, index in geometry.members
			{
				chunk := geometry.asset.chunks[int(member)];
				registered := compound.children.memory[index];
				hull, child_status := physics.shape_borrow_typed(&h.world, registered.shape_index, physics.Convex_Hull);
				pose: physics.Rigid_Pose = numerical_history_member_pose(chunk, origin, center);
				if !testing.expect_value(t, child_status, physics.Status.Ok) ||
					!testing.expect_value(t, numerical_history_hull_matches(hull, &geometry.asset.shape_slots[int(chunk.shape_slot)].hull), physics.Status.Ok) ||
					!testing.expect_value(t, registered.local_position, pose.position) ||
					!testing.expect_value(t, registered.local_orientation, pose.orientation)
				{
					return {}, .Invalid_Description;
				}
			}
		}

		for bond, index in geometry.asset.bonds
		{
			if numerical_history_component_bond(view, bond) == .Missing
			{
				continue;
			}
			health: f32 = view.bond_health[index];
			if !testing.expect(t, health >= 0 && health <= bond.strength && len(view.interfaces[index].vertices) >= 3)
			{
				return {}, .Invalid_Description;
			}
		}
	}
	if state.local_inertia.inverse_mass == 0
	{
		if !testing.expect_value(t, state.local_inertia, physics.Body_Inertia{})
		{
			return {}, .Invalid_Description;
		}
	}
	else if !testing.expect(t, abs(1 / state.local_inertia.inverse_mass - geometry.mass) <= 1e-5 * geometry.mass) ||
		!testing.expect_value(t, physics.compound_mass_tensor_validate(state.local_inertia.inverse_inertia_tensor), physics.Status.Ok)
	{
		return {}, .Invalid_Description;
	}
	return {body=body, state=state, bounds=bounds, geometry=geometry}, .Ok;
}

numerical_history_match_views :: proc(t: ^testing.T, caller, mailbox: Numerical_History_View) -> physics.Status
{
	left, right := caller.geometry, mailbox.geometry;
	if !testing.expect(t, caller.state.pose == mailbox.state.pose && caller.state.velocity == mailbox.state.velocity &&
		caller.state.local_inertia == mailbox.state.local_inertia && caller.bounds == mailbox.bounds &&
		left.mass == right.mass && left.local_center == right.local_center && left.depth == right.depth &&
		slice.equal(left.members, right.members))
	{
		return .Invalid_Description;
	}
	if left.hull != nil
	{
		return numerical_history_hull_matches(&left.hull.hull, &right.hull.hull);
	}
	for member in left.members
	{
		one, two := left.asset.chunks[int(member)], right.asset.chunks[int(member)];
		if one != two ||
			numerical_history_hull_matches(&left.asset.shape_slots[int(one.shape_slot)].hull,
				&right.asset.shape_slots[int(two.shape_slot)].hull) != .Ok
		{
			return .Invalid_Description;
		}
	}
	return .Ok;
}

numerical_history_jobs :: proc "contextless" (session: ^destruction.Session) -> ([2]int, [2]u64)
{
	count: [2]int;
	bytes: [2]u64;
	for lane in 0 ..< len(count)
	{
		worker := &session.workers.memory[lane].fracture;
		count[lane], bytes[lane] = worker.job_count, worker.reserved_bytes;
	}
	return count, bytes;
}

numerical_history_run :: proc (
	t: ^testing.T, route: destruction.Session_Operation, solid: Numerical_History_Solid, started: time.Tick,
	partition: Numerical_History_Partition = .Single,
) -> (history_status: physics.Status)
{
	histories: [2]Numerical_History;
	dispatcher: threading.Thread_Dispatcher;
	if !testing.expect_value(t, threading.thread_dispatcher_initialize_with_allocator(&dispatcher, 2, context.allocator, 128),
		threading.Threading_Status.Ok)
	{
		return .Capacity_Missing;
	}
	defer testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
	defer for &history in histories
	{
		numerical_history_destroy(t, &history);
	}
	for &history in histories
	{
		if !testing.expect_value(t, numerical_history_init(&history, route, solid, &dispatcher), destruction.Session_Status.Ok)
		{
			return .Invalid_Argument;
		}
	}
	tokens: [NUMERICAL_HISTORY_CAPACITY]destruction.Fracture_Token;
	tokens[0] = histories[0].root;
	live, recut: int = 1, 0;
	seeds: [3]u32 = NUMERICAL_HISTORY_SEEDS;
	seed: u32 = seeds[int(solid)];
	random: u32 = seed;
	outcomes: [cooking.Cut_Outcome]int;
	compound_prelude_bonds, compound_prelude_geometries, no_cut_source_geometries: [2]int;
	limits: destruction.Fracture_Limits = {points=512, faces=512, indices=4096, cut_depth=24,
		fragments=9, output_bytes=1 << 26, working_bytes=1 << 28};
	modes: [2]destruction.Session_Execution = {.Caller, .Mailbox};
	for ordinal in 0 ..< NUMERICAL_HISTORY_REQUESTS
	{
		if !testing.expect(t, time.tick_since(started) <= 60 * time.Second)
		{
			return .Capacity_Missing;
		}
		target: int = int(numerical_history_next(&random) % u32(live)) if ordinal >= 2 else recut;
		member: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
		if route == .Member_Fracture
		{
			for offset in 0 ..< live
			{
				candidate: int = (target + offset) % live;
				geometry, status := destruction.session_geometry(&histories[0].session, tokens[candidate]);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok)
				{
					return .Invalid_Description;
				}
				chunk_start: int = int(numerical_history_next(&random) % u32(len(geometry.members)));
				for chunk_offset in 0 ..< len(geometry.members)
				{
					chunk_index: int = (chunk_start + chunk_offset) % len(geometry.members);
					chunk: destruction.Chunk_ID = geometry.members[chunk_index];
					if geometry.asset.chunks[int(chunk)].anchor == .Free
					{
						target, member = candidate, chunk;
						break;
					}
				}
				if member != destruction.CHUNK_ID_NONE
				{
					break;
				}
			}
			if !testing.expect(t, member != destruction.CHUNK_ID_NONE)
			{
				return .Invalid_Description;
			}
		}
		before: [2][NUMERICAL_HISTORY_CAPACITY]Numerical_History_View;
		saved_geometry: [2][NUMERICAL_HISTORY_CAPACITY][]Numerical_History_Member_Geometry;
		defer for &lane_geometry in saved_geometry
		{
			for snapshot in lane_geometry
			{
				for member in snapshot
				{
					delete(member.points);
					delete(member.face_starts);
					delete(member.face_indices);
				}
				delete(snapshot);
			}
		}
		for lane in 0 ..< len(histories)
		{
			for token, index in tokens[:live]
			{
				status: physics.Status;
				before[lane][index], status = numerical_history_view(t, &histories[lane], token);
				if status != .Ok
				{
					return status;
				}
				saved_geometry[lane][index] = numerical_history_copy_geometry(before[lane][index].geometry);
			}
		}
		planes: [6]cooking.Convex_Clip_Plane;
		plane_count := numerical_history_planes(before[0][target], ordinal, member, &random, &planes);
		interior: [3]physics.Vector3;
		sites: []physics.Vector3;
		if partition == .Multiple
		{
			interior = numerical_history_sites(before[0][target].geometry, member, planes[0]);
			sites = interior[:];
		}
		changes: [2]destruction.Session_Change;
		defer if history_status != .Ok
		{
			fmt.eprintfln("native fracture route=%v partition=%v solid=%v seed=%08x request=%d tick=0 member=%d planes=%v sites=%v Caller=%v/%v/%v Mailbox=%v/%v/%v",
				route, partition, solid, seed, ordinal, member, planes[:plane_count], sites,
				changes[0].publication.status, changes[0].cut_status, changes[0].cook_rejection,
				changes[1].publication.status, changes[1].cut_status, changes[1].cook_rejection);
		}
		old_jobs: [2][2]int;
		old_bytes: [2][2]u64;
		old_slots: [2]int;
		old_health: [2][]Numerical_History_Bond_Health;
		defer for snapshot in old_health
		{
			delete(snapshot);
		}
		result: cooking.Cut_Outcome;
		for mode, lane in modes
		{
			session := &histories[lane].session;
			old_jobs[lane], old_bytes[lane] = numerical_history_jobs(session);
			old_slots[lane] = session.object_count;
			if route != .Cut
			{
				asset := before[lane][target].geometry.asset;
				old_health[lane] = make([]Numerical_History_Bond_Health, len(asset.bonds));
				if numerical_history_snapshot_health(t, session, tokens[:live], asset, old_health[lane]) != .Ok
				{
					return .Invalid_Description;
				}
			}
			sequence: u64;
			admission: destruction.Session_Status;
			if route == .Member_Fracture
			{
				sequence, admission = destruction.session_submit_member_fracture(session, tokens[target],
					{chunk=member, planes=planes[:plane_count], plane_id=u64(ordinal + 1), cohesion_strength_per_area=16, interior_sites=sites}, limits);
			}
			else
			{
				sequence, admission = destruction.session_submit_cut(session, tokens[target], planes[0], u64(ordinal + 1), limits);
			}
			execute, commit: destruction.Session_Status = .Pending, .Pending;
			written: int;
			if admission == .Ok
			{
				execute = destruction.session_execute(session, mode);
				if execute == .Ok
				{
					written, commit = destruction.session_commit(session, 1);
				}
			}
			if !testing.expectf(t, admission == .Ok && execute == .Ok && commit == .Ok && written == 1,
				"route=%v solid=%v seed=%08x request=%d tick=0 mode=%v member=%d planes=%v admission=%v execute=%v commit=%v",
				route, solid, seed, ordinal, mode, member, planes[:plane_count], admission, execute, commit)
			{
				return .Invalid_Description;
			}
			change := destruction.session_changes(session)[0];
			changes[lane] = change;
			outcome := destruction.session_change_outcome(change);
			if !testing.expectf(t, change.sequence == sequence && change.operation == route && change.parent == tokens[target] &&
				outcome != .Failed && (ordinal >= 2 || outcome == .Complete),
				"route=%v solid=%v seed=%08x request=%d tick=0 mode=%v member=%d planes=%v outcome=%v published=%v cut=%v clip=%v cook=%v reason=%v bond=%v asset=%v",
				route, solid, seed, ordinal, mode, member, planes[:plane_count], outcome, change.publication.status,
				change.cut_status, change.clip_status, change.cook_status, change.cook_rejection, change.bond_status, change.asset_update_status)
			{
				return .Invalid_Description;
			}
			if lane == 0
			{
				result = outcome;
			}
			else if !testing.expect(t, outcome == result && change.publication.state == changes[0].publication.state &&
				change.publication.status == changes[0].publication.status && change.cut_status == changes[0].cut_status &&
				change.clip_status == changes[0].clip_status && change.cook_status == changes[0].cook_status &&
				change.cook_rejection == changes[0].cook_rejection && change.bond_status == changes[0].bond_status &&
				change.asset_update_status == changes[0].asset_update_status && slice.equal(change.children, changes[0].children) &&
				slice.equal(change.fracture_chips, changes[0].fracture_chips))
			{
				return .Invalid_Description;
			}
			if outcome != .Complete
			{
				if !testing.expect(t, len(change.children) == 0 && change.output == nil)
				{
					return .Invalid_Description;
				}
				refused, status := numerical_history_view(t, &histories[lane], tokens[target]);
				if !testing.expect(t, status == .Ok && refused.geometry.hull == before[lane][target].geometry.hull &&
					refused.geometry.asset == before[lane][target].geometry.asset)
				{
					return .Invalid_Description;
				}
			}
			else
			{
				if partition == .Multiple && ordinal == 0 &&
					!testing.expect(t, len(change.fracture_chips) == 3 && change.fracture_chip == (destruction.Fracture_Token{}))
				{
					return .Invalid_Description;
				}
				_, parent_status := destruction.session_body(session, tokens[target]);
				if !testing.expect(t, parent_status == .Stale && len(change.children) >= 2 && change.output != nil &&
					int(change.output.fragment_count) == len(change.children))
				{
					return .Invalid_Description;
				}
				mass: f32;
				for child, index in change.children
				{
					view, status := numerical_history_view(t, &histories[lane], child);
					if !testing.expect(t, status == .Ok && view.body == change.output.fragments[index].body)
					{
						return .Invalid_Description;
					}
					mass += view.geometry.mass;
				}
				source_mass: f32 = before[lane][target].geometry.mass;
				if !testing.expect(t, abs(mass - source_mass) <= 1e-5 * max(1, source_mass))
				{
					return .Invalid_Description;
				}
			}
		}
		if route != .Cut
		{
			for mode, lane in modes
			{
				if result == .Complete && !testing.expect(t, changes[lane].asset_revision != nil)
				{
					return .Invalid_Description;
				}
				compared, status := numerical_history_preserve_health(t, &histories[lane].session, tokens[:live],
					old_health[lane], changes[lane], mode);
				if status != .Ok
				{
					return status;
				}
				if route == .Compound_Cut && ordinal == 1
				{
					if !testing.expectf(t, compared > 0, "compound prelude left no sibling bond to compare in %v", mode)
					{
						return .Invalid_Description;
					}
					compound_prelude_bonds[lane] = compared;
				}
			}
			for token, index in tokens[:live]
			{
				if index == target && result == .Complete
				{
					continue;
				}
				if numerical_history_pair_health(t, &histories, token) != .Ok
				{
					return .Invalid_Description;
				}
			}
			for child in changes[0].children
			{
				if numerical_history_pair_health(t, &histories, child) != .Ok
				{
					return .Invalid_Description;
				}
			}
		}
		if ordinal == 2 && !testing.expectf(t, result == .No_Cut, "third request must exercise the no-cut geometry comparison")
		{
			return .Invalid_Description;
		}
		for mode, lane in modes
		{
			for token, index in tokens[:live]
			{
				if index == target && result == .Complete
				{
					continue;
				}
				current, status := numerical_history_view(t, &histories[lane], token);
				if status != .Ok
				{
					return status;
				}
				status = numerical_history_match_saved_geometry(t, token, mode, saved_geometry[lane][index],
					current.geometry, changes[lane].asset_revision);
				if status != .Ok
				{
					return status;
				}
				if route == .Compound_Cut && ordinal == 1
				{
					compound_prelude_geometries[lane] += 1;
				}
				if ordinal == 2 && index == target
				{
					no_cut_source_geometries[lane] += 1;
				}
			}
			if route == .Compound_Cut && ordinal == 1 && !testing.expectf(t, compound_prelude_geometries[lane] > 0,
				"compound prelude left no sibling geometry to compare in %v", mode)
			{
				return .Invalid_Description;
			}
			if ordinal == 2 && !testing.expectf(t, no_cut_source_geometries[lane] == 1,
				"no-cut witness did not compare the source geometry in %v", mode)
			{
				return .Invalid_Description;
			}
		}
		// the committed child spans are borrowed until acknowledgment
		children: [NUMERICAL_HISTORY_CAPACITY]destruction.Fracture_Token;
		child_count: int = len(changes[0].children);
		for child, index in changes[0].children
		{
			children[index] = child;
		}
		for &history, lane in histories
		{
			session := &history.session;
			if !testing.expect_value(t, destruction.session_acknowledge_changes(session), destruction.Session_Status.Ok) ||
				!testing.expect(t, !destruction.session_has_outstanding_requests(session) && session.queued == 0 &&
					len(destruction.session_changes(session)) == 0)
			{
				return .Invalid_Description;
			}
			if result != .Complete
			{
				count, bytes := numerical_history_jobs(session);
				if !testing.expect(t, count == old_jobs[lane] && bytes == old_bytes[lane] && session.object_count == old_slots[lane])
				{
					return .Invalid_Description;
				}
			}
		}
		outcomes[result] += 1;
		for token, index in tokens[:live]
		{
			if index == target && result == .Complete
			{
				continue;
			}
			for lane in 0 ..< len(histories)
			{
				after, status := numerical_history_view(t, &histories[lane], token);
				previous := before[lane][index];
				if !testing.expect(t, status == .Ok && after.body == previous.body && after.state == previous.state &&
					after.bounds == previous.bounds && after.geometry.mass == previous.geometry.mass && after.geometry.depth == previous.geometry.depth)
				{
					return .Invalid_Description;
				}
			}
		}
		if result == .Complete
		{
			first: int = live - 1;
			tokens[target] = tokens[first];
			tokens[first] = children[0];
			for child in children[1:child_count]
			{
				tokens[live] = child;
				live += 1;
			}
			recut = first;
			for child, index in tokens[first:live]
			{
				a, a_status := numerical_history_view(t, &histories[0], child);
				b, b_status := numerical_history_view(t, &histories[1], child);
				if !testing.expect(t, a_status == .Ok && b_status == .Ok) ||
					!testing.expect_value(t, numerical_history_match_views(t, a, b), physics.Status.Ok)
				{
					return .Invalid_Description;
				}
				if ordinal == 0 && route == .Member_Fracture && a.state.local_inertia.inverse_mass == 0
				{
					recut = first + index;
				}
			}
		}
	}
	testing.expect(t, outcomes[.Complete] >= 2 && outcomes[.No_Cut] > 0);
	fmt.printfln("native fracture route=%v partition=%v solid=%v seed=%08x requests_per_mode=%d complete=%d no_cut=%d numerical_refusal=%d compound_prelude_bonds=%v compound_prelude_geometries=%v no_cut_source_geometries=%v",
		route, partition, solid, seed, NUMERICAL_HISTORY_REQUESTS, outcomes[.Complete], outcomes[.No_Cut], outcomes[.Numerical_Refusal],
		compound_prelude_bonds, compound_prelude_geometries, no_cut_source_geometries);
	return .Ok;
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_fracture_seeded_histories_preserve_outcomes_and_ownership :: proc(t: ^testing.T)
	{
		started: time.Tick = time.tick_now();
		for route in ([3]destruction.Session_Operation{.Cut, .Compound_Cut, .Member_Fracture})
		{
			for solid in Numerical_History_Solid
			{
				if !testing.expectf(t, numerical_history_run(t, route, solid, started) == .Ok,
					"seeded fracture history route=%v solid=%v", route, solid)
				{
					return;
				}
			}
		}
		for solid in Numerical_History_Solid
		{
			if !testing.expectf(t, numerical_history_run(t, .Member_Fracture, solid, started, .Multiple) == .Ok,
				"seeded multiple-leaf member fracture solid=%v", solid)
			{
				return;
			}
		}
		testing.expect(t, time.tick_since(started) <= 60 * time.Second);
	}
}
