package destruction_tests

import "core:mem"
import "core:fmt"
import collections "entasis:collections"
import destruction "entasis:destruction"
import "core:testing"
import physics "entasis:physics"
import cooking "entasis:cooking"
import memory "entasis:memory"
import simulation "entasis:internal/simulation"

current_material_test_binary :: proc (
	t: ^testing.T, f: ^Revision_Lifecycle_Fixture, token: destruction.Fracture_Token, axis: physics.Vector3,
) -> ([2]destruction.Fracture_Token, destruction.Session_Status)
{
	_, status := destruction.session_submit_cut(&f.session, token, {normal=axis}, f.session.sequence + 1, jobs_test_limits());
	if status != .Ok
	{
		return {}, status;
	}
	status = member_fracture_test_execute(&f.session);
	if status != .Ok
	{
		return {}, status;
	}
	change := destruction.session_changes(&f.session)[0];
	if !testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.Complete) ||
		!testing.expect_value(t, len(change.children), 2)
	{
		return {}, .Invalid_Argument;
	}
	children: [2]destruction.Fracture_Token = {change.children[0], change.children[1]};
	return children, destruction.session_acknowledge_changes(&f.session);
}

current_material_test_survivor :: proc (
	t: ^testing.T, f: ^Revision_Lifecycle_Fixture, token: destruction.Fracture_Token, body: physics.Body_Handle,
	state: physics.Body_State, health: f32, saved: []Numerical_History_Member_Geometry,
	origins: []destruction.Chunk_ID, identities: []destruction.Session_Shape_Identity,
) -> destruction.Session_Status
{
	view, status := destruction.session_component_view(&f.session, token);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, view.body, body)
	{
		return .Stale;
	}
	actual, actual_status := physics.body_get(&f.world, body);
	if !testing.expect_value(t, actual_status, physics.Status.Ok) || !testing.expect_value(t, actual.pose, state.pose) ||
		!testing.expect_value(t, actual.collidable.shape, state.collidable.shape) || !testing.expect_value(t, actual.velocity, state.velocity) ||
		!testing.expect_value(t, actual.local_inertia, state.local_inertia) || !testing.expect_value(t, len(view.geometry.members), len(saved))
	{
		return .Invalid_World;
	}
	geometry := view.geometry;
	origin, center := destruction.component_geometry_frame(geometry.asset, geometry.members);
	for member, index in geometry.members
	{
		chunk := geometry.asset.chunks[int(member)];
		if !testing.expect_value(t, geometry.authored_chunk_ids[int(member)], origins[index]) ||
			!testing.expect_value(t, geometry.slot_identities[int(chunk.shape_slot)], identities[index]) ||
			numerical_history_match_saved_member(t, token, .Caller, saved[index], member,
				numerical_history_member_pose(chunk, origin, center), &geometry.asset.shape_slots[int(chunk.shape_slot)].hull) != .Ok
		{
			return .Invalid_Argument;
		}
	}
	bonds: int;
	for bond, i in geometry.asset.bonds
	{
		if view.component_by_chunk[int(bond.a)] == view.component && view.component_by_chunk[int(bond.b)] == view.component
		{
			if !testing.expect_value(t, view.bond_health[i], health)
			{
				return .Invalid_Argument;
			}
			bonds += 1;
		}
	}
	return .Ok if bonds == 1 else .Invalid_Argument;
}

current_material_test_replace_interfaces :: proc (
	t: ^testing.T, session: ^destruction.Session, token: destruction.Fracture_Token, expected: destruction.Session_Status,
) -> destruction.Session_Status
{
	view, status := destruction.session_component_view(session, token);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect(t, len(view.interfaces) > 0)
	{
		return .Invalid_Argument;
	}
	update := make([]destruction.Bond_Interface, len(view.interfaces));
	defer delete(update);
	for interface, bond in view.interfaces
	{
		if !testing.expect_value(t, interface.numerics, destruction.Cut_Bond_Numerics.Binary)
		{
			return .Invalid_Argument;
		}
		update[bond] = {vertices=interface.vertices, numerics=.Partition};
	}
	if !testing.expect_value(t, destruction.session_set_bond_interfaces(session, token, update), expected)
	{
		return .Invalid_Argument;
	}
	view, status = destruction.session_component_view(session, token);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, len(view.interfaces), len(update))
	{
		return .Invalid_Argument;
	}
	mode: destruction.Cut_Bond_Numerics = .Partition if expected == .Ok else .Binary;
	for interface in view.interfaces
	{
		if !testing.expect_value(t, interface.numerics, mode)
		{
			return .Invalid_Argument;
		}
	}
	return .Ok;
}

current_material_test_component_remap :: proc (t: ^testing.T, f: ^Revision_Lifecycle_Fixture) -> destruction.Session_Status
{
	damage: [1]destruction.Session_Damage = {{bond=0, amount=2}};
	_, status := destruction.session_submit_damage(&f.session, f.root, damage[:]);
	if status != .Ok || member_fracture_test_execute(&f.session) != .Ok || destruction.session_acknowledge_changes(&f.session) != .Ok
	{
		return .Invalid_Argument;
	}
	first, first_status := current_material_test_binary(t, f, f.root, {1, 0, 0});
	if first_status != .Ok
	{
		return first_status;
	}
	second, second_status := current_material_test_binary(t, f, first[0], {0, 1, 0});
	if second_status != .Ok
	{
		return second_status;
	}
	low, _ := destruction.session_component_view(&f.session, second[0]);
	high, _ := destruction.session_component_view(&f.session, first[1]);
	if !testing.expect(t, low.component < high.component && len(high.geometry.members) == 2)
	{
		return .Invalid_Argument;
	}
	high_body := high.body;
	previous_component := high.component;
	if physics.body_set_velocity(&f.world, high_body, {linear={2, -1, 3}, angular={1, 2, 0}}) != .Ok
	{
		return .Invalid_World;
	}
	state, _ := physics.body_get(&f.world, high_body);
	snapshot := numerical_history_copy_geometry(high.geometry);
	defer
	{
		for member in snapshot
		{
			delete(member.points);
			delete(member.face_starts);
			delete(member.face_indices);
		}
		delete(snapshot);
	}
	origins: [2]destruction.Chunk_ID;
	identities: [2]destruction.Session_Shape_Identity;
	for member, i in high.geometry.members
	{
		origins[i] = high.geometry.authored_chunk_ids[int(member)];
		identities[i] = high.geometry.slot_identities[int(high.geometry.asset.chunks[int(member)].shape_slot)];
	}
	health: f32;
	for bond, i in high.geometry.asset.bonds
	{
		if high.component_by_chunk[int(bond.a)] == high.component && high.component_by_chunk[int(bond.b)] == high.component
		{
			health = high.bond_health[i];
		}
	}
	low_state, _ := physics.body_get(&f.world, low.body);
	blocker, blocker_status := physics.body_add(&f.world, low_state);
	if blocker_status != .Ok
	{
		return .Invalid_World;
	}
	defer if blocker != physics.body_handle_invalid()
	{
		_ = physics.body_remove(&f.world, blocker);
	}
	sleep: [1]physics.Body_Handle = {low.body};
	if physics.bodies_sleep_group(&f.world, sleep[:]) != .Ok ||
		destruction.session_prepare_material_clear(&f.session, second[:1]) != .Ok ||
		current_material_test_replace_interfaces(t, &f.session, first[1], .Busy) != .Ok ||
		!testing.expect_value(t, destruction.session_unregister(&f.session, second[0]), destruction.Session_Status.Cleanup_Blocked) ||
		!testing.expect_value(t, destruction.session_finish_material_clear(&f.session), destruction.Session_Status.Ok) ||
		current_material_test_replace_interfaces(t, &f.session, first[1], .Ok) != .Ok
	{
		return .Cleanup_Blocked;
	}
	retiring := session_test_identity_object(&f.session, second[0]);
	if !testing.expect(t, retiring != nil && retiring.body == physics.body_handle_invalid() &&
		retiring.cluster.mapping.entries[int(retiring.component)].owned_shape == low_state.collidable.shape)
	{
		return .Invalid_World;
	}
	remapped, _ := destruction.session_component_view(&f.session, first[1]);
	if !testing.expect(t, remapped.component < previous_component) ||
		current_material_test_survivor(t, f, first[1], high_body, state, health, snapshot, origins[:], identities[:]) != .Ok
	{
		return .Invalid_Argument;
	}
	children, recut_status := current_material_test_binary(t, f, second[1], {1, 0, 0});
	if recut_status != .Ok || current_material_test_survivor(t, f, first[1], high_body, state, health, snapshot, origins[:], identities[:]) != .Ok
	{
		return .Invalid_Argument;
	}
	if destruction.session_unregister(&f.session, second[0]) != .Cleanup_Blocked || physics.body_remove(&f.world, blocker) != .Ok
	{
		return .Cleanup_Blocked;
	}
	blocker = physics.body_handle_invalid();
	for token in ([4]destruction.Fracture_Token{second[0], first[1], children[0], children[1]})
	{
		if destruction.session_unregister(&f.session, token) != .Ok
		{
			return .Cleanup_Blocked;
		}
	}
	return .Ok;
}

current_material_test_member :: proc (
	t: ^testing.T, f: ^Revision_Lifecycle_Fixture, token: destruction.Fracture_Token, origin: destruction.Chunk_ID,
) -> (chip, remaining: destruction.Fracture_Token, status: destruction.Session_Status)
{
	geometry, resolved := destruction.session_geometry(&f.session, token);
	if resolved != .Ok
	{
		return {}, {}, resolved;
	}
	selected: destruction.Chunk_ID = destruction.CHUNK_ID_NONE;
	for member in geometry.members
	{
		if geometry.authored_chunk_ids[int(member)] == origin
		{
			selected = member;
			break;
		}
	}
	if selected == destruction.CHUNK_ID_NONE
	{
		return {}, {}, .Stale;
	}
	planes: [4]cooking.Convex_Clip_Plane = {
		{normal={1, 0, 0}, offset=0.4}, {normal={-1, 0, 0}, offset=4},
		{normal={0, 1, 0}, offset=4}, {normal={0, 0, -1}, offset=4},
	};
	member_fracture_test_planes(&f.session, token, planes[:]);
	_, status = destruction.session_submit_member_fracture(&f.session, token, {chunk=selected, planes=planes[:],
		plane_id=f.session.sequence + 1, cohesion_strength_per_area=4}, member_fracture_test_limits());
	if status != .Ok
	{
		return {}, {}, status;
	}
	status = member_fracture_test_execute(&f.session);
	if status != .Ok
	{
		return {}, {}, status;
	}
	change := destruction.session_changes(&f.session)[0];
	if !testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.Complete) ||
		!testing.expect_value(t, len(change.children), 2) || !testing.expect_value(t, len(change.fracture_chips), 1)
	{
		return {}, {}, .Invalid_Argument;
	}
	chip = change.fracture_chip;
	remaining = change.children[1] if change.children[0] == chip else change.children[0];
	status = destruction.session_acknowledge_changes(&f.session);
	return;
}

current_material_test_settle :: proc (world: ^physics.World, body: physics.Body_Handle) -> physics.Status
{
	status := physics.body_set_activity(world, body, physics.body_activity(0.2, 1));
	for _ in 0 ..< 32
	{
		if status != .Ok
		{
			return status;
		}
		status = physics.world_step(world, 1.0/60.0);
		if status != .Ok
		{
			return status;
		}
		sleeping, inspected := physics.body_is_sleeping(world, body);
		if inspected != .Ok || sleeping
		{
			return inspected;
		}
	}
	return .Invalid_Description;
}

current_material_test_hierarchy_clear :: proc (t: ^testing.T, f: ^Revision_Lifecycle_Fixture)
{
	chunks: [3]destruction.Chunk = {asset_test_chunk(), f.asset.chunks[0], f.asset.chunks[1]};
	chunks[0].support = .None;
	chunks[1].parent, chunks[2].parent = 0, 0;
	bonds: [1]destruction.Bond = {f.asset.bonds[0]};
	bonds[0].a, bonds[0].b = 1, 2;
	asset := new(destruction.Asset);
	defer free(asset);
	created: destruction.Asset_Status;
	asset^, created = destruction.asset_create(&f.source.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=f.source.slots[:]});
	if !testing.expect_value(t, created, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, destruction.asset_destroy(asset), destruction.Asset_Status.Ok);
	defer testing.expect_value(t, destruction.session_destroy(&f.session), destruction.Session_Status.Ok);
	root, status := destruction.session_create_compound(&f.session, {asset=asset, pose=physics.pose({}), material=physics.material_default()});
	if !testing.expect_value(t, status, destruction.Session_Status.Ok)
	{
		return;
	}
	damage: [1]destruction.Session_Damage = {{bond=0, amount=bonds[0].strength}};
	_, status = destruction.session_submit_damage(&f.session, root, damage[:]);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, member_fracture_test_execute(&f.session),
		destruction.Session_Status.Ok)
	{
		return;
	}
	change := destruction.session_changes(&f.session)[0];
	if !testing.expect_value(t, len(change.children), 2)
	{
		return;
	}
	first, second := change.children[0], change.children[1];
	if !testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
	{
		return;
	}
	body, route := destruction.session_body(&f.session, first);
	if !testing.expect_value(t, route, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, physics.body_set_pose(&f.world, body, physics.pose({0, 0.99, 20})), physics.Status.Ok)
	{
		return;
	}
	floor_shape, shape_status := physics.shape_add(&f.world, physics.box(8, 1, 8));
	if !testing.expect_value(t, shape_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.shape_remove(&f.world, floor_shape), physics.Status.Ok);
	floor, floor_status := physics.static_add(&f.world, physics.static_body(floor_shape, physics.pose({0, -0.5, 20})), .None);
	if !testing.expect_value(t, floor_status, physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.static_remove(&f.world, floor, .None), physics.Status.Ok);
	if !testing.expect_value(t, physics.world_step(&f.world, 1.0/60.0), physics.Status.Ok)
	{
		return;
	}
	contacts, contact_status := physics.body_constraint_count(&f.world, body);
	if !testing.expect_value(t, contact_status, physics.Status.Ok) || !testing.expect(t, contacts > 0)
	{
		return;
	}
	joint, joint_status := physics.constraint_add_1(&f.world, body, physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
	if !testing.expect_value(t, joint_status, physics.Status.Ok)
	{
		return;
	}
	defer if joint != physics.constraint_handle_invalid()
	{
		_ = physics.body_awaken(&f.world, body);
		_ = physics.constraint_remove(&f.world, joint);
	}
	if !testing.expect_value(t, current_material_test_settle(&f.world, body), physics.Status.Ok)
	{
		return;
	}
	eligible, eligible_status := destruction.session_rubble_eligible(&f.session, first);
	if !testing.expect_value(t, eligible_status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, eligible, collections.Presence_Status.Missing) ||
		!testing.expect_value(t, physics.body_awaken(&f.world, body), physics.Status.Ok) ||
		!testing.expect_value(t, physics.constraint_remove(&f.world, joint), physics.Status.Ok)
	{
		return;
	}
	joint = physics.constraint_handle_invalid();
	if !testing.expect_value(t, physics.body_set_pose(&f.world, body, physics.pose({0, 0.999, 20})), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_velocity(&f.world, body, {}), physics.Status.Ok) ||
		!testing.expect_value(t, current_material_test_settle(&f.world, body), physics.Status.Ok)
	{
		return;
	}
	native, native_status := physics.world_borrow_simulation(&f.world);
	if !testing.expect_value(t, native_status, physics.Status.Ok) || !testing.expect(t, native.sleeper.inactive_constraint_count > 0)
	{
		return;
	}
	eligible, eligible_status = destruction.session_rubble_eligible(&f.session, first);
	if !testing.expect_value(t, eligible_status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, eligible, collections.Presence_Status.Present) ||
		!testing.expect_value(t, destruction.session_prepare_material_clear(&f.session, {first}), destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_unregister(&f.session, first), destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_finish_material_clear(&f.session), destruction.Session_Status.Ok)
	{
		return;
	}
	survivor: destruction.Session_Geometry;
	survivor, route = destruction.session_geometry(&f.session, second);
	if !testing.expect_value(t, route, destruction.Session_Status.Ok) || !testing.expect_value(t, len(survivor.asset.chunks), 1)
	{
		return;
	}
	testing.expect_value(t, survivor.asset.chunks[0].parent, destruction.CHUNK_ID_NONE);
	testing.expect_value(t, survivor.authored_chunk_ids[0], destruction.Chunk_ID(2));
}

current_material_test_standalone_acknowledge :: proc (t: ^testing.T)
{
	fixture: Runtime_Cut_Test_Fixture;
	session: destruction.Session;
	root := session_test_init(t, &session, &fixture, .Current_Material);
	defer runtime_cut_test_destroy(t, &fixture);
	defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
	if root.object == 0
	{
		return;
	}
	_, submit := destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
	if !testing.expect_value(t, submit, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, member_fracture_test_execute(&session), destruction.Session_Status.Ok)
	{
		return;
	}
	change := destruction.session_changes(&session)[0];
	if !testing.expect_value(t, len(change.children), 2)
	{
		return;
	}
	children: [2]destruction.Fracture_Token = {change.children[0], change.children[1]};
	hulls: [2]Numerical_History_Member_Geometry;
	defer
	{
		for hull in hulls
		{
			delete(hull.points);
			delete(hull.face_starts);
			delete(hull.face_indices);
		}
	}
	bodies: [2]physics.Body_Handle;
	for child, side in children
	{
		geometry, result := destruction.session_geometry(&session, child);
		route: destruction.Session_Status;
		bodies[side], route = destruction.session_body(&session, child);
		if !testing.expect_value(t, result, destruction.Session_Status.Ok) || !testing.expect_value(t, route, destruction.Session_Status.Ok)
		{
			return;
		}
		hulls[side] = numerical_history_copy_member_geometry(destruction.CHUNK_ID_NONE, physics.pose({}), &geometry.hull.hull);
	}
	worker := change.publication.job.worker;
	{
		// an independent World user keeps the transferred source shape alive
		// after the source body has been replaced
		pin, status := physics.static_add(&fixture.world,
			physics.static_body(fixture.original.collidable.shape, physics.pose({10, 0, 0})), .None);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.static_remove(&fixture.world, pin, .None), physics.Status.Ok);
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Cleanup_Blocked) ||
			!testing.expect_value(t, worker.job_count, 1) || !testing.expect_value(t, len(destruction.session_changes(&session)), 1)
		{
			return;
		}
	}
	if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok) ||
		!testing.expect_value(t, worker.job_count, 0) || !testing.expect_value(t, worker.ctx.live_assets, 2)
	{
		return;
	}
	for child, side in children
	{
		body, route := destruction.session_body(&session, child);
		geometry, result := destruction.session_geometry(&session, child);
		if !testing.expect_value(t, result, destruction.Session_Status.Ok) || !testing.expect_value(t, route, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, body, bodies[side]) || numerical_history_match_saved_member(t, child, .Caller, hulls[side],
				destruction.CHUNK_ID_NONE, physics.pose({}), &geometry.hull.hull) != .Ok
		{
			return;
		}
		charged := worker.reserved_bytes;
		if !testing.expect_value(t, destruction.session_unregister(&session, child), destruction.Session_Status.Ok) ||
			!testing.expect(t, worker.reserved_bytes < charged)
		{
			return;
		}
	}
	testing.expect_value(t, worker.reserved_bytes, u64(0));
	testing.expect_value(t, worker.ctx.live_assets, 0);
	testing.expect_value(t, session.object_count, 0);
}

current_material_test_transferred_compound :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	defer
	{
		testing.expect_value(t, tracker.current_memory_allocated, i64(0));
		testing.expect_value(t, len(tracker.allocation_map), 0);
		testing.expect_value(t, len(tracker.bad_free_array), 0);
	}
	context.allocator = mem.tracking_allocator(&tracker);
	f: Staging_Test_Fixture;
	defer staging_test_destroy(&f);
	if !testing.expect_value(t, staging_test_init(t, &f), physics.Status.Ok)
	{
		return;
	}
	convex_source: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&convex_source), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&convex_source);
	session: destruction.Session;
	defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
	if !testing.expect_value(t, destruction.session_init(&session, {world=&f.world, allocator=context.allocator, worker_count=1,
		jobs_per_worker=4, bytes_per_worker=1 << 24, revision_storage=.Current_Material}), destruction.Session_Status.Ok)
	{
		return;
	}
	root, status := destruction.session_register(&session, {asset=&f.split.asset, body=f.parent, ownership=.Transferred});
	blocker, added := physics.body_add(&f.world, f.plan.parent);
	if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, added, physics.Status.Ok)
	{
		return;
	}
	defer if blocker != physics.body_handle_invalid()
	{
		_ = physics.body_remove(&f.world, blocker);
	}
	if !testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Cleanup_Blocked)
	{
		return;
	}
	_, removed := physics.body_get(&f.world, f.parent);
	owner := session_test_identity_object(&session, root);
	if !testing.expect(t, removed != .Ok && owner != nil && owner.state == .Retiring) ||
		!testing.expect_value(t, owner.body, physics.body_handle_invalid()) || !testing.expect_value(t, owner.original_shape, f.parent_shape) ||
		!testing.expect(t, owner.cluster == session.material_clusters.memory && owner.cluster != nil)
	{
		return;
	}
	next, created := destruction.session_create_compound(&session,
		{asset=&f.split.asset, pose=physics.pose({40, 10, 20}), material=physics.material_default(), application=57});
	before, viewed := destruction.session_component_view(&session, next);
	if !testing.expect_value(t, created, destruction.Session_Status.Ok) || !testing.expect_value(t, viewed, destruction.Session_Status.Ok) ||
		!testing.expect(t, next.object > root.object)
	{
		return;
	}
	state, native := physics.body_get(&f.world, before.body);
	if !testing.expect_value(t, native, physics.Status.Ok) ||
		!testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Cleanup_Blocked)
	{
		return;
	}
	convex_shape, imported := cooking.cooked_hull_import(&f.world, &convex_source.hull);
	inertia, inertia_status := simulation.convex_hull_inertia(&convex_source.hull.hull, 1);
	if !testing.expect_value(t, imported, physics.Status.Ok) || !testing.expect_value(t, inertia_status, physics.Status.Ok)
	{
		return;
	}
	convex_body, body_added := physics.body_add(&f.world, physics.body_dynamic(convex_shape, inertia, physics.pose({80, 10, 20})));
	if !testing.expect_value(t, body_added, physics.Status.Ok)
	{
		return;
	}
	convex, registered := destruction.session_register(&session, {geometry=&convex_source.hull, body=convex_body, ownership=.Transferred});
	convex_owner := session_test_identity_object(&session, convex);
	if !testing.expect_value(t, registered, destruction.Session_Status.Ok) ||
		!testing.expect(t, convex_owner != nil && convex_source.hull.state == .Empty)
	{
		return;
	}
	// a joint blocks another root's body removal while the transferred root
	// still owns its original shape. the unrelated live root stays observable
	joined, joined_status := destruction.session_create_compound(&session,
		{asset=&f.split.asset, pose=physics.pose({60, 10, 20}), material=physics.material_default()});
	if !testing.expect_value(t, joined_status, destruction.Session_Status.Ok)
	{
		return;
	}
	root_cluster: ^destruction.Session_Cluster = owner.cluster;
	joined_owner: ^destruction.Session_Object = session_test_identity_object(&session, joined);
	joined_cluster: ^destruction.Session_Cluster = joined_owner.cluster;
	joined_body: physics.Body_Handle = joined_owner.body;
	joined_shape: physics.Shape_Handle = joined_owner.original_shape;
	child: physics.Shape_Handle = joined_cluster.cache.handles[0];
	{
		pin, pin_status := physics.static_add(&f.world, physics.static_body(child, physics.pose({70, 10, 20})), .None);
		if !testing.expect_value(t, pin_status, physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.static_remove(&f.world, pin, .None), physics.Status.Ok);
		{
			joint, joint_status := physics.constraint_add_1(&f.world, joined_body, physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
			if !testing.expect_value(t, joint_status, physics.Status.Ok)
			{
				return;
			}
			defer testing.expect_value(t, physics.constraint_remove(&f.world, joint), physics.Status.Ok);
			{
				// the convex loses its body while this static still owns its shape
				convex_pin, convex_pinned := physics.static_add(&f.world, physics.static_body(convex_shape, physics.pose({90, 10, 20})), .None);
				if !testing.expect_value(t, convex_pinned, physics.Status.Ok)
				{
					return;
				}
				defer testing.expect_value(t, physics.static_remove(&f.world, convex_pin, .None), physics.Status.Ok);
				if !testing.expect_value(t, destruction.session_unregister(&session, convex), destruction.Session_Status.Cleanup_Blocked) ||
					!testing.expect(t, convex_owner.state == .Retiring && convex_owner.cluster == nil) ||
					!testing.expect_value(t, convex_owner.body, physics.body_handle_invalid()) ||
					!testing.expect_value(t, destruction.session_unregister(&session, joined), destruction.Session_Status.Cleanup_Blocked) ||
					!testing.expect(t, joined_owner.body == joined_body && joined_cluster.clear.memory != nil)
				{
					return;
				}
			}
			retry := destruction.session_unregister(&session, convex);
			retained, inspected := physics.shape_inspect(&f.world, convex_shape);
			if !testing.expect_value(t, retry, destruction.Session_Status.Busy) || !testing.expect_value(t, inspected, physics.Status.Ok) ||
				!testing.expect_value(t, retained.reference_count, 0) || !testing.expect_value(t, session_test_identity_object(&session, convex), convex_owner) ||
				!testing.expect(t, convex_owner.state == .Retiring && convex_owner.original_shape == convex_shape) ||
				!testing.expect(t, convex_owner.geometry.hull == &convex_owner.owned_geometry && convex_owner.owned_geometry.owner == &convex_source.ctx) ||
				!testing.expect_value(t, cooking.cooked_hull_validate(&convex_owner.owned_geometry), physics.Status.Ok) ||
				!testing.expect_value(t, convex_source.ctx.live_assets, 1)
			{
				return;
			}
			if !testing.expect_value(t, physics.body_remove(&f.world, blocker), physics.Status.Ok)
			{
				return;
			}
			blocker = physics.body_handle_invalid();
			if !testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Busy)
			{
				return;
			}
			_, original := physics.shape_inspect(&f.world, f.parent_shape);
			if !testing.expect_value(t, original, physics.Status.Ok) ||
				!testing.expect(t, owner.state == .Retiring && owner.original_shape == f.parent_shape && owner.cluster == root_cluster) ||
				!testing.expect_value(t, owner.body, physics.body_handle_invalid()) ||
				!testing.expect_value(t, root_cluster.object_indices.memory[int(owner.component)], owner.slot)
			{
				return;
			}
		}
		// the joined body and its compound can leave. the pinned child keeps
		// cache reclaim pending after the stage and object binding are gone
		if !testing.expect_value(t, destruction.session_unregister(&session, joined), destruction.Session_Status.Cleanup_Blocked) ||
			!testing.expect(t, joined_owner.cluster == nil && joined_cluster.clear.memory == nil && joined_cluster.clear_reclaim == .Present)
		{
			return;
		}
		_, compound_status := physics.shape_inspect(&f.world, joined_shape);
		_, child_status := physics.shape_inspect(&f.world, child);
		if !testing.expect(t, compound_status != .Ok) || !testing.expect_value(t, child_status, physics.Status.Ok)
		{
			return;
		}
	}
	if !testing.expect_value(t, destruction.session_unregister(&session, joined), destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_unregister(&session, joined), destruction.Session_Status.Stale)
	{
		return;
	}
	_, released_child := physics.shape_inspect(&f.world, child);
	if !testing.expect(t, released_child != .Ok) ||
		!testing.expect_value(t, destruction.session_unregister(&session, convex), destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_unregister(&session, convex), destruction.Session_Status.Stale) ||
		!testing.expect_value(t, convex_source.ctx.live_assets, 0) ||
		!testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Ok) ||
		!testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Stale)
	{
		return;
	}
	_, released_convex := physics.shape_inspect(&f.world, convex_shape);
	_, old_shape := physics.shape_inspect(&f.world, f.parent_shape);
	actual, body_status := physics.body_get(&f.world, before.body);
	identity, view, routed := destruction.session_component_from_body(&session, before.body);
	shape, inspected := physics.shape_borrow_typed(&f.world, state.collidable.shape, physics.Compound);
	if !testing.expect(t, released_convex != .Ok && old_shape != .Ok) || !testing.expect_value(t, body_status, physics.Status.Ok) ||
		!testing.expect_value(t, actual, state) || !testing.expect_value(t, inspected, physics.Status.Ok) ||
		!testing.expect_value(t, routed, destruction.Session_Status.Ok) || !testing.expect_value(t, identity, next) ||
		!testing.expect_value(t, view.geometry.asset, &f.split.asset) || !testing.expect_value(t, view.geometry.application, u64(57)) ||
		!testing.expect_value(t, len(view.geometry.members), f.parent_child_count) ||
		!testing.expect_value(t, int(shape.children.length), f.parent_child_count) || !testing.expect_value(t, session.object_count, 1)
	{
		return;
	}
	for member, index in view.geometry.members
	{
		testing.expect_value(t, member, destruction.Chunk_ID(index));
		testing.expect_value(t, cooking.cooked_hull_validate(view.geometry.asset.shape_slots[view.geometry.asset.chunks[int(member)].shape_slot]), physics.Status.Ok);
	}
	testing.expect_value(t, destruction.session_unregister(&session, next), destruction.Session_Status.Ok);
	testing.expect_value(t, session.object_count, 0);
	testing.expect(t, session.material_clusters.memory == nil);
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

@(test)
session_current_material_storage_reuses_payloads_preserving_tokens :: proc (t: ^testing.T)
{
	world_pool: memory.Buffer_Pool;
	if !testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&world_pool, context.allocator, 128), memory.Memory_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, memory.buffer_pool_dispose(&world_pool), memory.Memory_Status.Ok);
	f: Revision_Lifecycle_Fixture;
	defer revision_lifecycle_destroy(t, &f);
	if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, 4, storage=.Current_Material, world_pool=&world_pool),
		destruction.Session_Status.Ok) || !testing.expect_value(t, current_material_test_component_remap(t, &f), destruction.Session_Status.Ok)
	{
		return;
	}
	worker := &f.session.workers.memory[0].fracture;
	first_token: destruction.Fracture_Token;
	first_body := physics.body_handle_invalid();
	reused: int;
	plateau: [5]u64;
	member_count, binary_count: int;
	for cycle in 0 ..< 64
	{
		root, status := destruction.session_create_compound(&f.session, {asset=&f.asset, interfaces=f.interfaces[:],
			pose=physics.pose({}), material=physics.material_default()});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		root_body, _ := destruction.session_body(&f.session, root);
		if cycle == 0
		{
			first_token, first_body = root, root_body;
		}
		else
		{
			_, stale := destruction.session_body(&f.session, first_token);
			if !testing.expect_value(t, stale, destruction.Session_Status.Stale)
			{
				return;
			}
			if root_body == first_body && root.object > first_token.object
			{
				reused += 1;
			}
		}
		chip, remainder, first_status := current_material_test_member(t, &f, root, 1);
		if !testing.expect_value(t, first_status, destruction.Session_Status.Ok) || !testing.expect_value(t, worker.job_count, 0)
		{
			return;
		}
		member_count += 1;
		second_chip, outside, second_status := current_material_test_member(t, &f, remainder, 0);
		if !testing.expect_value(t, second_status, destruction.Session_Status.Ok) || !testing.expect_value(t, worker.job_count, 0)
		{
			return;
		}
		member_count += 1;
		halves, recut := current_material_test_binary(t, &f, chip, {0, 0, 1});
		if !testing.expect_value(t, recut, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, worker.job_count, 0) || !testing.expect(t, worker.reserved_bytes > 0)
		{
			return;
		}
		binary_count += 1;
		live: [4]destruction.Fracture_Token = {outside, second_chip, halves[0], halves[1]};
		bodies: [4]physics.Body_Handle;
		for token, i in live
		{
			bodies[i], status = destruction.session_body(&f.session, token);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			if bodies[i] == first_body && token.object > first_token.object
			{
				reused += 1;
			}
		}
		original_limit := worker.byte_limit;
		probe: destruction.Fracture_Job;
		request := jobs_test_request();
		hull := &f.source.hull.hull;
		if cycle == 0
		{
			layout, layout_status := destruction.fracture_job_layout(int(hull.point_count), int(hull.face_start_indices.length),
				int(hull.face_vertex_indices.length), 0, jobs_test_limits());
			if !testing.expect_value(t, layout_status, destruction.Fracture_Job_Status.Ok)
			{
				return;
			}
			worker.byte_limit = layout.working_bytes;
			if !testing.expect_value(t, destruction.fracture_job_prepare(worker, &probe, &f.source.hull, request, jobs_test_limits()),
				destruction.Fracture_Job_Status.Capacity_Missing)
			{
				_ = destruction.fracture_job_release(&probe);
				return;
			}
		}
		if !testing.expect_value(t, physics.bodies_sleep_group(&f.world, bodies[:]), physics.Status.Ok) ||
			!testing.expect_value(t, destruction.session_prepare_material_clear(&f.session, live[:]), destruction.Session_Status.Ok)
		{
			return;
		}
		for token, i in live
		{
			if !testing.expect_value(t, destruction.session_unregister(&f.session, token), destruction.Session_Status.Ok)
			{
				return;
			}
			if i == 0
			{
				activation, _ := physics.body_activation_state(&f.world, bodies[1]);
				if !testing.expect_value(t, activation, physics.Body_Activation_State.Active)
				{
					return;
				}
			}
		}
		if !testing.expect_value(t, destruction.session_finish_material_clear(&f.session), destruction.Session_Status.Ok) ||
			!testing.expect_value(t, f.session.object_count, 0) || !testing.expect(t, f.session.material_clusters.memory == nil) ||
			!testing.expect_value(t, worker.reserved_bytes, u64(0)) || !testing.expect_value(t, worker.ctx.live_assets, 0)
		{
			return;
		}
		if cycle == 0
		{
			if !testing.expect_value(t, destruction.fracture_job_prepare(worker, &probe, &f.source.hull, request, jobs_test_limits()),
				destruction.Fracture_Job_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, destruction.fracture_job_release(&probe), destruction.Fracture_Job_Status.Ok);
			worker.byte_limit = original_limit;
		}
		retained: [5]u64 = {u64(f.session.object_capacity), memory.buffer_pool_total_allocated_byte_count(&f.session.pool),
			memory.buffer_pool_total_allocated_byte_count(&f.session.metadata.pool), memory.buffer_pool_total_allocated_byte_count(&worker.ctx.pool),
			memory.buffer_pool_total_allocated_byte_count(&world_pool)};
		if cycle == 3
		{
			plateau = retained;
		}
		else if cycle > 3 && !testing.expect_value(t, retained, plateau)
		{
			return;
		}
	}
	testing.expect(t, reused > 0);
	testing.expect_value(t, member_count, 128);
	testing.expect_value(t, binary_count, 64);
	fmt.printf("Current material: %d member cuts, %d binary recuts, %d reused native handles; retained capacities %v\n",
		member_count, binary_count, reused, plateau);
	current_material_test_hierarchy_clear(t, &f);
	current_material_test_standalone_acknowledge(t);
	current_material_test_transferred_compound(t);
}
