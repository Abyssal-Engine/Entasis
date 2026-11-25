#+vet !unused-imports

package destruction_tests

import "base:intrinsics"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_health_only_damage_preserves_native_compound_child_order :: proc (t: ^testing.T)
	{
		fixture: Asset_Test_Fixture;
		if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
		{
			return;
		}
		defer asset_test_fixture_destroy(&fixture);
		chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
		for &chunk, index in chunks
		{
			chunk.local_pose.position.x = 4 * f32(index);
		}
		bonds: [3]destruction.Bond = {asset_test_bond(0, 1), asset_test_bond(0, 2), asset_test_bond(1, 2)};
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.ctx,
			{chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);

		world: physics.World;
		description: physics.World_Description = physics.world_description_default();
		description.allocator, description.gravity = context.allocator, {};
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		session: destruction.Session;
		if !testing.expect_value(t, destruction.session_init(&session, {world=&world, allocator=context.allocator,
			worker_count=1, jobs_per_worker=4, bytes_per_worker=1 << 24}), destruction.Session_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		root: destruction.Fracture_Token;
		status: destruction.Session_Status;
		root, status = destruction.session_create_compound(&session, {
			asset=&asset, pose=physics.pose({}), activity=physics.body_activity(0.01, 64), material=physics.material_default(),
		}, pose_frame=.Asset_Origin);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		body: physics.Body_Handle;
		body, status = destruction.session_body(&session, root);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		original: physics.Body_State;
		native_status: physics.Status;
		original, native_status = physics.body_get(&world, body);
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			return;
		}

		ray: physics.Ray = physics.ray({4, 0, -4}, {0, 0, 1}, 8);
		for health, phase in ([2]f32{5, 0})
		{
			hit: physics.Ray_Hit;
			hit, native_status = physics.ray_cast_closest(&world, ray);
			if !testing.expect_value(t, native_status, physics.Status.Ok) || !testing.expect_value(t, hit.child_index, i32(1))
			{
				return;
			}
			handle: physics.Body_Handle;
			handle, native_status = physics.collidable_body_handle(hit.collidable);
			if !testing.expect_value(t, native_status, physics.Status.Ok) || !testing.expect_value(t, handle, body)
			{
				return;
			}
			token: destruction.Fracture_Token;
			view: destruction.Session_Component_View;
			token, view, status = destruction.session_component_from_body(&session, handle);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, len(view.geometry.members), 3)
			{
				return;
			}
			testing.expect_value(t, token, root);
			testing.expect_value(t, view.body, body);
			testing.expect_value(t, view.geometry.members[hit.child_index], destruction.Chunk_ID(1));
			testing.expect_value(t, view.bond_health[0], health);
			snapshot: physics.Body_State;
			snapshot, native_status = physics.body_get(&world, view.body);
			testing.expect_value(t, native_status, physics.Status.Ok);
			testing.expect_value(t, snapshot.collidable.shape, original.collidable.shape);
			if phase != 0
			{
				break;
			}

			// breaking bond 0-1 leaves the 0-2-1 path and the original body intact
			damage: [1]destruction.Session_Damage = {{bond=0, amount=5}};
			_, status = destruction.session_submit_damage(&session, root, damage[:]);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
			{
				return;
			}
			count: int;
			count, status = destruction.session_commit(&session, 1);
			changes: []destruction.Session_Change = destruction.session_changes(&session);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, count, 1) || !testing.expect_value(t, len(changes), 1)
			{
				return;
			}
			testing.expect_value(t, changes[0].parent, root);
			testing.expect_value(t, len(changes[0].children), 0);
			if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
			{
				return;
			}
		}
	}

	@(test)
	session_compound_damage_preserves_siblings_and_accumulated_health :: proc (t: ^testing.T)
	{
		fixture: Staging_Test_Fixture;
		defer staging_test_destroy(&fixture);
		if !testing.expect_value(t, staging_test_init(t, &fixture), physics.Status.Ok)
		{
			return;
		}
		session: destruction.Session;
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		if !testing.expect_value(t, destruction.session_init(&session, {world=&fixture.world, allocator=context.allocator,
			worker_count=1, jobs_per_worker=4, bytes_per_worker=1 << 24}), destruction.Session_Status.Ok)
		{
			return;
		}
		token, routed: destruction.Fracture_Token;
		status: destruction.Session_Status;
		view: destruction.Session_Component_View;
		routed, view, status = destruction.session_component_from_body(nil, fixture.parent);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		testing.expect_value(t, routed, destruction.Fracture_Token{});
		testing.expect(t, view.geometry.asset == nil);
		routed, status = destruction.session_body_identity(nil, fixture.parent);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		testing.expect_value(t, routed, destruction.Fracture_Token{});
		routed, view, status = destruction.session_component_from_body(&session, fixture.parent);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		testing.expect_value(t, routed, destruction.Fracture_Token{});
		testing.expect(t, view.geometry.asset == nil);
		routed, status = destruction.session_body_identity(&session, fixture.parent);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		testing.expect_value(t, routed, destruction.Fracture_Token{});
		token, status = destruction.session_register(&session, {asset=&fixture.split.asset, body=fixture.parent,
			ownership=.Transferred, material=physics.material_default(), application=91});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_component_view(nil, token);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		view, status = destruction.session_component_view(&session, token);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		routed, view, status = destruction.session_component_from_body(&session, fixture.parent);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, routed, token);
		testing.expect_value(t, view.body, fixture.parent);
		routed, status = destruction.session_body_identity(&session, fixture.parent);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, routed, token);
		testing.expect_value(t, len(view.interfaces), 0);
		testing.expect_value(t, len(view.component_by_chunk), 4);
		testing.expect_value(t, len(view.bond_health), 3);
		testing.expect_value(t, view.bond_health[1], f32(5));
		session_test_contact_floor(t, &fixture.world, fixture.parent);
		children: [2]destruction.Fracture_Token;
		for dose: int = 0; dose < 2; dose += 1
		{
			damage: [1]destruction.Session_Damage = {{bond=1, amount=3}};
			_, status = destruction.session_submit_damage(&session, token, damage[:]);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, destruction.session_execute(&session, .Mailbox), destruction.Session_Status.Ok)
			{
				return;
			}
			count: int;
			_, status = destruction.session_component_view(&session, token);
			testing.expect_value(t, status, destruction.Session_Status.Busy);
			routed, view, status = destruction.session_component_from_body(&session, fixture.parent);
			testing.expect_value(t, status, destruction.Session_Status.Busy);
			testing.expect_value(t, routed, token);
			testing.expect(t, view.geometry.asset == nil);
			routed, status = destruction.session_body_identity(&session, fixture.parent);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, routed, token);
			count, status = destruction.session_commit(&session, 1);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
			{
				return;
			}
			changes: []destruction.Session_Change = destruction.session_changes(&session);
			testing.expect_value(t, len(changes), 1);
			testing.expect_value(t, len(changes[0].children), 0 if dose == 0 else 2);
			if dose == 0
			{
				body: physics.Body_Handle;
				body_status: destruction.Session_Status;
				body, body_status = destruction.session_body(&session, token);
				testing.expect_value(t, body_status, destruction.Session_Status.Ok);
				testing.expect_value(t, body, fixture.parent);
				view, status = destruction.session_component_view(&session, token);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok)
				{
					return;
				}
				testing.expect_value(t, view.bond_health[1], f32(2));
			}
			else
			{
				intrinsics.mem_copy_non_overlapping(&children[0], raw_data(changes[0].children), size_of(children));
				testing.expect_value(t, changes[0].output.detached_count, 0);
				testing.expect_value(t, session_test_identity_object(&session, token).detached.length, i32(0));
				_, status = destruction.session_component_view(&session, token);
				testing.expect_value(t, status, destruction.Session_Status.Stale);
				replacement: destruction.Fracture_Token;
				for child, index in children
				{
					child_body: physics.Body_Handle = changes[0].output.fragments[index].body;
					if child_body == fixture.parent
					{
						replacement = child;
					}
					routed, view, status = destruction.session_component_from_body(&session, child_body);
					if !testing.expect_value(t, status, destruction.Session_Status.Ok)
					{
						return;
					}
					testing.expect_value(t, routed, child);
					testing.expect_value(t, view.body, child_body);
					testing.expect_value(t, view.component, changes[0].output.fragments[index].component);
					testing.expect_value(t, len(view.geometry.members), 2);
					for member in view.geometry.members
					{
						testing.expect_value(t, view.component_by_chunk[int(member)], view.component);
					}
				}
				expected: destruction.Session_Status = .Stale if replacement.object == 0 else .Ok;
				routed, view, status = destruction.session_component_from_body(&session, fixture.parent);
				testing.expect_value(t, status, expected);
				testing.expect_value(t, routed, replacement);
				routed, status = destruction.session_body_identity(&session, fixture.parent);
				testing.expect_value(t, status, expected);
				testing.expect_value(t, routed, replacement);
			}
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		}
		selected: physics.Body_Handle;
		selected, status = destruction.session_body(&session, children[0]);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		snapshot: physics.Body_State;
		native_status: physics.Status;
		snapshot, native_status = physics.body_get(&fixture.world, selected);
		testing.expect_value(t, native_status, physics.Status.Ok);
		joint: physics.Constraint_Handle;
		joint, native_status = physics.constraint_add_1(&fixture.world, selected,
			physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			return;
		}
		defer physics.constraint_remove(&fixture.world, joint);
		expected_joint: physics.Constraint_Info;
		expected_joint, native_status = physics.constraint_inspect(&fixture.world, joint);
		testing.expect_value(t, native_status, physics.Status.Ok);

		untouched: physics.Body_Handle;
		untouched, _ = destruction.session_body(&session, children[1]);
		before: physics.Body_State;
		before, _ = physics.body_get(&fixture.world, untouched);
		damage: [1]destruction.Session_Damage = {{bond=0, amount=6}};
		_, status = destruction.session_submit_damage(&session, children[0], damage[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_component_view(&session, children[0]);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		view, status = destruction.session_component_view(&session, children[1]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, view.body, untouched);
		testing.expect_value(t, len(view.geometry.members), 2);
		testing.expect_value(t, view.geometry.members[0], destruction.Chunk_ID(2));
		testing.expect_value(t, view.geometry.members[1], destruction.Chunk_ID(3));
		count: int;
		count, status = destruction.session_commit(&session, 1, .Reject_Connected);
		testing.expect_value(t, status, destruction.Session_Status.Pending);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, session.last_commit_result.status, destruction.Commit_Status.External_Constraint);
		testing.expect_value(t, len(destruction.session_changes(&session)), 0);
		testing.expect_value(t, session_test_identity_object(&session, children[0]).detached.length, i32(0));
		body_after_reject: physics.Body_State;
		body_after_reject, native_status = physics.body_get(&fixture.world, selected);
		testing.expect_value(t, native_status, physics.Status.Ok);
		testing.expect_value(t, body_after_reject, snapshot);
		joint_after_reject: physics.Constraint_Info;
		joint_after_reject, native_status = physics.constraint_inspect(&fixture.world, joint);
		testing.expect_value(t, native_status, physics.Status.Ok);
		testing.expect_value(t, joint_after_reject, expected_joint);
		count, status = destruction.session_commit(&session, 1, .Detach_And_Report);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&session);
		testing.expect_value(t, len(changes[0].children), 2);
		if testing.expect_value(t, changes[0].output.detached_count, 1)
		{
			testing.expect_value(t, changes[0].output.detached[0], expected_joint);
		}
		_, native_status = physics.constraint_inspect(&fixture.world, joint);
		testing.expect(t, native_status != .Ok);
		joint = physics.constraint_handle_invalid();
		mass: f32;
		for child in changes[0].children
		{
			geometry: destruction.Session_Geometry;
			geometry_status: destruction.Session_Status;
			geometry, geometry_status = destruction.session_geometry(&session, child);
			testing.expect_value(t, geometry_status, destruction.Session_Status.Ok);
			testing.expect_value(t, len(geometry.members), 1);
			testing.expect_value(t, geometry.application, u64(91));
			mass += geometry.mass;
		}
		geometry: destruction.Session_Geometry;
		geometry, _ = destruction.session_geometry(&session, children[1]);
		mass += geometry.mass;
		testing.expect_value(t, mass, f32(10));
		after: physics.Body_State;
		after, _ = physics.body_get(&fixture.world, untouched);
		testing.expect_value(t, after, before);
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
		{
			return;
		}

		inertia: physics.Body_Inertia;
		inertia, native_status = physics.shape_registered_inertia(&fixture.world, fixture.parent_hull, 1);
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			return;
		}
		convex_body: physics.Body_Handle;
		convex_body, native_status = physics.body_add(&fixture.world,
			physics.body_dynamic(fixture.parent_hull, inertia, physics.pose({0, 100, 0})));
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			return;
		}
		convex_token: destruction.Fracture_Token;
		convex_token, status = destruction.session_register(&session,
			{geometry=&fixture.cooked.hull, body=convex_body, ownership=.Borrowed});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		routed, view, status = destruction.session_component_from_body(&session, convex_body);
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		testing.expect_value(t, routed, convex_token);
		testing.expect(t, view.geometry.asset == nil);
		testing.expect(t, view.geometry.hull == nil);
		routed, status = destruction.session_body_identity(&session, convex_body);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, routed, convex_token);
	}
}
