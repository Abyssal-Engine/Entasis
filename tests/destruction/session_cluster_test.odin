#+vet !unused-imports

package destruction_tests

import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_failed_creation_preserves_cleanup_without_publishing :: proc (t: ^testing.T)
	{
		fixture: Asset_Test_Fixture;
		if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
		{
			return;
		}
		defer asset_test_fixture_destroy(&fixture);
		chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
		chunks[1].local_pose.position.x = 3;
		bonds: [1]destruction.Bond = {{a=0, b=1, normal={1, 0, 0}, area=4, strength=8}};
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.ctx,
			{chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);

		// uncounted interface failure, counted invalid body, counted unrouted body
		for failure: int = 0; failure < 3; failure += 1
		{
			world: physics.World;
			description: physics.World_Description = physics.world_description_default();
			description.allocator, description.gravity = context.allocator, {};
			if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
			{
				return;
			}
			defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
			probe: Asset_Allocation_Probe = {backing=context.allocator};
			session: destruction.Session;
			if !testing.expect_value(t, destruction.session_init(&session, {world=&world, allocator=context.allocator,
				worker_count=1, jobs_per_worker=4, bytes_per_worker=1 << 24}), destruction.Session_Status.Ok)
			{
				return;
			}
			defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
			if failure == 2
			{
				if !testing.expect_value(t, physics.body_property_destroy(&session.body_ids), physics.Status.Ok) ||
					!testing.expect_value(t, physics.body_property_init(&session.body_ids, 0,
						{procedure=asset_test_allocator, data=&probe}), physics.Status.Ok)
				{
					return;
				}
				probe.fail_at = 1;
			}
			vertices: [2]physics.Vector3 = {{1.5, -1, 0}, {1.5, 1, 0}};
			interfaces: [1]destruction.Bond_Interface = {{vertices=vertices[:]}};
			create: destruction.Session_Compound_Description = {
				asset=&asset, pose=physics.pose({}), material=physics.material_default(),
			};
			if failure == 0
			{
				create.interfaces = interfaces[:];
			}
			else if failure == 1
			{
				create.pose.orientation = {};
			}

			token: destruction.Fracture_Token;
			status: destruction.Session_Status;
			token, status = destruction.session_create_compound(&session, create);
			probe.fail_at = 0;
			testing.expect_value(t, status, destruction.Session_Status.Capacity_Missing if failure == 2 else destruction.Session_Status.Invalid_Argument);
			testing.expect_value(t, token, destruction.Fracture_Token{});
			anticipated: destruction.Fracture_Token = {object=1, generation=1, revision=1};
			_, status = destruction.session_geometry(&session, anticipated);
			testing.expect_value(t, status, destruction.Session_Status.Stale);
			_, status = destruction.session_body(&session, anticipated);
			testing.expect_value(t, status, destruction.Session_Status.Stale);
			testing.expect_value(t, destruction.session_unregister(&session, anticipated), destruction.Session_Status.Stale);
			body_zero: physics.Body_Handle = {0};
			_, status = destruction.session_body_identity(&session, body_zero);
			testing.expect_value(t, status, destruction.Session_Status.Stale);
			native_status: physics.Status;
			_, native_status = physics.body_get(&world, body_zero);
			testing.expect(t, (native_status == .Ok) == (failure == 2));

			partial_shape, partial_hull: physics.Shape_Handle = physics.shape_handle_invalid(), physics.shape_handle_invalid();
			if failure != 0
			{
				partial_shape = destruction.session_object_at(&session, 0).original_shape;
				compound: ^simulation.Compound;
				compound, native_status = physics.shape_borrow_typed(&world, partial_shape, simulation.Compound);
				if !testing.expect_value(t, native_status, physics.Status.Ok)
				{
					return;
				}
				partial_hull = compound.children.memory[0].shape_index;
			}
			create.interfaces, create.pose = nil, physics.pose({5, 0, 0});
			token, status = destruction.session_create_compound(&session, create);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, token.object, u64(1) if failure == 0 else u64(2));
			body: physics.Body_Handle;
			body, status = destruction.session_body(&session, token);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			identity: destruction.Fracture_Token;
			identity, status = destruction.session_body_identity(&session, body);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, identity, token);
			testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
			_, native_status = physics.body_get(&world, body_zero);
			testing.expect(t, native_status != .Ok);
			_, native_status = physics.body_get(&world, body);
			testing.expect(t, native_status != .Ok);
			if failure != 0
			{
				_, native_status = physics.shape_inspect(&world, partial_shape);
				testing.expect(t, native_status != .Ok);
				_, native_status = physics.shape_inspect(&world, partial_hull);
				testing.expect(t, native_status != .Ok);
			}
		}
	}

	@(test)
	session_compound_pose_frames_place_asymmetric_asset :: proc (t: ^testing.T)
	{
		fixture: Asset_Test_Fixture;
		if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
		{
			return;
		}
		defer asset_test_fixture_destroy(&fixture);
		chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
		chunks[0].local_pose.position.x = 1;
		chunks[1].local_pose.position.x, chunks[1].mass = 5, 3;
		bonds: [1]destruction.Bond = {{a=0, b=1, normal={1, 0, 0}, area=4, strength=8}};
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.ctx,
			{chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		chunks[0].local_pose.position.x = 2e38;
		overflow_asset: destruction.Asset;
		overflow_asset, asset_status = destruction.asset_create(&fixture.ctx,
			{chunks=chunks[:1], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&overflow_asset), destruction.Asset_Status.Ok);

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

		create: destruction.Session_Compound_Description = {
			asset=&asset, pose=physics.pose({11, 13, -7}, {0, 0, 1, 0}),
			velocity=physics.velocity({3, -2, 1}, {0.125, 0.25, 0.5}),
			activity=physics.body_activity(0.02, 17), material=physics.material_default(),
		};
		root: destruction.Fracture_Token;
		status: destruction.Session_Status;
		root, status = destruction.session_create_compound(&session, create, pose_frame=destruction.Session_Pose_Frame(255));
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		testing.expect_value(t, root, destruction.Fracture_Token{});
		expected_body: physics.Body_State;
		for placement: int = 0; placement < 3; placement += 1
		{
			switch placement
			{
			case 0:
				root, status = destruction.session_create_compound(&session, create, pose_frame=.Asset_Origin);
			case 1:
				create.pose.position = {7, 13, -7};
				root, status = destruction.session_create_compound(&session, create);
			case 2:
				root, status = destruction.session_create_compound(&session, create, pose_frame=.Center_Of_Mass);
			}
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			view: destruction.Session_Component_View;
			view, status = destruction.session_component_view(&session, root);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, view.geometry.local_center, physics.Vector3{4, 0, 0});
			testing.expect_value(t, view.geometry.mass, f32(4));
			body: physics.Body_State;
			native_status: physics.Status;
			body, native_status = physics.body_get(&world, view.body);
			testing.expect_value(t, native_status, physics.Status.Ok);
			testing.expect_value(t, body.pose, physics.pose({7, 13, -7}, create.pose.orientation));
			testing.expect_value(t, body.velocity, create.velocity);
			testing.expect_value(t, body.activity, create.activity);
			if placement == 0
			{
				expected_body = body;
			}
			else
			{
				testing.expect_value(t, body.local_inertia, expected_body.local_inertia);
			}
			for x, index in ([2]f32{10, 6})
			{
				hit: physics.Ray_Hit;
				hit, native_status = physics.ray_cast_closest(&world, physics.ray({x, 13, -3}, {0, 0, -1}, 10));
				testing.expect_value(t, native_status, physics.Status.Ok);
				testing.expect_value(t, hit.child_index, i32(index));
				handle: physics.Body_Handle;
				handle, native_status = physics.collidable_body_handle(hit.collidable);
				testing.expect_value(t, native_status, physics.Status.Ok);
				testing.expect_value(t, handle, view.body);
				testing.expect(t, abs(hit.t - 3) < 1e-5);
			}
			testing.expect_value(t, destruction.session_unregister(&session, root), destruction.Session_Status.Ok);
		}
		create.asset, create.pose = &overflow_asset, physics.pose({2e38, 0, 0});
		root, status = destruction.session_create_compound(&session, create, pose_frame=.Asset_Origin);
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		testing.expect_value(t, root, destruction.Fracture_Token{});
		active: physics.Active_Body_View;
		native_status: physics.Status;
		active, native_status = physics.active_body_view(&world);
		testing.expect_value(t, native_status, physics.Status.Ok);
		testing.expect_value(t, active.count, 0);
	}

	@(test)
	session_failed_compound_registration_does_not_contaminate_convex :: proc (t: ^testing.T)
	{
		compound: Staging_Test_Fixture;
		defer staging_test_destroy(&compound);
		if !testing.expect_value(t, staging_test_init(t, &compound), physics.Status.Ok)
		{
			return;
		}
		fixture: Runtime_Cut_Test_Fixture;
		if !testing.expect_value(t, runtime_cut_test_init(t, &fixture), physics.Status.Ok)
		{
			return;
		}
		defer runtime_cut_test_destroy(t, &fixture);
		session: destruction.Session;
		if !testing.expect_value(t, destruction.session_init(&session, {world=&fixture.world, allocator=context.allocator,
			worker_count=1, jobs_per_worker=4, bytes_per_worker=1 << 24}), destruction.Session_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		status: destruction.Session_Status;
		_, status = destruction.session_register(&session, {asset=&compound.split.asset, body=fixture.parent,
			ownership=.Transferred, material=physics.material_default()});
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		testing.expect_value(t, session.object_count, 0);
		before: physics.Body_State;
		physics_status: physics.Status;
		before, physics_status = physics.body_get(&fixture.world, fixture.parent);
		testing.expect_value(t, physics_status, physics.Status.Ok);
		testing.expect_value(t, before, fixture.original);
		testing.expect_value(t, cooking.cooked_hull_validate(&fixture.source.hull), physics.Status.Ok);
		original_shape: physics.Shape_Handle = fixture.shape;
		root: destruction.Fracture_Token = session_test_register(t, &session, &fixture);
		if root.object == 0
		{
			return;
		}
		geometry: destruction.Session_Geometry;
		geometry, status = destruction.session_geometry(&session, root);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect(t, geometry.asset == nil && geometry.hull != nil)
		{
			return;
		}
		testing.expect_value(t, cooking.cooked_hull_validate(geometry.hull), physics.Status.Ok);
		_, status = destruction.session_submit_cut(&session, root, {normal={1, 0, 0}}, 1, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_commit(&session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&session);
		children: [2]destruction.Fracture_Token = {changes[0].children[0], changes[0].children[1]};
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		_, physics_status = physics.shape_inspect(&fixture.world, original_shape);
		testing.expect(t, physics_status != .Ok);
		for child in children
		{
			body: physics.Body_Handle;
			body, status = destruction.session_body(&session, child);
			testing.expect_value(t, status, destruction.Session_Status.Ok);
			testing.expect_value(t, destruction.session_unregister(&session, child), destruction.Session_Status.Ok);
			_, physics_status = physics.body_get(&fixture.world, body);
			testing.expect(t, physics_status != .Ok);
		}
	}

	@(test)
	session_compound_cut_rejects_anchored_parent_before_admission :: proc (t: ^testing.T)
	{
		fixture: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &fixture);
		if !testing.expect_value(t, asset_test_fixture_init(&fixture.source), physics.Status.Ok)
		{
			return;
		}
		chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
		chunks[0].local_pose.position.z, chunks[0].anchor = -1, .World;
		chunks[1].local_pose.position.z = 1;
		bonds: [1]destruction.Bond = {{a=0, b=1, normal={0, 0, 1}, area=4, strength=8}};
		asset_status: destruction.Asset_Status;
		fixture.asset, asset_status = destruction.asset_create(&fixture.source.ctx,
			{chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.source.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		fixture.vertices = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
		fixture.interfaces[0] = {vertices=fixture.vertices[:]};
		description: physics.World_Description = physics.world_description_default();
		description.gravity, description.threading.worker_count = {}, 1;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&fixture.world, description, .All_Owned), physics.Status.Ok) ||
			!testing.expect_value(t, destruction.session_init(&fixture.session, {world=&fixture.world, allocator=context.allocator,
			worker_count=1, jobs_per_worker=4, bytes_per_worker=1 << 24}), destruction.Session_Status.Ok)
		{
			return;
		}
		status: destruction.Session_Status;
		fixture.root, status = destruction.session_create_compound(&fixture.session,
			{asset=&fixture.asset, interfaces=fixture.interfaces[:], pose=physics.pose({}), material=physics.material_default()});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		body: physics.Body_Handle;
		body, _ = destruction.session_body(&fixture.session, fixture.root);
		before: physics.Body_State;
		before, _ = physics.body_get(&fixture.world, body);
		sequence: u64;
		sequence, status = destruction.session_submit_cut(&fixture.session, fixture.root,
			{normal={0, 0, 1}, offset=1}, 1, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument)
		{
			return;
		}
		testing.expect_value(t, sequence, u64(0));
		testing.expect_value(t, fixture.session.queued, 0);
		testing.expect_value(t, fixture.session.object_count, 1);
		after: physics.Body_State;
		after, _ = physics.body_get(&fixture.world, body);
		testing.expect_value(t, after, before);
		damage: [1]destruction.Session_Damage = {{bond=0, amount=8}};
		_, status = destruction.session_submit_damage(&fixture.session, fixture.root, damage[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&fixture.session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_commit(&fixture.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&fixture.session);
		if !testing.expect_value(t, len(changes[0].children), 2)
		{
			return;
		}
		detached: destruction.Fracture_Token = changes[0].children[1];
		testing.expect_value(t, destruction.session_acknowledge_changes(&fixture.session), destruction.Session_Status.Ok);
		_, status = destruction.session_submit_cut(&fixture.session, detached, {normal={0, 0, 1}}, 2, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&fixture.session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_commit(&fixture.session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		changes = destruction.session_changes(&fixture.session);
		testing.expect_value(t, len(changes[0].children), 2);
		testing.expect_value(t, destruction.session_acknowledge_changes(&fixture.session), destruction.Session_Status.Ok);
	}
}
