#+vet !unused-imports

package destruction_tests

import "core:mem"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	hierarchy_queued_convex_unregister_waits_for_acknowledgement :: proc (t: ^testing.T)
	{
		for ownership in ([2]destruction.Session_Ownership{.Borrowed, .Transferred})
		{
			tracker: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracker, context.allocator);
			defer mem.tracking_allocator_destroy(&tracker);
			{
				context.allocator = mem.tracking_allocator(&tracker);
				source, frontier: Asset_Test_Fixture;
				if !testing.expect_value(t, asset_test_fixture_init(&source), physics.Status.Ok)
				{
					return;
				}
				defer asset_test_fixture_destroy(&source);
				if !testing.expect_value(t, asset_test_fixture_init(&frontier), physics.Status.Ok)
				{
					return;
				}
				defer asset_test_fixture_destroy(&frontier);
				chunks: [1]destruction.Chunk = {asset_test_chunk()};
				asset: destruction.Asset;
				asset_status: destruction.Asset_Status;
				asset, asset_status = destruction.asset_create(&frontier.ctx,
					{chunks=chunks[:], shape_slots=frontier.slots[:]});
				if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
				{
					return;
				}
				defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
				world: physics.World;
				description: physics.World_Description = physics.world_description_default();
				description.gravity, description.threading.worker_count = {}, 1;
				description.allocator = context.allocator;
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
				roots: [2]destruction.Fracture_Token;
				bodies: [2]physics.Body_Handle;
				shapes: [2]physics.Shape_Handle;
				states: [2]physics.Body_State;
				hulls: [2]^cooking.Cooked_Hull = {&source.hull, &frontier.hull};
				status: destruction.Session_Status;
				physics_status: physics.Status;
				for hull, index in hulls
				{
					shapes[index], physics_status = physics.shape_import_convex_hull(&world, &hull.hull);
					if !testing.expect_value(t, physics_status, physics.Status.Ok)
					{
						return;
					}
					inertia: physics.Body_Inertia;
					inertia, physics_status = simulation.convex_hull_inertia(&hull.hull, 1);
					if !testing.expect_value(t, physics_status, physics.Status.Ok)
					{
						return;
					}
					states[index] = physics.body_dynamic(shapes[index], inertia, physics.pose({f32(index * 10), 2, 0}),
						physics.velocity({1, 2, -3}, {0.1, -0.2, 0.3}), physics.body_activity(-1, 255));
					bodies[index], physics_status = physics.body_add(&world, states[index]);
					if !testing.expect_value(t, physics_status, physics.Status.Ok)
					{
						return;
					}
					roots[index], status = destruction.session_register(&session, {geometry=hull, body=bodies[index],
						ownership=ownership if index == 0 else .Borrowed, material=physics.material_default()});
					if !testing.expect_value(t, status, destruction.Session_Status.Ok)
					{
						return;
					}
				}
				for root in roots
				{
					_, status = destruction.session_expand_hierarchy(&session, root, &asset, nil);
					if !testing.expect_value(t, status, destruction.Session_Status.Ok)
					{
						return;
					}
				}
				// cover admission, cancellation before publication and its borrowed change view
				for phase: int = 0; phase < 3; phase += 1
				{
					if phase == 1 && !testing.expect_value(t, destruction.session_cancel(&session, roots[0]), destruction.Session_Status.Ok)
					{
						return;
					}
					if phase == 2
					{
						if !testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
						{
							return;
						}
						count: int;
						count, status = destruction.session_commit(&session, 1);
						if !testing.expect_value(t, status, destruction.Session_Status.Pending) || !testing.expect_value(t, count, 1)
						{
							return;
						}
						changes: []destruction.Session_Change = destruction.session_changes(&session);
						if !testing.expect_value(t, len(changes), 1)
						{
							return;
						}
						testing.expect_value(t, changes[0].parent, roots[0]);
						testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Cancelled);
						testing.expect_value(t, len(changes[0].children), 0);
					}
					if !testing.expect_value(t, destruction.session_unregister(&session, roots[0]), destruction.Session_Status.Busy)
					{
						return;
					}
					body: physics.Body_Handle;
					body, status = destruction.session_body(&session, roots[0]);
					testing.expect_value(t, status, destruction.Session_Status.Ok);
					testing.expect_value(t, body, bodies[0]);
					actual: physics.Body_State;
					actual, physics_status = physics.body_get(&world, bodies[0]);
					testing.expect_value(t, physics_status, physics.Status.Ok);
					testing.expect_value(t, actual, states[0]);
					_, physics_status = physics.shape_borrow_typed(&world, shapes[0], simulation.Convex_Hull);
					testing.expect_value(t, physics_status, physics.Status.Ok);
					geometry: destruction.Session_Geometry;
					geometry, status = destruction.session_geometry(&session, roots[0]);
					if !testing.expect_value(t, status, destruction.Session_Status.Ok)
					{
						return;
					}
					testing.expect_value(t, cooking.cooked_hull_validate(geometry.hull), physics.Status.Ok);
					testing.expect_value(t, source.ctx.live_assets, 1);
				}
				if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok) ||
					!testing.expect_value(t, destruction.session_unregister(&session, roots[0]), destruction.Session_Status.Ok)
				{
					return;
				}
				_, status = destruction.session_body(&session, roots[0]);
				testing.expect_value(t, status, destruction.Session_Status.Stale);
				_, physics_status = physics.body_get(&world, bodies[0]);
				if ownership == .Borrowed
				{
					testing.expect_value(t, physics_status, physics.Status.Ok);
					testing.expect_value(t, cooking.cooked_hull_validate(&source.hull), physics.Status.Ok);
				}
				else
				{
					testing.expect(t, physics_status != .Ok);
					testing.expect_value(t, source.ctx.live_assets, 0);
				}
				_, physics_status = physics.shape_borrow_typed(&world, shapes[0], simulation.Convex_Hull);
				testing.expect(t, (physics_status == .Ok) == (ownership == .Borrowed));
				// the cancelled prefix must not block the independent request already queued
				count: int;
				count, status = destruction.session_commit(&session, 1);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
				{
					return;
				}
				changes: []destruction.Session_Change = destruction.session_changes(&session);
				if !testing.expect_value(t, len(changes), 1)
				{
					return;
				}
				testing.expect_value(t, changes[0].parent, roots[1]);
				testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Ready);
				if !testing.expect_value(t, len(changes[0].children), 1)
				{
					return;
				}
				child: destruction.Fracture_Token = changes[0].children[0];
				testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
				testing.expect_value(t, destruction.session_unregister(&session, child), destruction.Session_Status.Ok);
			}
			testing.expect_value(t, tracker.current_memory_allocated, i64(0));
			testing.expect_value(t, len(tracker.allocation_map), 0);
			testing.expect_value(t, len(tracker.bad_free_array), 0);
		}
	}

	@(test)
	hierarchy_admission_reserves_source_until_cancel_acknowledgement :: proc (t: ^testing.T)
	{
		source: Asset_Test_Fixture;
		if !testing.expect_value(t, asset_test_fixture_init(&source), physics.Status.Ok)
		{
			return;
		}
		defer asset_test_fixture_destroy(&source);
		chunks: [4]destruction.Chunk;
		for &chunk, index in chunks
		{
			chunk = asset_test_chunk();
			chunk.local_pose.position.z = f32(2 * index - 3);
		}
		bonds: [3]destruction.Bond;
		for &bond, index in bonds
		{
			bond = {a=destruction.Chunk_ID(index), b=destruction.Chunk_ID(index + 1), normal={0, 0, 1}, area=4, strength=5};
		}
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&source.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=source.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		frontier_chunks: [2]destruction.Chunk = {chunks[1], chunks[2]};
		frontier: destruction.Asset;
		frontier, asset_status = destruction.asset_create(&source.ctx,
			{chunks=frontier_chunks[:], bonds=bonds[:1], shape_slots=source.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&frontier), destruction.Asset_Status.Ok);
		world: physics.World;
		description: physics.World_Description = physics.world_description_default();
		description.gravity, description.threading.worker_count = {}, 1;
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
		root, status = destruction.session_create_compound(&session, {asset=&asset, pose=physics.pose({}), material=physics.material_default()});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		damage: [1]destruction.Session_Damage = {{bond=1, amount=5}};
		_, status = destruction.session_submit_damage(&session, root, damage[:]);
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
		if !testing.expect_value(t, len(changes[0].children), 2)
		{
			return;
		}
		children: [2]destruction.Fracture_Token = {changes[0].children[0], changes[0].children[1]};
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		health: [1]f32 = {5};
		_, status = destruction.session_expand_hierarchy(&session, children[0], &frontier, health[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		damage[0] = {bond=2, amount=2};
		_, status = destruction.session_submit_damage(&session, children[1], damage[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Busy)
		{
			return;
		}
		_, status = destruction.session_expand_hierarchy(&session, children[1], &frontier, health[:]);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		_, status = destruction.session_submit_cut(&session, children[1], {normal={1, 0, 0}}, 1, jobs_test_limits());
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		testing.expect_value(t, destruction.session_cancel(&session, children[0]), destruction.Session_Status.Ok);
		_, status = destruction.session_submit_damage(&session, children[1], damage[:]);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok);
		count: int;
		count, status = destruction.session_commit(&session, 1);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, count, 1);
		changes = destruction.session_changes(&session);
		testing.expect_value(t, changes[0].publication.state, destruction.Fracture_Job_State.Cancelled);
		_, status = destruction.session_submit_damage(&session, children[1], damage[:]);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		// rejected sibling damage must not reduce the original five-unit health
		for amount, index in ([2]f32{3, 2})
		{
			damage[0].amount = amount;
			_, status = destruction.session_submit_damage(&session, children[1], damage[:]);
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
			changes = destruction.session_changes(&session);
			testing.expect_value(t, len(changes[0].children), 0 if index == 0 else 2);
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		}
	}

	@(test)
	hierarchy_activation_preserves_frontier_mass_and_untouched_siblings :: proc (t: ^testing.T)
	{
		fixture: Runtime_Cut_Test_Fixture;
		if !testing.expect_value(t, runtime_cut_test_init(t, &fixture), physics.Status.Ok)
		{
			return;
		}
		defer runtime_cut_test_destroy(t, &fixture);
		points: [8]physics.Vector3;
		for index: int = 0; index < 8; index += 1
		{
			points[index] = {f32(index & 1) - 0.5, f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
		}
		half: cooking.Cooked_Hull;
		cooked_status: physics.Status;
		half, cooked_status = cooking.cook_hull(&fixture.source.ctx, points[:]);
		if !testing.expect_value(t, cooked_status, physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, cooking.cooked_hull_destroy(&half), physics.Status.Ok);
		chunks: [2]destruction.Chunk;
		for &chunk, index in chunks
		{
			chunk = {local_pose=physics.pose({f32(index) - 0.5, 0, 0}), mass=6,
				material=physics.material_default(), parent=destruction.CHUNK_ID_NONE, support=.Support};
		}
		bonds: [1]destruction.Bond = {{a=0, b=1, normal={1, 0, 0}, area=4, strength=5}};
		slots: [1]^cooking.Cooked_Hull = {&half};
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.source.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		session: destruction.Session;
		if !testing.expect_value(t, destruction.session_init(&session, {world=&fixture.world, allocator=context.allocator,
			worker_count=1, jobs_per_worker=8, bytes_per_worker=1 << 24}), destruction.Session_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		root: destruction.Fracture_Token = session_test_register(t, &session, &fixture);
		other_shape: physics.Shape_Handle;
		other_shape, _ = physics.shape_add(&fixture.world, physics.box(2, 2, 2));
		other_state: physics.Body_State = fixture.original;
		other_state.collidable.shape = other_shape;
		other_state.pose.position.x += 20;
		other: physics.Body_Handle;
		other, _ = physics.body_add(&fixture.world, other_state);
		health: [1]f32 = {3};
		status: destruction.Session_Status;
		_, status = destruction.session_expand_hierarchy(&session, root, &asset, health[:]);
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
		if !testing.expect_value(t, len(changes[0].children), 1)
		{
			return;
		}
		frontier: destruction.Fracture_Token = changes[0].children[0];
		body: physics.Body_Handle;
		body, _ = destruction.session_body(&session, frontier);
		actual: physics.Body_State;
		actual, _ = physics.body_get(&fixture.world, body);
		testing.expect_value(t, actual.pose, fixture.original.pose);
		testing.expect_value(t, actual.velocity, fixture.original.velocity);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		geometry: destruction.Session_Geometry;
		geometry, _ = destruction.session_geometry(&session, frontier);
		testing.expect_value(t, len(geometry.members), 2);
		testing.expect_value(t, geometry.mass, f32(12));
		testing.expect_value(t, geometry.local_center, physics.Vector3{});
		for hit: int = 0; hit < 2; hit += 1
		{
			damage: [1]destruction.Session_Damage = {{bond=0, amount=2}};
			_, status = destruction.session_submit_damage(&session, frontier, damage[:]);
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
			changes = destruction.session_changes(&session);
			testing.expect_value(t, len(changes[0].children), 0 if hit == 0 else 2);
			if hit == 1
			{
				mass: f32;
				for child in changes[0].children
				{
					view: destruction.Session_Geometry;
					view, _ = destruction.session_geometry(&session, child);
					testing.expect_value(t, len(view.members), 1);
					mass += view.mass;
				}
				testing.expect_value(t, mass, f32(12));
			}
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		}
		unchanged: physics.Body_State;
		unchanged, _ = physics.body_get(&fixture.world, other);
		testing.expect_value(t, unchanged, other_state);
		view: physics.Active_Body_View;
		view, _ = physics.active_body_view(&fixture.world);
		testing.expect_value(t, view.count, 3);
	}
}
