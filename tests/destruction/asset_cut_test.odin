#+vet !unused-imports

package destruction_tests

import "core:math"
import "core:testing"
import architecture "architecture"
import native_math "entasis:math"
import threading "entasis:threading"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

asset_update_test_rotate :: proc "contextless" (q: physics.Quaternion, v: physics.Vector3) -> [3]f64
{
	u: [3]f64 = {f64(q.x), f64(q.y), f64(q.z)};
	p: [3]f64 = {f64(v.x), f64(v.y), f64(v.z)};
	cross: [3]f64 = {u[1] * p[2] - u[2] * p[1], u[2] * p[0] - u[0] * p[2], u[0] * p[1] - u[1] * p[0]};
	second: [3]f64 = {u[1] * cross[2] - u[2] * cross[1], u[2] * cross[0] - u[0] * cross[2], u[0] * cross[1] - u[1] * cross[0]};
	return p + 2 * (f64(q.w) * cross + second);
}

@(test)
compound_plane_selection_is_conservative_in_child_frames :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	for rotation: int = 0; rotation < 12; rotation += 1
	{
		angle: f64 = f64(rotation) * 0.137;
		q: physics.Quaternion = {x=f32(math.sin(angle) / 3), y=f32(2 * math.sin(angle) / 3), z=f32(2 * math.sin(angle) / 3), w=f32(math.cos(angle))};
		for shift: int = 0; shift < 3; shift += 1
		{
			chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
			for &child, index in chunks
			{
				child.local_pose.orientation = q;
				child.local_pose.position = {f32(index * 8 - 8 + shift * 16), f32(shift * 4), f32(-shift * 3)};
			}
			asset: destruction.Asset;
			asset_status: destruction.Asset_Status;
			asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], shape_slots=fixture.slots[:]});
			testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
			bounds: [1]destruction.Asset_Cut_Bounds;
			view: destruction.Asset_Cut_View;
			status: destruction.Asset_Update_Status;
			view, status = destruction.asset_cut_view_prepare(&asset, {}, bounds[:]);
			testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
			ids: [3]destruction.Chunk_ID = {0, 1, 2};
			out: [3]destruction.Asset_Cut_Child;
			for plane_index: int = 0; plane_index < 17; plane_index += 1
			{
				plane: cooking.Convex_Clip_Plane = {normal={1, f32(plane_index % 3 - 1), 0.25}, offset=f64(plane_index * 3 - 16)};
				if plane_index == 0
				{
					plane = {normal={1, 0, 0}, offset=1};
				}
				count: int;
				count, status = destruction.asset_cut_select(view, {}, plane, ids[:], out[:]);
				testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
				testing.expect_value(t, count, 3);
				n: [3]f64 = {f64(plane.normal.x), f64(plane.normal.y), f64(plane.normal.z)};
				length: f64 = math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
				n /= length;
				for child, id in chunks
				{
					for point: int = 0; point < 8; point += 1
					{
						p: physics.Vector3 = simulation.convex_hull_get_point(&fixture.hull.hull, point);
						world: [3]f64 = asset_update_test_rotate(q, p) + [3]f64{f64(child.local_pose.position.x), f64(child.local_pose.position.y), f64(child.local_pose.position.z)};
						distance: f64 = (n[0] * world[0] + n[1] * world[1] + n[2] * world[2]) - plane.offset / length;
						local: cooking.Convex_Clip_Plane = out[id].plane;
						actual: f64 = f64(local.normal.x) * f64(p.x) + f64(local.normal.y) * f64(p.y) + f64(local.normal.z) * f64(p.z) - local.offset;
						testing.expect(t, abs(distance - actual) <= out[id].transform_error + 1e-11);
						if out[id].kind == .Front
						{
							testing.expect(t, distance > 0);
						}
						if out[id].kind == .Back
						{
							testing.expect(t, distance < 0);
						}
					}
				}
			}
			testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		}
	}
}

@(test)
compound_selection_rejects_stale_invalid_and_short_inputs :: proc (t: ^testing.T)
{
	f: Asset_Update_Test_Fixture;
	asset_update_test_fixture_init(t, &f);
	defer asset_update_test_fixture_destroy(t, &f);
	for variant: int = 0; variant < 14; variant += 1
	{
		ids: [3]destruction.Chunk_ID = {0, 1, 2};
		plane: cooking.Convex_Clip_Plane = {normal={1, 0, 0}};
		token: destruction.Fracture_Token = f.view.token;
		out: [3]destruction.Asset_Cut_Child;
		backing: []destruction.Asset_Cut_Child = out[:];
		expected: destruction.Asset_Update_Status = .Invalid_Plane;
		switch variant
		{
			case 0:
				plane.normal = {};
			case 1:
				plane.normal.x = math.nan_f32();
			case 2:
				plane.offset = math.inf_f64(1);
			case 3:
				plane.normal.y = math.inf_f32(-1);
			case 4:
				plane.offset = math.nan_f64();
			case 5:
				plane.normal.x = 1e-40;
				plane.offset = math.F64_MAX;
			case 6:
				token.object += 1;
				expected = .Stale;
			case 7:
				token.generation += 1;
				expected = .Stale;
			case 8:
				token.revision += 1;
				expected = .Stale;
			case 9:
				ids[0] = -1;
				expected = .Invalid_Argument;
			case 10:
				ids[2] = 3;
				expected = .Invalid_Argument;
			case 11:
				ids[2] = 1;
				expected = .Invalid_Argument;
			case 12:
				ids = {2, 1, 0};
				expected = .Invalid_Argument;
			case 13:
				backing = out[:2];
				expected = .Capacity_Missing;
		}
		count: int;
		status: destruction.Asset_Update_Status;
		count, status = destruction.asset_cut_select(f.view, token, plane, ids[:], backing);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, status, expected);
	}
	ids: [3]destruction.Chunk_ID = {0, 1, 2};
	out: [3]destruction.Asset_Cut_Child;
	count: int;
	status: destruction.Asset_Update_Status;
	count, status = destruction.asset_cut_select(f.view, f.view.token, {normal={1, 0, 0}}, ids[:], out[:]);
	testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
	testing.expect_value(t, count, 3);
	testing.expect_value(t, out[0].kind, cooking.Convex_Cut_Kind.Back);
	testing.expect_value(t, out[1].kind, cooking.Convex_Cut_Kind.Split);
	testing.expect_value(t, out[2].kind, cooking.Convex_Cut_Kind.Front);
}

@(test)
compound_selected_planes_drive_rotated_child_jobs_and_revision :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok);
	defer asset_test_fixture_destroy(&fixture);
	for iteration: int = 0; iteration < 12; iteration += 1
	{
		chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
		for &chunk, id in chunks
		{
			angle: f64 = 0.1 + f64(iteration + id) * 0.017;
			chunk.local_pose.position = {f32(4 * id - 4), f32(id) * 0.05, 0};
			chunk.local_pose.orientation = {z=f32(math.sin(angle)), w=f32(math.cos(angle))};
		}
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], shape_slots=fixture.slots[:]});
		testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
		view: destruction.Asset_Cut_View;
		bounds: [1]destruction.Asset_Cut_Bounds;
		status: destruction.Asset_Update_Status;
		view, status = destruction.asset_cut_view_prepare(&asset, jobs_test_request().token, bounds[:]);
		testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
		plane: cooking.Convex_Clip_Plane = {normal={0, 1, 0}, offset=0.17};
		members: [3]destruction.Chunk_ID = {0, 1, 2};
		selected: [3]destruction.Asset_Cut_Child;
		count: int;
		count, status = destruction.asset_cut_select(view, view.token, plane, members[:], selected[:]);
		testing.expect_value(t, count, 3);
		testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
		worker: destruction.Fracture_Worker;
		testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 3, 1 << 32, 128), physics.Status.Ok);
		jobs: [3]destruction.Fracture_Job;
		tokens: [3]destruction.Fracture_Token;
		publications: [3]destruction.Fracture_Publication;
		for &job, index in jobs
		{
			testing.expect_value(t, selected[index].kind, cooking.Convex_Cut_Kind.Split);
			request: destruction.Fracture_Request = jobs_test_request(100 + u64(index));
			request.plane = selected[index].plane;
			request.mass = 1;
			testing.expect_value(t, destruction.fracture_job_prepare(&worker, &job, &fixture.hull, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok);
			advance: destruction.Fracture_Job_Status;
			advance, _ = destruction.fracture_job_advance(&job, 4);
			testing.expect_value(t, advance, destruction.Fracture_Job_Status.Ok);
			tokens[index] = request.token;
			for point in job.result.provenance.cap
			{
				p: [3]f64 = asset_update_test_rotate(chunks[index].local_pose.orientation, point.position);
				testing.expect(t, abs(p[1] + f64(chunks[index].local_pose.position.y) - plane.offset) < 3e-6);
			}
		}
		collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[:], tokens[:], 0, publications[:], 3);
		testing.expect_value(t, collection.count, 3);
		cuts: [3]destruction.Asset_Chunk_Cut;
		for &cut, index in cuts
		{
			cut = {chunk=destruction.Chunk_ID(index), publication=publications[index]};
		}
		w: Asset_Update_Test_Workspace;
		next: destruction.Fracture_Token = view.token;
		next.revision += 1;
		revision: destruction.Asset_Revision;
		revision, status = destruction.asset_revision_create(&fixture.ctx, view, view.token, next, cuts[:], nil, asset_update_test_limits(), asset_update_test_workspace(&w));
		if testing.expect_value(t, status, destruction.Asset_Update_Status.Ok)
		{
			asset_update_test_physical(t, &asset, &revision.asset);
			testing.expect_value(t, destruction.asset_revision_destroy(&revision), destruction.Asset_Update_Status.Ok);
		}
		for &job in jobs
		{
			testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
		}
		testing.expect_value(t, destruction.fracture_worker_destroy(&worker), physics.Status.Ok);
		testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	}
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	compound_ring_runtime_recut_preserves_void_and_motion :: proc (t: ^testing.T)
	{
		kit: architecture.Asset_Kit;
		description: architecture.Ring_Description = architecture.ring_description_default();
		description.density = 1;
		defer testing.expect_value(t, architecture.asset_kit_destroy(&kit), physics.Status.Ok);
		if !testing.expect_value(t, architecture.ring_create(&kit, description, context.allocator), physics.Status.Ok)
		{
			return;
		}
		dispatcher: threading.Thread_Dispatcher;
		if !testing.expect_value(t, threading.thread_dispatcher_initialize_with_allocator(&dispatcher, 4, context.allocator, 128), threading.Threading_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, threading.thread_dispatcher_shutdown(&dispatcher), threading.Threading_Status.Ok);
		pool: physics.Buffer_Pool;
		world: physics.World;
		if !testing.expect_value(t, physics.buffer_pool_init_with_allocator(&pool, context.allocator, 128, 1), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.buffer_pool_destroy(&pool), physics.Status.Ok);
		world_description: physics.World_Description = physics.world_description_default();
		world_description.threading.worker_count = 4;
		world_description.threading.external_dispatcher = &dispatcher.boundary;
		if !testing.expect_value(t, physics.world_init_with_pool_and_allocation_scope(&world, world_description, &pool, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		session: destruction.Session;
		if !testing.expect_value(t, destruction.session_init(&session, {world=&world, dispatcher=&dispatcher, worker_count=4,
			allocator=context.allocator, jobs_per_worker=32, bytes_per_worker=128 << 20}), destruction.Session_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		root: destruction.Fracture_Token;
		status: destruction.Session_Status;
		root, status = destruction.session_create_compound(&session, {asset=&kit.asset, interfaces=kit.interfaces,
			pose=physics.pose({0, 30, 0}), velocity=physics.velocity({1, 2, -3}, {0.1, -0.2, 0.3}),
			activity=physics.body_activity(-1, 255), material=physics.material_default(), application=24});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		hit_status: physics.Status;
		_, hit_status = physics.ray_cast_closest(&world, physics.ray({0, 35, 0}, {0, -1, 0}, 10));
		testing.expect_value(t, hit_status, physics.Status.Not_Found);
		live: [16]destruction.Fracture_Token;
		live[0] = root;
		count: int = 1;
		planes: [2]cooking.Convex_Clip_Plane = {{normal={0.8, 0.15, 0.58}, offset=0.7}, {normal={0.2, 0.6, 1}, offset=0.3}};
		for plane, ordinal in planes
		{
			selected: int;
			largest: f32;
			for index: int = 0; index < count; index += 1
			{
				geometry: destruction.Session_Geometry;
				geometry, _ = destruction.session_geometry(&session, live[index]);
				if geometry.mass > largest
				{
					selected, largest = index, geometry.mass;
				}
			}
			old_bodies: [16]physics.Body_Handle;
			old_states: [16]physics.Body_State;
			for index: int = 0; index < count; index += 1
			{
				old_bodies[index], _ = destruction.session_body(&session, live[index]);
				old_states[index], _ = physics.body_get(&world, old_bodies[index]);
			}
			parent: physics.Body_State = old_states[selected];
			_, status = destruction.session_submit_cut(&session, live[selected], plane, u64(ordinal + 1), jobs_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, destruction.session_execute(&session, .Mailbox), destruction.Session_Status.Ok)
			{
				return;
			}
			_, status = destruction.session_commit(&session, 1);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			changes: []destruction.Session_Change = destruction.session_changes(&session);
			if !testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok) ||
				!testing.expect(t, len(changes[0].children) >= 2)
			{
				return;
			}
			testing.expect(t, changes[0].asset_revision != nil);
			for index: int = 0; index < count; index += 1
			{
				if index != selected
				{
					body: physics.Body_Handle;
					body, _ = destruction.session_body(&session, live[index]);
					current: physics.Body_State;
					current, _ = physics.body_get(&world, body);
					testing.expect_value(t, body, old_bodies[index]);
					testing.expect_value(t, current, old_states[index]);
				}
			}
			for child, index in changes[0].children
			{
				body: physics.Body_Handle;
				body, _ = destruction.session_body(&session, child);
				current: physics.Body_State;
				current, _ = physics.body_get(&world, body);
				r: physics.Vector3 = native_math.vector3_subtract(current.pose.position, parent.pose.position);
				expected: physics.Vector3 = native_math.vector3_add(parent.velocity.linear, native_math.vector3_cross(parent.velocity.angular, r));
				testing.expect(t, native_math.vector3_length(native_math.vector3_subtract(current.velocity.linear, expected)) < 2e-4);
				testing.expect_value(t, current.velocity.angular, parent.velocity.angular);
				testing.expect_value(t, current.pose.orientation, parent.pose.orientation);
				if index == 0
				{
					live[selected] = child;
				}
				else
				{
					live[count] = child;
					count += 1;
				}
			}
			asset: ^destruction.Asset = &changes[0].asset_revision.asset;
			mass_backing: [128]physics.Compound_Mass_Child;
			mass_data: destruction.Split_Mass_Data;
			mass_status: destruction.Split_Status;
			mass_data, mass_status = destruction.split_mass_prepare(asset, mass_backing[:]);
			testing.expect_value(t, mass_status, destruction.Split_Status.Ok);
			properties: physics.Compound_Mass_Properties;
			properties_status: physics.Status;
			properties, properties_status = physics.compound_mass_properties_precomputed(mass_data.children);
			testing.expect_value(t, properties_status, physics.Status.Ok);
			testing.expect(t, abs(properties.mass - kit.properties.mass) < 1e-3);
			testing.expect(t, native_math.vector3_length(native_math.vector3_subtract(properties.center, kit.properties.center)) < 1e-4);
			actual_tensor: Split_Test_Matrix = split_test_matrix(properties.inertia_tensor);
			expected_tensor: Split_Test_Matrix = split_test_matrix(kit.properties.inertia_tensor);
			for row: int = 0; row < 3; row += 1
			{
				for column: int = 0; column < 3; column += 1
				{
					testing.expect(t, abs(actual_tensor[row][column] - expected_tensor[row][column]) < 0.02 + abs(expected_tensor[row][column]) * 1e-4);
				}
			}
			// a separating hull plane proves the entire central clear disk stays
			// outside every material section, including all newly generated caps
			for chunk in asset.chunks
			{
				hull: ^physics.Convex_Hull = &asset.shape_slots[int(chunk.shape_slot)].hull;
				origin: physics.Vector3 = native_math.quaternion_transform(native_math.vector3_negate(chunk.local_pose.position),
					native_math.quaternion_conjugate(chunk.local_pose.orientation));
				separation: f32;
				for face: int = 0; face < int(hull.face_start_indices.length); face += 1
				{
					normal: physics.Vector3;
					offset: f32;
					normal, offset = simulation.convex_hull_get_face_plane(hull, face);
					separation = max(separation, native_math.vector3_dot(normal, origin) - offset);
				}
				testing.expect(t, separation > description.inner_radius * f32(math.cos(math.PI / f64(description.segments))) - 1e-3);
			}
			caps: int;
			for token in live[:count]
			{
				geometry: destruction.Session_Geometry;
				geometry, _ = destruction.session_geometry(&session, token);
				for member in geometry.members
				{
					faces: []destruction.Session_Face_Kind;
					face_status: destruction.Session_Status;
					faces, face_status = destruction.session_chunk_faces(&session, token, member);
					testing.expect_value(t, face_status, destruction.Session_Status.Ok);
					for kind in faces
					{
						if kind == .Fracture
						{
							caps += 1;
						}
					}
				}
			}
			testing.expect(t, caps >= 4);
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
			for step: int = 0; step < 12; step += 1
			{
				testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
			}
		}
		testing.expect(t, count >= 3);
	}
}
