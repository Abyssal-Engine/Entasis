package destruction_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

Cut_Bonds_Test_Storage :: struct
{
	edits: [8]destruction.Asset_Bond_Edit,
	bonds: [16]destruction.Bond,
	interfaces: [16]destruction.Bond_Interface,
	vertices: [128]physics.Vector3,
	chunk_backs: [16]destruction.Chunk_ID,
}

cut_bonds_test_workspace :: proc "contextless" (storage: ^Cut_Bonds_Test_Storage) -> destruction.Cut_Bonds_Workspace
{
	return {edits=storage.edits[:], bonds=storage.bonds[:], interfaces=storage.interfaces[:],
		vertices=storage.vertices[:], chunk_backs=storage.chunk_backs[:]};
}

// independent projected area of the Float32 coordinates that another cut reads
cut_bonds_test_ring_area :: proc "contextless" (vertices: []physics.Vector3, normal: physics.Vector3) -> f64
{
	origin: physics.Vector3 = vertices[0];
	axis: [3]f64 = {f64(normal.x), f64(normal.y), f64(normal.z)};
	area: f64;
	for index: int = 1; index + 1 < len(vertices); index += 1
	{
		a, b: physics.Vector3 = vertices[index], vertices[index + 1];
		edge_a: [3]f64 = {f64(a.x) - f64(origin.x), f64(a.y) - f64(origin.y), f64(a.z) - f64(origin.z)};
		edge_b: [3]f64 = {f64(b.x) - f64(origin.x), f64(b.y) - f64(origin.y), f64(b.z) - f64(origin.z)};
		area += cooking.convex_clip_dot64(axis, cooking.convex_clip_cross64(edge_a, edge_b));
	}
	return abs(area) * 0.5;
}

@(test)
cut_bonds_oblique_square_revision_and_recut_conserve_area_health :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [4]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position = {0, 0, -1};
	chunks[1].local_pose.position = {0, 0, 1};
	chunks[2].local_pose.position = {5, 0, -1};
	chunks[3].local_pose.position = {5, 0, 1};
	bonds: [2]destruction.Bond = {
		{a=2, b=3, centroid={5, 0, 0}, normal={0, 0, 1}, area=4, strength=8},
		{a=0, b=1, normal={0, 0, 1}, area=4, strength=8},
	};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	square: [4]physics.Vector3 = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
	untouched: [4]physics.Vector3 = {{4, -1, 0}, {6, -1, 0}, {6, 1, 0}, {4, 1, 0}};
	interfaces: [2]destruction.Bond_Interface = {{vertices=untouched[:]}, {vertices=square[:]}};
	worker: destruction.Fracture_Worker;
	if !testing.expect_value(t, destruction.fracture_worker_init(&worker, context.allocator, 4, 1 << 32, 128), physics.Status.Ok)
	{
		return;
	}
	defer destruction.fracture_worker_destroy(&worker);
	jobs: [4]destruction.Fracture_Job;
	defer
	{
		for &job in jobs
		{
			if job.worker != nil
			{
				testing.expect_value(t, destruction.fracture_job_release(&job), destruction.Fracture_Job_Status.Ok);
			}
		}
	}
	revisions: [2]destruction.Asset_Revision;
	defer
	{
		for index: int = len(revisions) - 1; index >= 0; index -= 1
		{
			if revisions[index].owner != nil
			{
				testing.expect_value(t, destruction.asset_revision_destroy(&revisions[index]), destruction.Asset_Update_Status.Ok);
			}
		}
	}
	instances: [3]destruction.Instance;
	ids: [3]destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	ids[0], instance_status = destruction.instance_reserve(instances[:], 0, &fixture.ctx, &asset);
	if !testing.expect_value(t, instance_status, destruction.Instance_Status.Ok)
	{
		return;
	}
	instance_count: int = 1;
	defer
	{
		for index: int = instance_count - 1; index >= 0; index -= 1
		{
			testing.expect_value(t, destruction.instance_release(instances[:], ids[index]), destruction.Instance_Status.Ok);
		}
	}
	commands: [1]destruction.Damage_Command;
	queue: destruction.Damage_Queue;
	damage_status: destruction.Damage_Status;
	queue, damage_status = destruction.damage_queue_bind(instances[:], commands[:]);
	testing.expect_value(t, damage_status, destruction.Damage_Status.Ok);
	damage: [1]destruction.Damage_Command = {{instance=ids[0], bond=1, amount=2}};
	testing.expect_value(t, destruction.damage_enqueue(&queue, damage[:]), destruction.Damage_Status.Ok);
	testing.expect_value(t, destruction.damage_apply(&queue, 1).status, destruction.Damage_Status.Ok);
	storage: [2]Cut_Bonds_Test_Storage;
	revision_storage: [2]Asset_Update_Test_Workspace;
	planes: [2]cooking.Convex_Clip_Plane = {{normal={1, 1, 0}, offset=0.5}, {normal={1, -1, 0}, offset=0.2}};
	current_asset: ^destruction.Asset = &asset;
	current_interfaces: []destruction.Bond_Interface = interfaces[:];
	token: destruction.Fracture_Token = jobs_test_request().token;
	for plane, pass in planes
	{
		bounds: [9]destruction.Asset_Cut_Bounds;
		view: destruction.Asset_Cut_View;
		status: destruction.Asset_Update_Status;
		view, status = destruction.asset_cut_view_prepare(current_asset, token, bounds[:]);
		testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
		cut_ids: [2]destruction.Chunk_ID = {0, 1};
		selected: [2]destruction.Asset_Cut_Child;
		selected_count: int;
		selected_count, status = destruction.asset_cut_select(view, token, plane, cut_ids[:], selected[:]);
		testing.expect_value(t, status, destruction.Asset_Update_Status.Ok);
		testing.expect_value(t, selected_count, 2);
		for child, index in selected
		{
			request: destruction.Fracture_Request = jobs_test_request(u64(pass * 2 + index));
			request.token = token;
			request.mass = current_asset.chunks[int(child.chunk)].mass;
			request.source_depth = u32(pass);
			request.plane = child.plane;
			source: ^cooking.Cooked_Hull = current_asset.shape_slots[int(current_asset.chunks[int(child.chunk)].shape_slot)];
			job: ^destruction.Fracture_Job = &jobs[pass * 2 + index];
			if !testing.expect_value(t, destruction.fracture_job_prepare(&worker, job, source, request, jobs_test_limits()), destruction.Fracture_Job_Status.Ok)
			{
				return;
			}
			job_status: destruction.Fracture_Job_Status;
			operations: u32;
			job_status, operations = destruction.fracture_job_advance(job, 4);
			testing.expect_value(t, job_status, destruction.Fracture_Job_Status.Ok);
			testing.expect_value(t, operations, u32(4));
		}
		publications: [2]destruction.Fracture_Publication;
		tokens: [2]destruction.Fracture_Token = {token, token};
		collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(jobs[pass * 2:pass * 2 + 2], tokens[:], 0, publications[:], 2);
		if !testing.expect_value(t, collection.count, 2)
		{
			return;
		}
		cuts: [2]destruction.Asset_Chunk_Cut = {{chunk=0, publication=publications[0]}, {chunk=1, publication=publications[1]}};
		result: destruction.Cut_Bonds_Result;
		bond_status: destruction.Cut_Bonds_Status;
		result, bond_status = destruction.cut_bonds_prepare(current_asset, plane, cut_ids[:], current_interfaces, cut_bonds_test_workspace(&storage[pass]));
		if !testing.expect_value(t, bond_status, destruction.Cut_Bonds_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, len(result.edits), 1);
		testing.expect_value(t, result.edits[0].bond, destruction.Bond_ID(1));
		testing.expect_value(t, len(result.edits[0].replacements), 2);
		front: destruction.Bond = result.edits[0].replacements[0];
		back: destruction.Bond = result.edits[0].replacements[1];
		testing.expect_value(t, front.a, destruction.Chunk_ID(0));
		testing.expect_value(t, front.b, destruction.Chunk_ID(1));
		testing.expect_value(t, back.a, destruction.Chunk_ID(len(current_asset.chunks)));
		testing.expect_value(t, back.b, destruction.Chunk_ID(len(current_asset.chunks) + 1));
		testing.expect(t, f64(front.area) + f64(back.area) <= f64(current_asset.bonds[1].area));
		if pass == 0
		{
			testing.expect_value(t, front.area, f32(1.125));
			testing.expect_value(t, back.area, f32(2.875));
			testing.expect_value(t, front.centroid, physics.Vector3{0.5, 0.5, 0});
		}
		for point, index in untouched
		{
			testing.expect_value(t, result.interfaces[0].vertices[index], point);
		}
		if pass == 1
		{
			testing.expect_value(t, len(result.interfaces[3].vertices), len(current_interfaces[2].vertices));
			for point, index in current_interfaces[2].vertices
			{
				testing.expect_value(t, result.interfaces[3].vertices[index], point);
			}
		}
		next: destruction.Fracture_Token = token;
		next.revision += 1;
		revisions[pass], status = destruction.asset_revision_create(&fixture.ctx, view, token, next, cuts[:], result.edits,
			asset_update_test_limits(), asset_update_test_workspace(&revision_storage[pass]));
		if !testing.expect_value(t, status, destruction.Asset_Update_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, len(revisions[pass].asset.bonds), len(result.interfaces));
		testing.expect_value(t, revisions[pass].asset.bonds[0], asset.bonds[0]);
		migration: destruction.Revision_Instance;
		migration, status = destruction.instance_revision_reserve(instances[:], ids[pass], pass + 1, &fixture.ctx,
			&revisions[pass], token, .Conserve_By_Area, 1 << 32);
		if !testing.expect_value(t, status, destruction.Asset_Update_Status.Ok)
		{
			return;
		}
		ids[pass + 1] = migration.target;
		instance_count += 1;
		total_health: f64;
		for health in instances[pass + 1].bond_health
		{
			total_health += f64(health);
		}
		testing.expect(t, total_health <= 14 && total_health > 13.99999);
		testing.expect_value(t, instances[0].bond_health[1], f32(6));
		current_asset = &revisions[pass].asset;
		current_interfaces = result.interfaces;
		token = next;
	}
	testing.expect_value(t, square, [4]physics.Vector3{{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}});
}

@(test)
cut_bonds_capacity_and_geometry_failures_preserve_source :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	bonds: [1]destruction.Bond = {{a=0, b=1, normal={0, 0, 1}, area=4, strength=8}};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	original: [4]physics.Vector3 = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
	vertices: [4]physics.Vector3 = original;
	interfaces: [1]destruction.Bond_Interface = {{vertices=vertices[:]}};
	cuts: [2]destruction.Chunk_ID = {0, 1};
	storage: Cut_Bonds_Test_Storage;
	layout: destruction.Cut_Bonds_Layout;
	status: destruction.Cut_Bonds_Status;
	layout, status = destruction.cut_bonds_storage_layout(&asset, interfaces[:]);
	testing.expect_value(t, status, destruction.Cut_Bonds_Status.Ok);
	for variant: int = 0; variant < 5; variant += 1
	{
		workspace: destruction.Cut_Bonds_Workspace = cut_bonds_test_workspace(&storage);
		switch variant
		{
			case 0: workspace.edits = workspace.edits[:layout.edits - 1];
			case 1: workspace.bonds = workspace.bonds[:layout.bonds - 1];
			case 2: workspace.interfaces = workspace.interfaces[:layout.interfaces - 1];
			case 3: workspace.vertices = workspace.vertices[:layout.vertices - 1];
			case 4: workspace.chunk_backs = workspace.chunk_backs[:layout.chunk_backs - 1];
		}
		result: destruction.Cut_Bonds_Result;
		result, status = destruction.cut_bonds_prepare(&asset, {normal={1, 1, 0}, offset=0.5}, cuts[:], interfaces[:], workspace);
		testing.expect_value(t, status, destruction.Cut_Bonds_Status.Capacity_Missing);
		testing.expect_value(t, len(result.edits), 0);
		testing.expect_value(t, len(result.interfaces), 0);
		testing.expect_value(t, vertices, original);
		testing.expect_value(t, asset.bonds[0], bonds[0]);
	}
	for variant: int = 0; variant < 5; variant += 1
	{
		vertices = original;
		plane: cooking.Convex_Clip_Plane = {normal={1, 1, 0}, offset=0.5};
		input_cuts: []destruction.Chunk_ID = cuts[:];
		expected: destruction.Cut_Bonds_Status;
		switch variant
		{
			case 0:
			vertices[2].z = 0.01;
			expected = .Nonplanar_Interface;
			case 1:
			vertices[2] = {0, -0.5, 0};
			expected = .Nonconvex_Interface;
			case 2:
			plane = {normal={0, 0, 1}};
			expected = .Ambiguous_Cut;
			case 3:
			input_cuts = cuts[:1];
			expected = .Ambiguous_Cut;
			case 4:
			for &point in vertices
			{
				point.y *= 1e-8;
			}
			expected = .Sliver;
		}
		before: [4]physics.Vector3 = vertices;
		result: destruction.Cut_Bonds_Result;
		result, status = destruction.cut_bonds_prepare(&asset, plane, input_cuts, interfaces[:], cut_bonds_test_workspace(&storage));
		testing.expect_value(t, status, expected);
		testing.expect_value(t, len(result.edits), 0);
		testing.expect_value(t, vertices, before);
		testing.expect_value(t, asset.bonds[0], bonds[0]);
	}
	// two adjacent cap intersections can narrow one ULP apart on a healthy
	// ring. both endpoints contribute to its measured area and moment
	narrowed: [5]physics.Vector3 = {{1, 1, 0}, {1.0000001192092896, 1, 0}, {3, 1, 0}, {3, 3, 0}, {1, 3, 0}};
	cap, cap_status := destruction.cut_bond_measure(narrowed[:], {0, 0, 1}, numerics=.Partition);
	testing.expect_value(t, cap_status, destruction.Cut_Bonds_Status.Ok);
	testing.expect_value(t, cap.area, f64(4));
	testing.expect_value(t, cap.centroid, [3]f64{2, 2, 0});
	_, cap_status = destruction.cut_bond_measure(narrowed[:], {0, 0, 1});
	testing.expect_value(t, cap_status, destruction.Cut_Bonds_Status.Sliver);
	// a cut through the middle cube leaves each authored end interface whole.
	// both incident bonds need edits, in Bond_ID order rather than endpoint order
	side_chunks: [3]destruction.Chunk = {asset_test_chunk(), asset_test_chunk(), asset_test_chunk()};
	side_chunks[0].local_pose.position.x = -2;
	side_chunks[2].local_pose.position.x = 2;
	side_bonds: [2]destruction.Bond = {
		{a=1, b=2, centroid={1, 0, 0}, normal={1, 0, 0}, area=4, strength=8},
		{a=0, b=1, centroid={-1, 0, 0}, normal={1, 0, 0}, area=4, strength=8},
	};
	side_asset: destruction.Asset;
	side_asset, asset_status = destruction.asset_create(&fixture.ctx, {chunks=side_chunks[:], bonds=side_bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&side_asset);
	right: [4]physics.Vector3 = {{1, -1, -1}, {1, 1, -1}, {1, 1, 1}, {1, -1, 1}};
	left: [4]physics.Vector3 = {{-1, -1, -1}, {-1, 1, -1}, {-1, 1, 1}, {-1, -1, 1}};
	side_interfaces: [2]destruction.Bond_Interface = {{vertices=right[:]}, {vertices=left[:]}};
	side_cuts: [1]destruction.Chunk_ID = {1};
	result: destruction.Cut_Bonds_Result;
	result, status = destruction.cut_bonds_prepare(&side_asset, {normal={1, 0, 0}}, side_cuts[:], side_interfaces[:], cut_bonds_test_workspace(&storage));
	if !testing.expect_value(t, status, destruction.Cut_Bonds_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, len(result.edits), 2);
	for edit, index in result.edits
	{
		testing.expect_value(t, edit.bond, destruction.Bond_ID(index));
		testing.expect_value(t, len(edit.replacements), 1);
		testing.expect_value(t, edit.replacements[0].area, f32(4));
		testing.expect_value(t, edit.replacements[0].strength, f32(8));
		for point, vertex in side_interfaces[index].vertices
		{
			testing.expect_value(t, result.interfaces[index].vertices[vertex], point);
		}
	}
	testing.expect_value(t, result.edits[0].replacements[0].a, destruction.Chunk_ID(1));
	testing.expect_value(t, result.edits[0].replacements[0].b, destruction.Chunk_ID(2));
	testing.expect_value(t, result.edits[1].replacements[0].a, destruction.Chunk_ID(0));
	testing.expect_value(t, result.edits[1].replacements[0].b, destruction.Chunk_ID(3));
	cut_bonds_test_partition_area_admission(t, &fixture);
}

cut_bonds_test_partition_area_admission :: proc (t: ^testing.T, fixture: ^Asset_Test_Fixture)
{
	world: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.gravity, description.allocator = {}, context.allocator;
	if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position, chunks[0].anchor = {0, 64, -1}, .World;
	chunks[1].local_pose.position = {0, 64, 1};
	original: [4]physics.Vector3 = {{-1, 64.98, 0}, {1, 64.98, 0}, {1, 65, 0}, {-1, 65, 0}};
	vertices: [4]physics.Vector3 = original;
	normal: physics.Vector3 = {0, 0, 1};
	measured: f64 = cut_bonds_test_ring_area(vertices[:], normal);
	for variant: int = 0; variant < 6; variant += 1
	{
		// both signs of narrow Float32 ring rounding exceed the old relative
		// test. a substantial understatement is a real budget reduction
		area: f64 = measured;
		numerics: destruction.Cut_Bond_Numerics = .Partition;
		expected: destruction.Runtime_Cut_Status = .Ok;
		switch variant
		{
			case 0: area += 2e-6;
			case 1: area -= 2e-6;
			case 2: area *= 0.6;
			case 3:
				area += 0.001;
				expected = .Physical_Rejected;
			case 4:
				area -= 2e-6;
				numerics = .Binary;
				expected = .Physical_Rejected;
			case 5:
				numerics = .Binary;
		}
		bonds: [1]destruction.Bond = {{a=0, b=1, centroid={0, 64.99, 0}, normal=normal, area=f32(area), strength=8}};
		asset, asset_status := destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		session: destruction.Session;
		if !testing.expect_value(t, destruction.session_init(&session,
			{world=&world, allocator=context.allocator, worker_count=1, jobs_per_worker=8, bytes_per_worker=1 << 26}),
			destruction.Session_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		interfaces: [1]destruction.Bond_Interface = {{vertices=vertices[:], numerics=numerics}};
		root, status := destruction.session_create_compound(&session, {
			asset=&asset, interfaces=interfaces[:], pose=physics.pose({}), material=physics.material_default(),
		});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		body, _ := destruction.session_body(&session, root);
		before, body_status := physics.body_get(&world, body);
		if !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return;
		}
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}}, {normal={-1, 0, 0}, offset=2},
			{normal={0, 1, 0}, offset=66}, {normal={0, 0, 1}, offset=4},
		};
		member_fracture_test_planes(&session, root, planes[:]);
		_, status = destruction.session_submit_member_fracture(&session, root,
			{chunk=1, planes=planes[:], plane_id=52, cohesion_strength_per_area=10}, member_fracture_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&session);
		if !testing.expect_value(t, len(changes), 1) ||
			!testing.expect_value(t, changes[0].cut_status, expected)
		{
			return;
		}
		change: destruction.Session_Change = changes[0];
		testing.expect_value(t, vertices, original);
		testing.expect_value(t, asset.bonds[0], bonds[0]);
		if expected != .Ok
		{
			testing.expect_value(t, change.clip_status, cooking.Convex_Clip_Status.Ambiguous_Cut);
			testing.expect(t, change.asset_revision == nil);
			testing.expect_value(t, len(change.children), 0);
			current_body, route_status := destruction.session_body(&session, root);
			after, after_status := physics.body_get(&world, current_body);
			testing.expect_value(t, route_status, destruction.Session_Status.Ok);
			testing.expect_value(t, current_body, body);
			testing.expect_value(t, after_status, physics.Status.Ok);
			testing.expect_value(t, after, before);
			if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
			{
				return;
			}
			view, view_status := destruction.session_component_view(&session, root);
			if !testing.expect_value(t, view_status, destruction.Session_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, view.geometry.asset, &asset);
			testing.expect_value(t, view.bond_health[0], bonds[0].strength);
			continue;
		}
		if !testing.expect_value(t, len(change.children), 2) ||
			!testing.expect(t, change.asset_revision != nil)
		{
			return;
		}
		support: destruction.Fracture_Token = change.children[0] if change.children[0] != change.fracture_chip else change.children[1];
		view, view_status := destruction.session_component_view(&session, support);
		if !testing.expect_value(t, view_status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, len(view.geometry.asset.bonds), 1) ||
			!testing.expect_value(t, len(view.interfaces), 1)
		{
			return;
		}
		testing.expect_value(t, change.asset_revision.bond_parents[0], destruction.Bond_ID(0));
		descendant: destruction.Bond = view.geometry.asset.bonds[0];
		retained: f64 = cut_bonds_test_ring_area(view.interfaces[0].vertices, normal);
		tolerance: f64 = 64 * f64(math.F32_EPSILON) * retained;
		testing.expect_value(t, view.interfaces[0].numerics, destruction.Cut_Bond_Numerics.Partition);
		testing.expect(t, f64(descendant.area) <= retained + tolerance);
		testing.expect(t, f64(descendant.area) <= f64(bonds[0].area) * 0.5);
		testing.expect(t, f64(descendant.strength) <= f64(bonds[0].strength) * f64(descendant.area) / f64(bonds[0].area));
		testing.expect(t, descendant.area > 0 && descendant.strength > 0);
		testing.expect_value(t, view.bond_health[0], descendant.strength);
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
	}
}
