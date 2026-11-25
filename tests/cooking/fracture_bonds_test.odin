package cooking_tests

import "base:intrinsics"
import "core:math"
import "core:mem"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

recipe_bond_test_build :: proc (
	ctx: ^cooking.Cooking_Context, scale: f32 = 1, angle: f32 = 0,
	front_offset: f64 = 0, back_offset: f64 = 0,
) -> (cooking.Cooked_Fracture_Recipe, cooking.Fracture_Recipe_Report)
{
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(ctx, {scale, scale, scale});
	if status != .Ok
	{
		return {}, {status=.Invalid_Source};
	}
	defer cooking.cooked_hull_destroy(&source);
	roots: [1]cooking.Fracture_Recipe_Root = {{source=&source,
		local_pose={position={3*scale, -4*scale, scale}, orientation={0, math.sin(angle), 0, math.cos(angle)}}, mass=8}};
	steps: [3]cooking.Fracture_Recipe_Step = {
		{node=0, plane={normal={1, 0, 0}}, plane_id=99},
		{node=1, plane={normal={0, 1, 0}, offset=front_offset}, plane_id=99},
		{node=2, plane={normal={0, 1, 0}, offset=back_offset}, plane_id=99},
	};
	return cooking.cook_fracture_recipe(ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
}

@(test)
recursive_cut_bonds_match_shared_surface_overlap :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	cases: int;
	for scale in ([4]f32{0.125, 1, 4, 16})
	{
		for rotation: int = 0; rotation < 8; rotation += 1
		{
			for offset: int = 0; offset < 2; offset += 1
			{
				recipe: cooking.Cooked_Fracture_Recipe;
				recipe_report: cooking.Fracture_Recipe_Report;
				recipe, recipe_report = recipe_bond_test_build(&ctx, scale, f32(rotation)*0.13,
					f64(offset)*0.25*f64(scale), -f64(offset)*0.25*f64(scale));
				if !testing.expect_value(t, recipe_report.status, cooking.Fracture_Recipe_Status.Ok)
				{
					continue;
				}
				layout: cooking.Fracture_Bond_Layout;
				status: cooking.Fracture_Bond_Status;
				layout, status = cooking.fracture_bonds_layout(&recipe, 8);
				testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
				backing: []u64 = make([]u64, layout.word_count);
				workspace: cooking.Fracture_Bond_Workspace;
				workspace, status = cooking.fracture_bonds_bind(&recipe, 8, backing);
				testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
				generated: cooking.Fracture_Bonds;
				report: cooking.Fracture_Bond_Report;
				generated, report = cooking.fracture_bonds_prepare(&recipe, 7, &workspace, {pairs=10000, clip_tests=100000});
				testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ok);
				testing.expect_value(t, report.vertices, 0);
				metadata: [8]cooking.Fracture_Bond;
				metadata_count: int = len(generated.bonds);
				intrinsics.mem_copy_non_overlapping(raw_data(metadata[:]), raw_data(generated.bonds),
					metadata_count * size_of(cooking.Fracture_Bond));
				rings: [8]cooking.Fracture_Bond_Ring;
				vertices: [128]physics.Vector3;
				generated, report = cooking.fracture_bonds_prepare(&recipe, 7, &workspace, {pairs=10000, clip_tests=100000},
					{rings=rings[:], vertices=vertices[:]});
				testing.expect_value(t, len(generated.bonds), metadata_count);
				if testing.expectf(t, report.status == .Ok, "D28 scale=%g rotation=%d offset=%d report=%v", scale, rotation, offset, report)
				{
					testing.expect_value(t, len(generated.bonds), 4+offset);
					by_cut: [3]f64;
					for bond, index in generated.bonds
					{
						testing.expect_value(t, bond, metadata[index]);
						testing.expect(t, bond.a >= 3 && bond.b <= 6 && bond.a < bond.b);
						by_cut[int(bond.cut)] += f64(bond.area);
						// independent interval oracle in root coordinates. (3,6)
						// has a genuine gap for offset=1 and must never get a bond
						expected_area: f64;
						center, normal: physics.Vector3;
						if bond.cut == 0
						{
							lower, upper: f64 = -1, 1;
							for node in ([2]i32{bond.a, bond.b})
							{
								boundary: f64 = f64(offset)*0.25;
								if node >= 5
								{
									boundary = -boundary;
								}
								if (node & 1) != 0
								{
									lower = max(lower, boundary);
								}
								else
								{
									upper = min(upper, boundary);
								}
							}
							testing.expect(t, upper > lower);
							expected_area = 2*(upper-lower)*f64(scale)*f64(scale);
							center = {0, f32((upper+lower)*0.5)*scale, 0};
							normal = {-1, 0, 0};
						}
						else
						{
							x: f32 = 0.5;
							y: f32 = f32(offset)*0.25;
							if bond.cut == 2
							{
								x = -x;
								y = -y;
							}
							expected_area = 2*f64(scale)*f64(scale);
							center = {x*scale, y*scale, 0};
							normal = {0, -1, 0};
						}
						world_center: [3]f64 = recipe_test_world_point(recipe.nodes[0].local_pose, center);
						rotation_pose: physics.Rigid_Pose = {orientation=recipe.nodes[0].local_pose.orientation};
						world_normal: [3]f64 = recipe_test_world_point(rotation_pose, normal);
						testing.expect(t, abs(f64(bond.area)/expected_area-1) < 2e-5);
						testing.expect(t, abs(f64(bond.strength)/(7*expected_area)-1) < 2e-5);
						actual_center: [3]f64 = {f64(bond.centroid.x), f64(bond.centroid.y), f64(bond.centroid.z)};
						actual_normal: [3]f64 = {f64(bond.normal.x), f64(bond.normal.y), f64(bond.normal.z)};
						for axis: int = 0; axis < 3; axis += 1
						{
							testing.expect(t, abs(actual_center[axis]-world_center[axis]) < 3e-5*f64(scale));
							testing.expect(t, abs(actual_normal[axis]-world_normal[axis]) < 2e-6);
						}
						ring: cooking.Fracture_Bond_Ring = rings[index];
						testing.expect_value(t, ring.a, bond.a);
						testing.expect_value(t, ring.b, bond.b);
						testing.expect(t, ring.count >= 3 && ring.start + ring.count <= report.vertices);
						polygon: []physics.Vector3 = vertices[ring.start:ring.start + ring.count];
						for vertex, corner in polygon
						{
							testing.expect(t, vertex != polygon[(corner+1)%len(polygon)]);
						}
						origin: [3]f64 = {f64(polygon[0].x), f64(polygon[0].y), f64(polygon[0].z)};
						signed_area: f64;
						moment: [3]f64;
						for point, vertex in polygon
						{
							p: [3]f64 = {f64(point.x), f64(point.y), f64(point.z)};
							testing.expect(t, abs(cooking.convex_clip_dot64(world_normal, p - world_center)) < 3e-5*f64(scale));
							if vertex <= 1
							{
								continue;
							}
							previous: physics.Vector3 = polygon[vertex - 1];
							q: [3]f64 = {f64(previous.x), f64(previous.y), f64(previous.z)};
							triangle: f64 = cooking.convex_clip_dot64(world_normal, cooking.convex_clip_cross64(q - origin, p - origin)) * 0.5;
							signed_area += triangle;
							moment += (origin + q + p) * (triangle / 3);
						}
						testing.expect(t, abs(abs(signed_area) / expected_area - 1) < 3e-5);
						for axis: int = 0; axis < 3; axis += 1
						{
							testing.expect(t, abs(moment[axis] / signed_area - world_center[axis]) < 3e-5*f64(scale));
						}
					}
					for index: int = 0; index < 3; index += 1
					{
						expected: f64 = 2*f64(scale)*f64(scale);
						if index == 0
						{
							expected *= 2;
						}
						testing.expect(t, abs(by_cut[index]/expected-1) < 2e-5);
					}
					cases += 1;
				}
				delete(backing);
				testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
			}
		}
	}
	testing.expect_value(t, cases, 64);
}

@(test)
recipe_bonds_budget_failure_publishes_no_prefix_and_retries :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	recipe: cooking.Cooked_Fracture_Recipe;
	r: cooking.Fracture_Recipe_Report;
	recipe, r = recipe_bond_test_build(&ctx);
	if !testing.expect_value(t, r.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	layout: cooking.Fracture_Bond_Layout;
	status: cooking.Fracture_Bond_Status;
	layout, status = cooking.fracture_bonds_layout(&recipe, 4);
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
	backing: []u64 = make([]u64, layout.word_count);
	defer delete(backing);
	workspace: cooking.Fracture_Bond_Workspace;
	workspace, status = cooking.fracture_bonds_bind(&recipe, 4, backing);
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
	generated: cooking.Fracture_Bonds;
	report: cooking.Fracture_Bond_Report;
	generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &workspace, {pairs=1000, clip_tests=10000});
	if !testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ok)
	{
		return;
	}
	baseline: [4]cooking.Fracture_Bond;
	intrinsics.mem_copy_non_overlapping(raw_data(baseline[:]), raw_data(generated.bonds), len(generated.bonds) * size_of(cooking.Fracture_Bond));
	needed: cooking.Fracture_Bond_Work = report.work;
	for axis: int = 0; axis < 2; axis += 1
	{
		end: u64 = needed.pairs;
		if axis == 1
		{
			end = needed.clip_tests;
		}
		for budget: u64 = 0; budget < end; budget += 1
		{
			limits: cooking.Fracture_Bond_Work = needed;
			if axis == 0
			{
				limits.pairs = budget;
			}
			else
			{
				limits.clip_tests = budget;
			}
			generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &workspace, limits);
			testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Work_Exceeded);
			testing.expect_value(t, len(generated.bonds), 0);
			testing.expect(t, generated.recipe == nil);
		}
	}
	for variant: int = 0; variant < 5; variant += 1
	{
		short: cooking.Fracture_Bond_Workspace = workspace;
		switch variant
		{
			case 0: short.faces = short.faces[:len(short.faces)-1];
			case 1: short.points = short.points[:len(short.points)-1];
			case 2: short.polygons[0] = short.polygons[0][:len(short.polygons[0])-1];
			case 3: short.polygons[1] = short.polygons[1][:len(short.polygons[1])-1];
			case 4: short.bonds = short.bonds[:3];
		}
		generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &short, needed);
		testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Capacity_Missing);
		testing.expect_value(t, len(generated.bonds), 0);
	}
	for strength in ([5]f32{0, -1, math.nan_f32(), math.inf_f32(1), math.F32_MAX})
	{
		generated, report = cooking.fracture_bonds_prepare(&recipe, strength, &workspace, needed);
		testing.expect(t, report.status == .Invalid_Argument || report.status == .Unrepresentable);
		testing.expect(t, generated.recipe == nil);
	}
	generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &workspace, needed);
	testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ok);
	testing.expect_value(t, len(generated.bonds), 4);
	for bond, index in generated.bonds
	{
		testing.expect_value(t, bond, baseline[index]);
	}
	_, status = cooking.fracture_bonds_layout(&recipe, max(int));
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Capacity_Missing);
	_, status = cooking.fracture_bonds_bind(&recipe, 4, backing[:len(backing)-1]);
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Capacity_Missing);
}

@(test)
recipe_bonds_polygon_overlap_is_not_aabb_overlap :: proc (t: ^testing.T)
{
	a: [3][2]f64 = {{0, 0}, {2, 0}, {0, 2}};
	polygons: [4][4][2]f64 = {
		{{2, 2}, {0.5, 2}, {2, 0.5}, {2, 2}},
		{{2, 2}, {0, 2}, {2, 0}, {2, 2}},
		{{1, 0}, {2, 0}, {2, 1}, {1, 1}},
		{{0.5, 0.5}, {1, 0.5}, {1, 1}, {0.5, 1}},
	};
	buffer: [2][16][2]f64;
	for &b, index in polygons
	{
		work: cooking.Fracture_Bond_Work;
		polygon: [][2]f64;
		status: cooking.Fracture_Bond_Status;
		polygon, status = cooking.fracture_bond_intersect(a[:], b[:], {buffer[0][:], buffer[1][:]}, &work, {clip_tests=1000});
		testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
		area: f64;
		center: [2]f64;
		area, center, _ = cooking.fracture_bond_measure(polygon);
		expected: [4]f64 = {0, 0, 0.5, 0.25};
		testing.expect(t, abs(area-expected[index]) < 1e-14);
		if index == 2
		{
			testing.expect(t, abs(center[0]-4.0/3) < 1e-14 && abs(center[1]-1.0/3) < 1e-14);
		}
		if index == 3
		{
			testing.expect_value(t, center, ([2]f64{0.75, 0.75}));
		}
	}
}

@(test)
recipe_bonds_feed_native_hierarchy_and_damage_connectivity :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	recipe: cooking.Cooked_Fracture_Recipe;
	r: cooking.Fracture_Recipe_Report;
	recipe, r = recipe_bond_test_build(&ctx);
	if !testing.expect_value(t, r.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	layout: cooking.Fracture_Bond_Layout;
	status: cooking.Fracture_Bond_Status;
	layout, status = cooking.fracture_bonds_layout(&recipe, 4);
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
	backing: []u64 = make([]u64, layout.word_count);
	defer delete(backing);
	workspace: cooking.Fracture_Bond_Workspace;
	workspace, status = cooking.fracture_bonds_bind(&recipe, 4, backing);
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
	generated: cooking.Fracture_Bonds;
	report: cooking.Fracture_Bond_Report;
	generated, report = cooking.fracture_bonds_prepare(&recipe, 5, &workspace, {pairs=1000, clip_tests=10000});
	if !testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ok)
	{
		return;
	}
	hulls: [7]cooking.Cooked_Hull;
	slots: [7]^cooking.Cooked_Hull;
	chunks: [7]destruction.Chunk;
	bonds: [4]destruction.Bond;
	description: destruction.Asset_Description;
	asset_status: destruction.Asset_Status;
	description, asset_status = destruction.asset_recipe_description(generated, physics.material_default(), {hulls=hulls[:], slots=slots[:], chunks=chunks[:], bonds=bonds[:]});
	testing.expect_value(t, asset_status, destruction.Asset_Status.Ok);
	description.chunks[3].anchor = .World;
	asset: destruction.Asset;
	asset, asset_status = destruction.asset_create(&ctx, description);
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer destruction.asset_destroy(&asset);
	testing.expect_value(t, asset.support_chunk_count, i32(4));
	for pattern: int = 0; pattern < 16; pattern += 1
	{
		instances: [1]destruction.Instance;
		id: destruction.Instance_ID;
		instance_status: destruction.Instance_Status;
		id, instance_status = destruction.instance_reserve(instances[:], 0, &ctx, &asset);
		testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
		queue: destruction.Damage_Queue;
		damage_status: destruction.Damage_Status;
		ring: [4]destruction.Damage_Command;
		queue, damage_status = destruction.damage_queue_bind(instances[:], ring[:]);
		testing.expect_value(t, damage_status, destruction.Damage_Status.Ok);
		for bond: int = 0; bond < 4; bond += 1
		{
			if (pattern & (1 << uint(bond))) != 0
			{
				command: [1]destruction.Damage_Command = {{instance=id, bond=destruction.Bond_ID(bond), amount=1000}};
				testing.expect_value(t, destruction.damage_enqueue(&queue, command[:]), destruction.Damage_Status.Ok);
			}
		}
		testing.expect_value(t, destruction.damage_apply(&queue, 4).status, destruction.Damage_Status.Ok);
		memory_value: [128]u64;
		graph: destruction.Connectivity_Workspace;
		graph_status: destruction.Connectivity_Status;
		graph, graph_status = destruction.connectivity_workspace_bind(memory_value[:], 7, 7, 7);
		testing.expect_value(t, graph_status, destruction.Connectivity_Status.Ok);
		testing.expect_value(t, destruction.connectivity_update(instances[:], id, &graph, 10000).status, destruction.Connectivity_Status.Ok);
		// independent transitive closure, not production CSR traversal
		reach: [4][4]int;
		for i: int = 0; i < 4; i += 1
		{
			reach[i][i] = 1;
		}
		for bond, index in asset.bonds
		{
			if (pattern & (1 << uint(index))) == 0
			{
				reach[int(bond.a)-3][int(bond.b)-3] = 1;
				reach[int(bond.b)-3][int(bond.a)-3] = 1;
			}
		}
		for k: int = 0; k < 4; k += 1
		{
			for i: int = 0; i < 4; i += 1
			{
				for j: int = 0; j < 4; j += 1
				{
					reach[i][j] |= reach[i][k] & reach[k][j];
				}
			}
		}
		for i: int = 0; i < 4; i += 1
		{
			for j: int = 0; j < 4; j += 1
			{
				testing.expect(t, (instances[0].component_by_chunk[i+3] == instances[0].component_by_chunk[j+3]) == (reach[i][j] == 1));
			}
		}
		testing.expect_value(t, destruction.instance_release(instances[:], id), destruction.Instance_Status.Ok);
	}
	description.chunks[0].support = .Support;
	rejected: destruction.Asset;
	rejected, asset_status = destruction.asset_create(&ctx, description);
	testing.expect_value(t, asset_status, destruction.Asset_Status.Invalid_Hierarchy);
	testing.expect_value(t, rejected.state, destruction.Asset_State.Empty);
}

Recipe_Bond_Worker :: struct
{
	recipe: ^cooking.Cooked_Fracture_Recipe,
	errors, cycles, requests: int,
}

recipe_bond_test_worker :: proc (raw: rawptr)
{
	data: ^Recipe_Bond_Worker = cast(^Recipe_Bond_Worker)raw;
	layout: cooking.Fracture_Bond_Layout;
	status: cooking.Fracture_Bond_Status;
	layout, status = cooking.fracture_bonds_layout(data.recipe, 4);
	if status != .Ok
	{
		data.errors += 1;
		return;
	}
	backing: []u64 = make([]u64, layout.word_count);
	defer delete(backing);
	original, original_temp: mem.Allocator = context.allocator, context.temp_allocator;
	probe: Fracture_Allocation_Probe = {backing=original, fail_at=1};
	context.allocator = {procedure=fracture_test_allocator, data=&probe};
	context.temp_allocator = context.allocator;
	defer
	{
		context.allocator = original;
		context.temp_allocator = original_temp;
	}
	workspace: cooking.Fracture_Bond_Workspace;
	workspace, status = cooking.fracture_bonds_bind(data.recipe, 4, backing);
	if status != .Ok
	{
		data.errors += 1;
		return;
	}
	hulls: [7]cooking.Cooked_Hull;
	slots: [7]^cooking.Cooked_Hull;
	chunks: [7]destruction.Chunk;
	bonds: [4]destruction.Bond;
	for repeat: int = 0; repeat < 256; repeat += 1
	{
		for attempt: int = 0; attempt < 2; attempt += 1
		{
			budget: cooking.Fracture_Bond_Work = {pairs=1000, clip_tests=10000};
			if attempt == 0
			{
				budget.clip_tests = 1;
			}
			generated: cooking.Fracture_Bonds;
			report: cooking.Fracture_Bond_Report;
			generated, report = cooking.fracture_bonds_prepare(data.recipe, 3, &workspace, budget);
			if attempt == 0
			{
				if report.status != .Work_Exceeded || len(generated.bonds) != 0
				{
					data.errors += 1;
				}
				continue;
			}
			if report.status != .Ok || len(generated.bonds) != 4
			{
				data.errors += 1;
				continue;
			}
			description: destruction.Asset_Description;
			asset_status: destruction.Asset_Status;
			description, asset_status = destruction.asset_recipe_description(generated, physics.material_default(),
				{hulls=hulls[:], slots=slots[:], chunks=chunks[:], bonds=bonds[:]});
			if asset_status != .Ok || len(description.chunks) != 7 || len(description.bonds) != 4
			{
				data.errors += 1;
			}
			for bond in description.bonds
			{
				if bond.area != 2 || bond.strength != 6 || bond.a >= bond.b
				{
					data.errors += 1;
				}
			}
		}
		data.cycles += 1;
	}
	data.requests = probe.requests;
}

@(test)
recipe_bonds_parallel_readers_use_no_allocator :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = recipe_bond_test_build(&ctx);
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	data: [4]Recipe_Bond_Worker;
	workers: [4]^thread.Thread;
	started: int;
	defer
	{
		for worker in workers[:started]
		{
			thread.destroy(worker);
		}
	}
	for &item, index in data
	{
		item.recipe = &recipe;
		workers[index] = thread.create_and_start_with_data(&item, recipe_bond_test_worker);
		if workers[index] == nil
		{
			break;
		}
		started += 1;
	}
	for worker in workers[:started]
	{
		thread.join(worker);
	}
	if !testing.expect_value(t, started, len(workers))
	{
		return;
	}
	for item in data
	{
		testing.expect_value(t, item.errors, 0);
		testing.expect_value(t, item.cycles, 256);
		testing.expect_value(t, item.requests, 0);
	}
}

@(test)
recipe_bonds_high_ids_and_unrelated_roots_do_not_expand_pair_work :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	baseline_words: int;
	baseline_work: cooking.Fracture_Bond_Work;
	for count in ([2]int{1, 65540})
	{
		roots: []cooking.Fracture_Recipe_Root = make([]cooking.Fracture_Recipe_Root, count);
		for &root, index in roots
		{
			root = {source=&source, local_pose={position={3*f32(index), 0, 0}, orientation={0, 0, 0, 1}}, mass=8};
		}
		step: [1]cooking.Fracture_Recipe_Step = {{node=i32(count-1), plane={normal={1, 0, 0}}, plane_id=max(u64)}};
		limits: cooking.Fracture_Recipe_Limits = recipe_test_limits();
		limits.leaves = count+1;
		recipe: cooking.Cooked_Fracture_Recipe;
		report: cooking.Fracture_Recipe_Report;
		recipe, report = cooking.cook_fracture_recipe(&ctx, roots, step[:], .Native_Clip_V1, limits);
		delete(roots);
		if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
		{
			continue;
		}
		layout: cooking.Fracture_Bond_Layout;
		bond_status: cooking.Fracture_Bond_Status;
		layout, bond_status = cooking.fracture_bonds_layout(&recipe, 1);
		testing.expect_value(t, bond_status, cooking.Fracture_Bond_Status.Ok);
		backing: []u64 = make([]u64, layout.word_count);
		workspace: cooking.Fracture_Bond_Workspace;
		workspace, bond_status = cooking.fracture_bonds_bind(&recipe, 1, backing);
		testing.expect_value(t, bond_status, cooking.Fracture_Bond_Status.Ok);
		generated: cooking.Fracture_Bonds;
		bond_report: cooking.Fracture_Bond_Report;
		generated, bond_report = cooking.fracture_bonds_prepare(&recipe, 2, &workspace, {pairs=1, clip_tests=16});
		if testing.expect_value(t, bond_report.status, cooking.Fracture_Bond_Status.Ok)
		{
			testing.expect_value(t, len(generated.bonds), 1);
			testing.expect_value(t, generated.bonds[0].a, i32(count));
			testing.expect_value(t, generated.bonds[0].b, i32(count+1));
			testing.expect_value(t, generated.bonds[0].area, f32(4));
			testing.expect_value(t, generated.bonds[0].centroid.x, 3*f32(count-1));
			testing.expect(t, abs(generated.bonds[0].centroid.y) < 1e-6 && abs(generated.bonds[0].centroid.z) < 1e-6);
			if count == 1
			{
				baseline_words = layout.word_count;
				baseline_work = bond_report.work;
			}
			else
			{
				testing.expect_value(t, layout.word_count, baseline_words);
				testing.expect_value(t, bond_report.work, baseline_work);
			}
		}
		delete(backing);
		testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	}
}

@(test)
recipe_bonds_do_not_join_touching_independent_roots_or_reused_plane_ids :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	roots: [2]cooking.Fracture_Recipe_Root = {
		{source=&source, local_pose={position={-1, 0, 0}, orientation={0, 0, 0, 1}}, mass=8},
		{source=&source, local_pose={position={1, 0, 0}, orientation={0, 0, 0, 1}}, mass=8},
	};
	steps: [2]cooking.Fracture_Recipe_Step = {
		{node=0, plane={normal={0, 1, 0}}, plane_id=11},
		{node=1, plane={normal={0, 1, 0}}, plane_id=11},
	};
	for n: int = 0; n <= 2; n += 2
	{
		recipe: cooking.Cooked_Fracture_Recipe;
		r: cooking.Fracture_Recipe_Report;
		recipe, r = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:n], .Native_Clip_V1, recipe_test_limits());
		if !testing.expect_value(t, r.status, cooking.Fracture_Recipe_Status.Ok)
		{
			continue;
		}
		layout: cooking.Fracture_Bond_Layout;
		bs: cooking.Fracture_Bond_Status;
		layout, bs = cooking.fracture_bonds_layout(&recipe, n);
		testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
		backing: []u64 = make([]u64, layout.word_count);
		workspace: cooking.Fracture_Bond_Workspace;
		workspace, bs = cooking.fracture_bonds_bind(&recipe, n, backing);
		testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
		generated: cooking.Fracture_Bonds;
		report: cooking.Fracture_Bond_Report;
		generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &workspace, {pairs=2, clip_tests=32});
		testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ok);
		testing.expect_value(t, len(generated.bonds), n);
		for bond, index in generated.bonds
		{
			testing.expect_value(t, bond.a, i32(2+index*2));
			testing.expect_value(t, bond.b, bond.a+1);
			testing.expect_value(t, bond.cut, i32(index));
		}
		delete(backing);
		testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	}
}

@(test)
recipe_bonds_oblique_subdivision_preserves_interface_area_and_centroid :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	roots: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=8}};
	normals: [4]physics.Vector3 = {{1, 1, 1}, {0.3, -0.7, 0.9}, {-1, 0.21, 0.57}, {1, 0, 0}};
	cases: int;
	for a in normals
	{
		for b in normals
		{
			steps: [2]cooking.Fracture_Recipe_Step = {
				{node=0, plane={normal=a}, plane_id=9}, {node=1, plane={normal=b}, plane_id=9},
			};
			recipe: cooking.Cooked_Fracture_Recipe;
			r: cooking.Fracture_Recipe_Report;
			recipe, r = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
			if !testing.expect_value(t, r.status, cooking.Fracture_Recipe_Status.Ok)
			{
				continue;
			}
			layout: cooking.Fracture_Bond_Layout;
			bs: cooking.Fracture_Bond_Status;
			layout, bs = cooking.fracture_bonds_layout(&recipe, 4);
			testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
			backing: []u64 = make([]u64, layout.word_count);
			workspace: cooking.Fracture_Bond_Workspace;
			workspace, bs = cooking.fracture_bonds_bind(&recipe, 4, backing);
			testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
			generated: cooking.Fracture_Bonds;
			report: cooking.Fracture_Bond_Report;
			generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &workspace, {pairs=1000, clip_tests=100000});
			if testing.expectf(t, report.status == .Ok, "oblique a=%v b=%v status=%v", a, b, report)
			{
				for cut: int = 0; cut < 2; cut += 1
				{
					// independent 3D triangle integration over saved pre-centering
					// cap, not the producer's projected polygons or cross function
					cap: []cooking.Convex_Clip_Vertex = recipe.cuts[cut].provenance.cap;
					pose: physics.Rigid_Pose = recipe.nodes[int(recipe.steps[cut].node)].local_pose;
					area: f64;
					moment: [3]f64;
					p0: [3]f64 = recipe_test_world_point(pose, cap[0].position);
					for index: int = 1; index+1 < len(cap); index += 1
					{
						p1, p2: [3]f64 = recipe_test_world_point(pose, cap[index].position), recipe_test_world_point(pose, cap[index+1].position);
						u, v: [3]f64 = p1-p0, p2-p0;
						cross: [3]f64 = {u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2], u[0]*v[1]-u[1]*v[0]};
						weight: f64 = 0.5*math.sqrt(cross[0]*cross[0]+cross[1]*cross[1]+cross[2]*cross[2]);
						area += weight;
						moment += (p0+p1+p2)*(weight/3);
					}
					measured: f64;
					first: [3]f64;
					for bond in generated.bonds
					{
						if bond.cut == i32(cut)
						{
							measured += f64(bond.area);
							first += [3]f64{f64(bond.centroid.x), f64(bond.centroid.y), f64(bond.centroid.z)}*f64(bond.area);
						}
					}
					testing.expect(t, abs(measured/area-1) < 4e-5);
					for axis: int = 0; axis < 3; axis += 1
					{
						testing.expect(t, abs(first[axis]/measured-moment[axis]/area) < 4e-5);
					}
				}
				cases += 1;
			}
			delete(backing);
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
	}
	testing.expect_value(t, cases, 16);
}

@(test)
recipe_bonds_uncertain_thin_bridge_rejects_instead_of_healing_or_dropping :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	recipe: cooking.Cooked_Fracture_Recipe;
	r: cooking.Fracture_Recipe_Report;
	recipe, r = recipe_bond_test_build(&ctx, 1, 0, 0, 1e-6);
	if !testing.expect_value(t, r.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	layout: cooking.Fracture_Bond_Layout;
	status: cooking.Fracture_Bond_Status;
	layout, status = cooking.fracture_bonds_layout(&recipe, 8);
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
	backing: []u64 = make([]u64, layout.word_count);
	defer delete(backing);
	workspace: cooking.Fracture_Bond_Workspace;
	workspace, status = cooking.fracture_bonds_bind(&recipe, 8, backing);
	testing.expect_value(t, status, cooking.Fracture_Bond_Status.Ok);
	generated: cooking.Fracture_Bonds;
	report: cooking.Fracture_Bond_Report;
	generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &workspace, {pairs=1000, clip_tests=100000});
	testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ambiguous_Geometry);
	testing.expect_value(t, len(generated.bonds), 0);
	testing.expect(t, generated.recipe == nil);
	testing.expect_value(t, recipe.state, cooking.Fracture_Recipe_State.Ready);
}

@(test)
recipe_bonds_large_polygon_caps_keep_area_without_triangulation_bonds :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	for sides in ([5]int{3, 5, 8, 16, 32})
	{
		points: [64]physics.Vector3;
		for index: int = 0; index < sides; index += 1
		{
			angle: f64 = 2*math.PI*f64(index)/f64(sides);
			points[index] = {f32(math.cos(angle)), f32(math.sin(angle)), -1};
			points[index+sides] = {points[index].x, points[index].y, 1};
		}
		source: cooking.Cooked_Hull;
		status: physics.Status;
		source, status = cooking.cook_hull(&ctx, points[:2*sides]);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			continue;
		}
		roots: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=8}};
		steps: [1]cooking.Fracture_Recipe_Step = {{node=0, plane={normal={0, 0, 1}}, plane_id=65536}};
		recipe: cooking.Cooked_Fracture_Recipe;
		r: cooking.Fracture_Recipe_Report;
		recipe, r = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
		if testing.expectf(t, r.status == .Ok, "sides=%d report=%v", sides, r)
		{
			layout: cooking.Fracture_Bond_Layout;
			bs: cooking.Fracture_Bond_Status;
			layout, bs = cooking.fracture_bonds_layout(&recipe, 1);
			testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
			backing: []u64 = make([]u64, layout.word_count);
			workspace: cooking.Fracture_Bond_Workspace;
			workspace, bs = cooking.fracture_bonds_bind(&recipe, 1, backing);
			testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
			generated: cooking.Fracture_Bonds;
			report: cooking.Fracture_Bond_Report;
			generated, report = cooking.fracture_bonds_prepare(&recipe, 2, &workspace, {pairs=1, clip_tests=10000});
			if testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ok)
			{
				testing.expect_value(t, len(generated.bonds), 1);
				expected: f64 = f64(sides)*0.5*math.sin(2*math.PI/f64(sides));
				testing.expect(t, abs(f64(generated.bonds[0].area)/expected-1) < 4e-6);
				testing.expect_value(t, generated.bonds[0].normal, (physics.Vector3{0, 0, -1}));
			}
			delete(backing);
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
		testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	}
}

@(test)
recipe_bonds_strip_subdivision_uses_sparse_sweep_candidates :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	roots: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=8}};
	steps: [31]cooking.Fracture_Recipe_Step;
	steps[0] = {node=0, plane={normal={1, 0, 0}}};
	used: int = 1;
	for side: int = 0; side < 2; side += 1
	{
		parent: i32 = i32(1+side);
		lower: f64 = -1;
		for strip: int = 1; strip < 16; strip += 1
		{
			boundary: f64 = -1+f64(strip)/8;
			steps[used] = {node=parent, plane={normal={0, 1, 0}, offset=boundary-(lower+1)/2}};
			parent = i32(1+2*used);
			used += 1;
			lower = boundary;
		}
	}
	recipe: cooking.Cooked_Fracture_Recipe;
	r: cooking.Fracture_Recipe_Report;
	recipe, r = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
	if !testing.expect_value(t, r.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	layout: cooking.Fracture_Bond_Layout;
	bs: cooking.Fracture_Bond_Status;
	layout, bs = cooking.fracture_bonds_layout(&recipe, 46);
	testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
	backing: []u64 = make([]u64, layout.word_count);
	defer delete(backing);
	workspace: cooking.Fracture_Bond_Workspace;
	workspace, bs = cooking.fracture_bonds_bind(&recipe, 46, backing);
	testing.expect_value(t, bs, cooking.Fracture_Bond_Status.Ok);
	generated: cooking.Fracture_Bonds;
	report: cooking.Fracture_Bond_Report;
	generated, report = cooking.fracture_bonds_prepare(&recipe, 1, &workspace, {pairs=100000, clip_tests=100000});
	if !testing.expect_value(t, report.status, cooking.Fracture_Bond_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, recipe.leaf_count, 32);
	testing.expect_value(t, len(generated.bonds), 46);
	// 16 opposite-strip interfaces, plus 15 internal neighbors on either side
	root_area: f64;
	for bond in generated.bonds
	{
		if bond.cut == 0
		{
			testing.expect_value(t, bond.area, f32(0.25));
			root_area += f64(bond.area);
		}
		else
		{
			testing.expect_value(t, bond.area, f32(2));
		}
	}
	testing.expect_value(t, root_area, f64(4));
	testing.expect_value(t, report.work.pairs, u64(46));
}
