package cooking_tests

import memory "entasis:memory"
import "core:math"
import "core:mem"
import "core:testing"
import "core:thread"
import cooking "entasis:cooking"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

recipe_test_measure :: proc (hull: ^simulation.Convex_Hull, mass: f32) -> (f64, [3]f64, [3][3]f64)
{
	vertices: []cooking.Convex_Clip_Vertex = make([]cooking.Convex_Clip_Vertex, int(hull.point_count));
	defer delete(vertices);
	faces: []cooking.Convex_Clip_Face = make([]cooking.Convex_Clip_Face, int(hull.face_start_indices.length));
	defer delete(faces);
	for &vertex, index in vertices
	{
		vertex.position = simulation.convex_hull_get_point(hull, index);
	}
	for &face, index in faces
	{
		end: i32 = hull.face_vertex_indices.length;
		if index+1 < len(faces)
		{
			end = hull.face_start_indices.memory[index+1];
		}
		face = {start=hull.face_start_indices.memory[index], count=end-hull.face_start_indices.memory[index]};
	}
	return fracture_test_mass_oracle({vertices=vertices, faces=faces, indices=hull.face_vertex_indices.memory[:int(hull.face_vertex_indices.length)]}, mass, {});
}

recipe_test_check_cover :: proc (t: ^testing.T, recipe: ^cooking.Cooked_Fracture_Recipe, extent: physics.Vector3)
{
	count: int;
	mass, volume: f64;
	first: [3]f64;
	for node, node_index in recipe.nodes
	{
		testing.expect_value(t, simulation.convex_hull_validate(node.hull), simulation.Physics_Status.Ok);
		testing.expect_value(t, len(node.faces), int(node.hull.face_start_indices.length));
		v: f64;
		center: [3]f64;
		tensor: [3][3]f64;
		v, center, tensor = recipe_test_measure(node.hull, node.mass);
		testing.expect(t, abs(v/node.volume-1) < 3e-5);
		testing.expect(t, max(abs(center[0]), max(abs(center[1]), abs(center[2]))) < 3e-5*f64(max(extent.x, max(extent.y, extent.z))));
		inertia: physics.Symmetric3x3 = node.inertia.inverse_inertia_tensor;
		inverse: [3][3]f64 = {{f64(inertia.xx), f64(inertia.yx), f64(inertia.zx)}, {f64(inertia.yx), f64(inertia.yy), f64(inertia.zy)}, {f64(inertia.zx), f64(inertia.zy), f64(inertia.zz)}};
		for row: int = 0; row < 3; row += 1
		{
			for col: int = 0; col < 3; col += 1
			{
				expected: f64 = 0;
				if row == col
				{
					expected = 1;
				}
				testing.expect(t, abs(tensor[row][0]*inverse[0][col]+tensor[row][1]*inverse[1][col]+tensor[row][2]*inverse[2][col]-expected) < 5e-4);
			}
		}
		if node.first_child != -1
		{
			testing.expect(t, node.first_child > i32(node_index));
			testing.expect_value(t, recipe.nodes[int(node.first_child)].parent, i32(node_index));
			testing.expect_value(t, recipe.nodes[int(node.first_child)+1].parent, i32(node_index));
			continue;
		}
		count += 1;
		mass += f64(node.mass);
		volume += v;
		first += [3]f64{f64(node.local_pose.position.x), f64(node.local_pose.position.y), f64(node.local_pose.position.z)}*f64(node.mass);
	}
	testing.expect_value(t, count, recipe.leaf_count);
	testing.expect(t, abs(mass/f64(recipe.nodes[0].mass)-1) < 3e-6);
	testing.expect(t, abs(volume/(8*f64(extent.x)*f64(extent.y)*f64(extent.z))-1) < 3e-5);
	origin: physics.Vector3 = recipe.nodes[0].local_pose.position;
	testing.expect(t, max(abs(first[0]/mass-f64(origin.x)), max(abs(first[1]/mass-f64(origin.y)), abs(first[2]/mass-f64(origin.z)))) < 5e-5*f64(max(extent.x, max(extent.y, extent.z))));
	// independently scan vertices, not production support queries. the union's
	// support must equal the original root in all nonzero cube directions
	for nx: int = -1; nx <= 1; nx += 1
	{
		for ny: int = -1; ny <= 1; ny += 1
		{
			for nz: int = -1; nz <= 1; nz += 1
			{
				root_best, leaves_best: f64 = -math.F64_MAX, -math.F64_MAX;
				for node, index in recipe.nodes
				{
					if index != 0 && node.first_child != -1
					{
						continue;
					}
					for vertex: int = 0; vertex < int(node.hull.point_count); vertex += 1
					{
						p: [3]f64 = recipe_test_world_point(node.local_pose, simulation.convex_hull_get_point(node.hull, vertex));
						dot: f64 = f64(nx)*p[0]+f64(ny)*p[1]+f64(nz)*p[2];
						if index == 0
						{
							root_best = max(root_best, dot);
						}
						if node.first_child == -1
						{
							leaves_best = max(leaves_best, dot);
						}
					}
				}
				testing.expect(t, abs(root_best-leaves_best) < 5e-5*f64(max(extent.x, max(extent.y, extent.z))));
			}
		}
	}
}

@(test)
offline_recipe_builds_exact_chunk_coverage :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	cases: int;
	for scale in ([4]f32{0.25, 1, 4, 16})
	{
		extent: physics.Vector3 = {scale, 2*scale, 0.5*scale};
		source: cooking.Cooked_Hull;
		status: physics.Status;
		source, status = recipe_test_box(&ctx, extent);
		testing.expect_value(t, status, physics.Status.Ok);
		for rotation: int = 0; rotation < 6; rotation += 1
		{
			angle: f32 = f32(rotation)*0.13;
			pose: physics.Rigid_Pose = {position={3*scale, -4*scale, scale}, orientation={0, math.sin(angle), 0, math.cos(angle)}};
			roots: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose=pose, mass=8}};
			steps: [3]cooking.Fracture_Recipe_Step = {
				{node=0, plane={normal={1, 0, 0}, offset=f64(0.1*scale)}, plane_id=0xffff_ffff_0001_0000},
				{node=1, plane={normal={0, 1, 0}, offset=f64(-0.25*scale)}, plane_id=7},
				{node=2, plane={normal={0, 0, 1}, offset=f64(0.05*scale)}, plane_id=7},
			};
			recipe: cooking.Cooked_Fracture_Recipe;
			report: cooking.Fracture_Recipe_Report;
			recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
			if !testing.expectf(t, report.status == .Ok, "scale=%g rotation=%d report=%v", scale, rotation, report)
			{
				continue;
			}
			testing.expect_value(t, len(recipe.nodes), 7);
			testing.expect_value(t, recipe.leaf_count, 4);
			recipe_test_check_cover(t, &recipe, extent);
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
			cases += 1;
		}
		testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	}
	testing.expect_value(t, cases, 24);
	testing.expect_value(t, ctx.live_assets, 0);
}

@(test)
offline_recipe_preserves_transitive_cap_and_vertex_provenance :: proc (t: ^testing.T)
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
	steps: [3]cooking.Fracture_Recipe_Step = {
		{node=0, plane={normal={1, 0, 0}}, plane_id=max(u64)},
		{node=1, plane={normal={0, 1, 0}}, plane_id=max(u64)},
		{node=3, plane={normal={0, 0, 1}}, plane_id=0},
	};
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	inherited: [3]int;
	for node, index in recipe.nodes
	{
		for face in node.faces
		{
			if face.cut < 0
			{
				testing.expect_value(t, face.root, i32(0));
				testing.expect(t, face.source_face >= 0 && face.source_face < source.hull.face_start_indices.length);
			}
			else
			{
				testing.expect_value(t, face.source_face, i32(-1));
				testing.expect(t, face.side == .Front || face.side == .Back);
				if index >= 5 && node.first_child == -1
				{
					inherited[int(face.cut)] += 1;
				}
			}
		}
		if index > 0
		{
			step: int = int(node.created_by);
			side: int = (index-1)&1;
			testing.expect_value(t, len(recipe.cuts[step].provenance.vertex_ids[side]), int(node.hull.point_count));
			for id in recipe.cuts[step].provenance.vertex_ids[side]
			{
				testing.expect(t, id >= 0);
			}
		}
	}
	testing.expect_value(t, inherited, [3]int{2, 2, 2});
	for cut, index in recipe.cuts
	{
		testing.expect_value(t, cut.provenance.faces[0][len(cut.provenance.faces[0])-1].cut_plane_id, steps[index].plane_id);
	}
	recipe_test_check_cover(t, &recipe, {1, 1, 1});
}

@(test)
offline_recipe_compound_roots_preserve_rotations_and_uncut_siblings :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	children: [3]cooking.Cooked_Compound_Child = {
		{shape_slot=65539, local_pose={position={-3, 0, 0}, orientation={0, 0, 0, 1}}},
		{shape_slot=65539, local_pose={position={3, 0, 0}, orientation={0, math.sin(f32(0.2)), 0, math.cos(f32(0.2))}}},
		{shape_slot=65539, local_pose={position={0, 4, 0}, orientation={0, 0, 0, 1}}},
	};
	compound: cooking.Cooked_Compound;
	compound, status = cooking.cook_compound(&ctx, children[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_compound_destroy(&compound);
	slots: []^cooking.Cooked_Hull = make([]^cooking.Cooked_Hull, 65540);
	defer delete(slots);
	slots[65539] = &source;
	backing: [3]cooking.Fracture_Recipe_Root;
	masses: [3]f32 = {8, 16, 24};
	roots: []cooking.Fracture_Recipe_Root;
	rs: cooking.Fracture_Recipe_Status;
	roots, rs = cooking.fracture_recipe_compound_roots(&compound, slots, masses[:], backing[:]);
	testing.expect_value(t, rs, cooking.Fracture_Recipe_Status.Ok);
	steps: [2]cooking.Fracture_Recipe_Step = {{node=0, plane={normal={1, 0, 0}}, plane_id=1}, {node=1, plane={normal={1, 0, 0}}, plane_id=2}};
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = cooking.cook_fracture_recipe(&ctx, roots, steps[:], .Native_Clip_V1, recipe_test_limits());
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	defer cooking.cooked_fracture_recipe_destroy(&recipe);
	mass: f64;
	for node in recipe.nodes
	{
		if node.first_child == -1
		{
			mass += f64(node.mass);
		}
	}
	testing.expect_value(t, mass, f64(48));
	testing.expect_value(t, recipe.leaf_count, 5);
	testing.expect_value(t, recipe.nodes[2].local_pose, children[2].local_pose);
	for index: int = 0; index < int(source.hull.point_count); index += 1
	{
		testing.expect_value(t, simulation.convex_hull_get_point(recipe.nodes[2].hull, index), simulation.convex_hull_get_point(&source.hull, index));
	}
	testing.expect(t, recipe.nodes[2].hull.points.memory != source.hull.points.memory);
	for center, index in ([2]physics.Vector3{{0.5, 0, 0}, {-0.5, 0, 0}})
	{
		pose: physics.Rigid_Pose = recipe.nodes[5+index].local_pose;
		expected: [3]f64 = recipe_test_world_point(children[1].local_pose, center);
		position: [3]f64 = {f64(pose.position.x), f64(pose.position.y), f64(pose.position.z)};
		for value, axis in position
		{
			testing.expect(t, abs(value-expected[axis]) <= 1e-6);
		}
		testing.expect_value(t, pose.orientation, children[1].local_pose.orientation);
	}
	roots, rs = cooking.fracture_recipe_compound_roots(&compound, slots, masses[:], backing[:2]);
	testing.expect_value(t, rs, cooking.Fracture_Recipe_Status.Budget_Exceeded);
	testing.expect_value(t, len(roots), 0);
}

@(test)
offline_recipe_rejects_invalid_schedules_without_partial_assets :: proc (t: ^testing.T)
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
	steps: [2]cooking.Fracture_Recipe_Step = {{node=0, plane={normal={1, 0, 0}}}, {node=1, plane={normal={0, 1, 0}}}};
	for reuse: int = 0; reuse < 2; reuse += 1
	{
		legacy: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init(&legacy, 128), physics.Status.Ok);
		if reuse != 0
		{
			prior: cooking.Cooked_Hull;
			prior, status = recipe_test_box(&legacy);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, cooking.cooked_hull_destroy(&prior), physics.Status.Ok);
		}
		before: memory.Buffer_Pool = legacy.pool;
		allocated: u64 = memory.buffer_pool_total_allocated_byte_count(&legacy.pool);
		for step_count: int = 0; step_count < 2; step_count += 1
		{
			rejected: cooking.Cooked_Fracture_Recipe;
			rejection: cooking.Fracture_Recipe_Report;
			rejected, rejection = cooking.cook_fracture_recipe(&legacy, roots[:], steps[:step_count], .Native_Clip_V1, recipe_test_limits());
			testing.expect_value(t, rejection.status, cooking.Fracture_Recipe_Status.Invalid_Argument);
			testing.expect_value(t, rejected.state, cooking.Fracture_Recipe_State.Empty);
			testing.expect_value(t, rejected.owner, nil);
			testing.expect_value(t, rejected.storage.memory, nil);
			testing.expect_value(t, legacy.live_assets, 0);
			testing.expect_value(t, legacy.pool, before);
			testing.expect_value(t, memory.buffer_pool_total_allocated_byte_count(&legacy.pool), allocated);
		}
		testing.expect_value(t, cooking.cooking_context_destroy(&legacy), physics.Status.Ok);
	}
	kept: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	kept, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:1], .Native_Clip_V1, recipe_test_limits());
	testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok);
	defer cooking.cooked_fracture_recipe_destroy(&kept);
	live: int = ctx.live_assets;
	for trial: int = 0; trial < 12; trial += 1
	{
		input: [2]cooking.Fracture_Recipe_Step = steps;
		input_roots: [1]cooking.Fracture_Recipe_Root = roots;
		limits: cooking.Fracture_Recipe_Limits = recipe_test_limits();
		numerics: cooking.Fracture_Recipe_Numerics = .Native_Clip_V1;
		expected: cooking.Fracture_Recipe_Status = .Invalid_Recipe;
		expected_rejection: cooking.Cooked_Cut_Rejection_Reason;
		switch trial
		{
			case 0: input[0].node = -1;
			case 1: input[0].node = 1;
			case 2: input[1].node = 0;
			case 3: input[1].plane.normal = {};
			case 4: input[1].plane.offset = math.inf_f64(1);
			case 5:
			input[1].plane.offset = 100;
			expected = .Not_Split;
			case 6:
			input_roots[0].mass = 0;
			expected = .Invalid_Source;
			case 7:
			input_roots[0].local_pose.orientation = {};
			expected = .Invalid_Source;
			case 8:
			limits.leaves = 2;
			expected = .Budget_Exceeded;
			case 9:
			limits.depth = 1;
			expected = .Budget_Exceeded;
			case 10:
			numerics = .Unspecified;
			expected = .Invalid_Argument;
			case 11:
			// the first cut cooks successfully. its child's unit X extent
			// reaches the center-narrowing bound in the second cut
			input[0].plane.normal = {0, 1, 0};
			input[1].plane = {normal={1, 0, 0}, offset=1.0 - 1.0/256 + 1.0/16777216};
			expected = .Geometry_Rejected;
			expected_rejection = .Center_Not_Representable;
		}
		rejected: cooking.Cooked_Fracture_Recipe;
		rejected, report = cooking.cook_fracture_recipe(&ctx, input_roots[:], input[:], numerics, limits);
		testing.expectf(t, report.status == expected, "trial=%d report=%v expected=%v", trial, report, expected);
		testing.expect_value(t, report.cooking_rejection, expected_rejection);
		if expected_rejection != .None
		{
			testing.expect_value(t, report.step, 1);
			testing.expect_value(t, report.clip_status, cooking.Convex_Clip_Status.Ok);
			testing.expect_value(t, report.cooking_status, physics.Status.Invalid_Description);
		}
		testing.expect_value(t, rejected.state, cooking.Fracture_Recipe_State.Empty);
		testing.expect_value(t, rejected.storage.memory, nil);
		testing.expect_value(t, ctx.live_assets, live);
		testing.expect_value(t, kept.state, cooking.Fracture_Recipe_State.Ready);
		testing.expect_value(t, simulation.convex_hull_validate(kept.nodes[1].hull), simulation.Physics_Status.Ok);
	}
	retry: cooking.Cooked_Fracture_Recipe;
	retry, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
	testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok);
	testing.expect_value(t, report.cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
	testing.expect_value(t, retry.leaf_count, 3);
	testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&retry), physics.Status.Ok);
	testing.expect_value(t, ctx.live_assets, live);
}

@(test)
offline_recipe_budget_admission_and_large_translation_are_explicit :: proc (t: ^testing.T)
{
	split, split_status := cooking.convex_split_workspace_layout(8, 6, 24);
	testing.expect_value(t, split_status, cooking.Convex_Clip_Status.Ok);
	testing.expect_value(t, [3]int{split.points_per_half, split.faces_per_half, split.indices_per_half}, [3]int{20, 7, 68});
	topology, _ := cooking.convex_clip_topology_layout(24);
	clip, _ := cooking.convex_clip_storage_layout(8, 12, 12);
	halves, _ := cooking.convex_clip_halves_layout(20, 7, 68);
	testing.expect_value(t, [3]int{split.topology_words, split.clip_words, split.halves_words},
		[3]int{topology.word_count, clip.word_count, halves.word_count});
	for counts in ([4][3]int{{3, 6, 24}, {8, 3, 24}, {8, 6, 10}, {8, 6, 23}})
	{
		invalid, status := cooking.convex_split_workspace_layout(counts[0], counts[1], counts[2]);
		testing.expect_value(t, status, cooking.Convex_Clip_Status.Invalid_Argument);
		testing.expect_value(t, invalid, cooking.Convex_Split_Workspace_Layout{});
	}
	over_capacity, capacity_status := cooking.convex_split_workspace_layout(max(int), 6, 24);
	testing.expect_value(t, capacity_status, cooking.Convex_Clip_Status.Capacity_Missing);
	testing.expect_value(t, over_capacity, cooking.Convex_Split_Workspace_Layout{});

	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	roots: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=8}};
	steps: [2]cooking.Fracture_Recipe_Step = {{node=0, plane={normal={1, 0, 0}}}, {node=1, plane={normal={0, 1, 0}}}};
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
	testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok);
	peak: u64 = recipe.peak_span_bound;
	testing.expect(t, peak >= recipe.output_span_bytes);
	testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	for trial: int = 0; trial < 7; trial += 1
	{
		limits: cooking.Fracture_Recipe_Limits = recipe_test_limits();
		expected: cooking.Fracture_Recipe_Status = .Budget_Exceeded;
		switch trial
		{
			case 0:
			limits.working_bytes = peak;
			expected = .Ok;
			case 1: limits.working_bytes = peak-1;
			case 2: limits.output_bytes = 0;
			case 3: limits.points = 8;
			case 4: limits.faces = 6;
			case 5: limits.indices = 24;
			case 6:
			roots[0].local_pose.position = {1e20, 0, 0};
			expected = .Geometry_Rejected;
		}
		recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, limits);
		testing.expectf(t, report.status == expected, "trial=%d report=%v", trial, report);
		testing.expect_value(t, report.cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
		if report.status == .Ok
		{
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
		else
		{
			testing.expect_value(t, recipe.state, cooking.Fracture_Recipe_State.Empty);
		}
		testing.expect_value(t, ctx.live_assets, 1);
	}
	layout: cooking.Fracture_Recipe_Cut_Layout;
	rs: cooking.Fracture_Recipe_Status;
	layout, rs = cooking.fracture_recipe_cut_layout(max(int), 6, 24, recipe_test_limits());
	testing.expect_value(t, rs, cooking.Fracture_Recipe_Status.Budget_Exceeded);
	testing.expect_value(t, layout.words, 0);
}

@(test)
offline_recipe_owns_sources_and_imports_survive_recipe_disposal :: proc (t: ^testing.T)
{
	source_ctx, output_ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&source_ctx), physics.Status.Ok);
	defer if source_ctx.state == .Ready
	{
		testing.expect_value(t, cooking.cooking_context_destroy(&source_ctx), physics.Status.Ok);
	}
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&output_ctx, context.allocator), physics.Status.Ok);
	defer if output_ctx.state == .Ready
	{
		testing.expect_value(t, cooking.cooking_context_destroy(&output_ctx), physics.Status.Ok);
	}
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&source_ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer if source.state == .Ready
	{
		testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	}
	roots: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=8}};
	steps: [1]cooking.Fracture_Recipe_Step = {{node=0, plane={normal={1, 0, 0}}, plane_id=99}};
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = cooking.cook_fracture_recipe(&output_ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
	defer if recipe.state == .Ready || recipe.state == .Faulted
	{
		testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	}
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, cooking.cooked_hull_destroy(&source), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&source_ctx), physics.Status.Ok);
	roots = {};
	steps = {};
	testing.expect_value(t, recipe.steps[0].plane_id, u64(99));
	recipe_test_check_cover(t, &recipe, {1, 1, 1});
	world: physics.World;
	testing.expect_value(t, physics.world_init(&world, cooking_world_description()), physics.Status.Ok);
	defer physics.world_destroy(&world);
	handles: [2]physics.Shape_Handle;
	for &handle, index in handles
	{
		handle, status = physics.shape_import_convex_hull(&world, recipe.nodes[index+1].hull);
		testing.expect_value(t, status, physics.Status.Ok);
	}
	testing.expect_value(t, cooking.cooking_context_destroy(&output_ctx), physics.Status.Shape_In_Use);
	testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	testing.expect_value(t, cooking.cooking_context_destroy(&output_ctx), physics.Status.Ok);
	for handle in handles
	{
		inertia: physics.Body_Inertia;
		inertia, status = physics.shape_registered_inertia(&world, handle, 4);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, inertia.inverse_mass, f32(0.25));
		testing.expect_value(t, physics.shape_remove(&world, handle), physics.Status.Ok);
	}
}

@(test)
offline_recipe_all_allocation_failures_cleanup_and_retry :: proc (t: ^testing.T)
{
	source_ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&source_ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&source_ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&source_ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	roots: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=8}};
	steps: [3]cooking.Fracture_Recipe_Step = {{node=0, plane={normal={1, 0, 0}}}, {node=1, plane={normal={0, 1, 0}}}, {node=2, plane={normal={0, 0, 1}}}};
	failures: int;
	for failure: int = 0; failure <= failures; failure += 1
	{
		tracking: mem.Tracking_Allocator;
		mem.tracking_allocator_init(&tracking, context.allocator);
		defer mem.tracking_allocator_destroy(&tracking);
		probe: Fracture_Allocation_Probe = {backing=mem.tracking_allocator(&tracking)};
		ctx: cooking.Cooking_Context;
		testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128, 1), physics.Status.Ok);
		defer if ctx.state == .Ready
		{
			testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		}
		probe.requests = 0;
		probe.fail_at = failure;
		recipe: cooking.Cooked_Fracture_Recipe;
		report: cooking.Fracture_Recipe_Report;
		recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
		defer if recipe.state == .Ready || recipe.state == .Faulted
		{
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
		testing.expect_value(t, report.cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
		if failure == 0
		{
			if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
			{
				return;
			}
			failures = probe.requests;
			testing.expect(t, failures > 0);
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
		else
		{
			testing.expectf(t, report.status == .Allocation_Failed, "failure=%d report=%v", failure, report);
			testing.expect_value(t, recipe.state, cooking.Fracture_Recipe_State.Empty);
			testing.expect_value(t, ctx.live_assets, 0);
			for power: int = 0; power <= memory.MAXIMUM_SPAN_SIZE_POWER; power += 1
			{
				testing.expect_value(t, ctx.pool.pools[power].free_count, ctx.pool.pools[power].next_slot);
			}
			probe.fail_at = 0;
			recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
			testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok);
			testing.expect_value(t, report.cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
		probe.requests = 0;
		probe.fail_at = 1;
		for repeat: int = 0; repeat < 2; repeat += 1
		{
			recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
			testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok);
			testing.expect_value(t, report.cooking_rejection, cooking.Cooked_Cut_Rejection_Reason.None);
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
		testing.expect_value(t, len(tracking.allocation_map), 0);
		testing.expect_value(t, len(tracking.bad_free_array), 0);
	}
}

Recipe_Test_Worker :: struct
{
	root: cooking.Fracture_Recipe_Root,
	errors, cycles, requests: int,
}

recipe_test_worker :: proc (raw: rawptr)
{
	data: ^Recipe_Test_Worker = cast(^Recipe_Test_Worker)raw;
	probe: Fracture_Allocation_Probe = {backing=context.allocator};
	ctx: cooking.Cooking_Context;
	if cooking.cooking_context_init_with_allocator(&ctx, {procedure=fracture_test_allocator, data=&probe}, 128, 1) != .Ok
	{
		data.errors += 1;
		return;
	}
	steps: [3]cooking.Fracture_Recipe_Step = {{node=0, plane={normal={1, 0, 0}}}, {node=1, plane={normal={0, 1, 0}}}, {node=2, plane={normal={0, 0, 1}}}};
	for repeat: int = -1; repeat < 64; repeat += 1
	{
		if repeat == 0
		{
			probe.requests = 0;
			probe.fail_at = 1;
		}
		recipe: cooking.Cooked_Fracture_Recipe;
		report: cooking.Fracture_Recipe_Report;
		roots: [1]cooking.Fracture_Recipe_Root = {data.root};
		recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
		if report.status != .Ok || recipe.leaf_count != 4
		{
			data.errors += 1;
			if recipe.state == .Ready || recipe.state == .Faulted
			{
				if cooking.cooked_fracture_recipe_destroy(&recipe) != .Ok
				{
					data.errors += 1;
				}
			}
			break;
		}
		if cooking.cooked_fracture_recipe_destroy(&recipe) != .Ok || ctx.live_assets != 0
		{
			data.errors += 1;
			break;
		}
		if repeat >= 0
		{
			data.cycles += 1;
		}
	}
	data.requests = probe.requests;
	if cooking.cooking_context_destroy(&ctx) != .Ok
	{
		data.errors += 1;
	}
}

@(test)
offline_recipe_parallel_warmed_workers_share_only_sources :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init(&ctx), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	data: [4]Recipe_Test_Worker;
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
		item.root = {source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=8};
		workers[index] = thread.create_and_start_with_data(&item, recipe_test_worker);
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
		testing.expect_value(t, item.cycles, 64);
		testing.expect_value(t, item.requests, 0);
	}
	testing.expect_value(t, ctx.live_assets, 1);
}

@(test)
offline_recipe_oblique_repeated_cuts_preserve_union :: proc (t: ^testing.T)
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
	for first, a in normals
	{
		for second, b in normals
		{
			steps: [2]cooking.Fracture_Recipe_Step = {{node=0, plane={normal=first}, plane_id=1}, {node=1, plane={normal=second}, plane_id=2}};
			recipe: cooking.Cooked_Fracture_Recipe;
			report: cooking.Fracture_Recipe_Report;
			recipe, report = cooking.cook_fracture_recipe(&ctx, roots[:], steps[:], .Native_Clip_V1, recipe_test_limits());
			if !testing.expectf(t, report.status == .Ok, "normals %d/%d report=%v", a, b, report)
			{
				continue;
			}
			recipe_test_check_cover(t, &recipe, {1, 1, 1});
			// interior samples are inverse transformed independently. shared-cap
			// samples may touch two pieces. every other sample has exactly one owner
			for x: int = 0; x < 4; x += 1
			{
				for y: int = 0; y < 4; y += 1
				{
					for z: int = 0; z < 4; z += 1
					{
						p: [3]f64 = {f64(x)*0.5-0.875, f64(y)*0.5-0.875, f64(z)*0.5-0.875};
						owners, boundaries: int;
						for node in recipe.nodes
						{
							if node.first_child != -1
							{
								continue;
							}
							local: [3]f64 = p-[3]f64{f64(node.local_pose.position.x), f64(node.local_pose.position.y), f64(node.local_pose.position.z)};
							outside: int;
							for face: int = 0; face < int(node.hull.face_start_indices.length); face += 1
							{
								normal: physics.Vector3;
								offset: f32;
								normal, offset = simulation.convex_hull_get_face_plane(node.hull, face);
								d: f64 = f64(normal.x)*local[0]+f64(normal.y)*local[1]+f64(normal.z)*local[2]-f64(offset);
								if d > 1e-5
								{
									outside += 1;
								}
								if abs(d) <= 1e-5
								{
									boundaries += 1;
								}
							}
							if outside == 0
							{
								owners += 1;
							}
						}
						testing.expect(t, owners >= 1);
						if boundaries == 0
						{
							testing.expect_value(t, owners, 1);
						}
					}
				}
			}
			testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
		}
	}
}

@(test)
offline_recipe_balanced_hierarchy_and_full_width_node_ids :: proc (t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator), physics.Status.Ok);
	defer cooking.cooking_context_destroy(&ctx);
	source: cooking.Cooked_Hull;
	status: physics.Status;
	source, status = recipe_test_box(&ctx);
	testing.expect_value(t, status, physics.Status.Ok);
	defer cooking.cooked_hull_destroy(&source);
	root: [1]cooking.Fracture_Recipe_Root = {{source=&source, local_pose={orientation={0, 0, 0, 1}}, mass=64}};
	steps: [63]cooking.Fracture_Recipe_Step;
	normals: [3]physics.Vector3 = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
	for &step, index in steps
	{
		step = {node=i32(index), plane={normal=normals[index%3]}, plane_id=u64(index)};
	}
	recipe: cooking.Cooked_Fracture_Recipe;
	report: cooking.Fracture_Recipe_Report;
	recipe, report = cooking.cook_fracture_recipe(&ctx, root[:], steps[:], .Native_Clip_V1, recipe_test_limits());
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, recipe.leaf_count, 64);
	testing.expect_value(t, recipe.nodes[126].depth, u32(6));
	recipe_test_check_cover(t, &recipe, {1, 1, 1});
	testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	roots: []cooking.Fracture_Recipe_Root = make([]cooking.Fracture_Recipe_Root, 65540);
	defer delete(roots);
	for &entry, index in roots
	{
		entry = {source=&source, local_pose={position={3*f32(index), 0, 0}, orientation={0, 0, 0, 1}}, mass=8};
	}
	limits: cooking.Fracture_Recipe_Limits = recipe_test_limits();
	limits.leaves = 65541;
	cut: [1]cooking.Fracture_Recipe_Step = {{node=65539, plane={normal={1, 0, 0}}, plane_id=0xffff_ffff_ffff_fffe}};
	recipe, report = cooking.cook_fracture_recipe(&ctx, roots, cut[:], .Native_Clip_V1, limits);
	if !testing.expect_value(t, report.status, cooking.Fracture_Recipe_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, recipe.nodes[65539].first_child, i32(65540));
	testing.expect_value(t, recipe.nodes[65541].parent, i32(65539));
	testing.expect_value(t, recipe.nodes[65541].root, i32(65539));
	testing.expect_value(t, recipe.leaf_count, 65541);
	testing.expect_value(t, recipe.nodes[65538].first_child, i32(-1));
	testing.expect_value(t, recipe.nodes[65541].mass, f32(4));
	testing.expect_value(t, recipe.nodes[65541].local_pose.position.x, 3*f32(65539)-0.5);
	testing.expect_value(t, cooking.cooked_fracture_recipe_destroy(&recipe), physics.Status.Ok);
	testing.expect_value(t, ctx.live_assets, 1);
}
