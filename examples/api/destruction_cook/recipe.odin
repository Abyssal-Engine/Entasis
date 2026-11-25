// offline fracture recipe preparation. optional filesystem access remains in
// this application, outside the codecs
package destruction_cook

import "core:fmt"
import "core:math"
import "core:mem"
import cooking "entasis:cooking"
import physics "entasis:physics"
import destruction "entasis:destruction"

Recipe_Example :: struct
{
	input, output: cooking.Cooking_Context,
	source: cooking.Cooked_Hull,
	compound: cooking.Cooked_Compound,
	recipe: cooking.Cooked_Fracture_Recipe,
}

recipe_example_build :: proc (example: ^Recipe_Example) -> physics.Status
{
	status: physics.Status = cooking.cooking_context_init(&example.input);
	if status != .Ok
	{
		return status;
	}
	// Asset metadata shares this fully owned pool with the prepared recipe
	status = cooking.cooking_context_init_with_allocator(&example.output, context.allocator);
	if status != .Ok
	{
		return status;
	}
	corners: [8]physics.Vector3 = {
		{-1, -1, -1}, {1, -1, -1}, {-1, 1, -1}, {1, 1, -1},
		{-1, -1, 1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, 1},
	};
	example.source, status = cooking.cook_hull(&example.input, corners[:]);
	if status != .Ok
	{
		return status;
	}
	children: [2]cooking.Cooked_Compound_Child = {
		{shape_slot=0, local_pose={position={-3, 0, 0}, orientation={0, 0, 0, 1}}},
		{shape_slot=0, local_pose={position={3, 0, 0}, orientation={0, math.sin(f32(0.2)), 0, math.cos(f32(0.2))}}},
	};
	example.compound, status = cooking.cook_compound(&example.input, children[:]);
	if status != .Ok
	{
		return status;
	}
	slots: [1]^cooking.Cooked_Hull = {&example.source};
	masses: [2]f32 = {8, 16};
	backing: [2]cooking.Fracture_Recipe_Root;
	roots: []cooking.Fracture_Recipe_Root;
	recipe_status: cooking.Fracture_Recipe_Status;
	roots, recipe_status = cooking.fracture_recipe_compound_roots(&example.compound, slots[:], masses[:], backing[:]);
	if recipe_status != .Ok
	{
		fmt.eprintf("recipe roots rejected: %v\n", recipe_status);
		return .Invalid_Description;
	}
	// roots 0/1. step 0 produces 2/3, step 1 produces 4/5, step 2 produces 6/7.
	// every plane is expressed in the target node's centered local hull frame
	steps: [3]cooking.Fracture_Recipe_Step = {
		{node=0, plane={normal={1, 0, 0}}, plane_id=100},
		{node=2, plane={normal={0, 1, 0}}, plane_id=101},
		{node=1, plane={normal={0, 0, 1}, offset=0.25}, plane_id=102},
	};
	limits: cooking.Fracture_Recipe_Limits = {
		points=256, faces=64, indices=1024, leaves=5, depth=2,
		output_bytes=1<<20, working_bytes=2<<20,
	};
	report: cooking.Fracture_Recipe_Report;
	example.recipe, report = cooking.cook_fracture_recipe(&example.output, roots, steps[:], .Native_Clip_V1, limits);
	if report.status != .Ok
	{
		fmt.eprintf("recipe rejected: %v\n", report);
		return .Invalid_Description;
	}
	// all input geometry/descriptors can go away now. node views belong solely
	// to example.recipe. no owning cooked result may be shallow-copied
	status = cooking.cooked_compound_destroy(&example.compound);
	if status == .Ok
	{
		status = cooking.cooked_hull_destroy(&example.source);
	}
	if status == .Ok
	{
		status = cooking.cooking_context_destroy(&example.input);
	}
	if status != .Ok
	{
		return status;
	}
	mass, volume: f64;
	leaves: int;
	for node, index in example.recipe.nodes
	{
		if node.first_child != -1
		{
			continue;
		}
		leaves += 1;
		mass += f64(node.mass);
		volume += node.volume;
		fmt.printf("leaf=%d parent=%d root=%d depth=%d vertices=%d faces=%d mass=%.6f center=%v\n",
			index, node.parent, node.root, node.depth, node.hull.point_count, len(node.faces), node.mass, node.local_pose.position);
	}
	if leaves != 5 || abs(mass-24) > 1e-4 || abs(volume-16) > 1e-4
	{
		return .Invalid_Description;
	}
	fmt.printf("nodes=%d leaves=%d mass=%.6f volume=%.6f output_spans=%d peak_span_bound=%d\n",
		len(example.recipe.nodes), leaves, mass, volume, example.recipe.output_span_bytes, example.recipe.peak_span_bound);
	return .Ok;
}

recipe_example_destroy :: proc (example: ^Recipe_Example) -> physics.Status
{
	if example.recipe.state != .Empty
	{
		status: physics.Status = cooking.cooked_fracture_recipe_destroy(&example.recipe);
		if status != .Ok
		{
			return status;
		}
	}
	if example.compound.state == .Ready
	{
		status: physics.Status = cooking.cooked_compound_destroy(&example.compound);
		if status != .Ok
		{
			return status;
		}
	}
	if example.source.state == .Ready
	{
		status: physics.Status = cooking.cooked_hull_destroy(&example.source);
		if status != .Ok
		{
			return status;
		}
	}
	for ctx in ([2]^cooking.Cooking_Context{&example.output, &example.input})
	{
		if ctx.state == .Ready
		{
			status: physics.Status = cooking.cooking_context_destroy(ctx);
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}

// this fixture has five leaves, hence at most ten leaf-pair bonds, and eight
// hierarchy nodes. these are example-specific proven bounds, not engine limits.
// Asset metadata is destroyed before the local borrowed hull wrappers expire
recipe_example_encode :: proc (recipe: ^cooking.Cooked_Fracture_Recipe) -> ([]byte, physics.Status)
{
	layout: cooking.Fracture_Bond_Layout;
	bond_status: cooking.Fracture_Bond_Status;
	layout, bond_status = cooking.fracture_bonds_layout(recipe, 10);
	if bond_status != .Ok
	{
		return nil, .Invalid_Description;
	}
	backing: []u64;
	allocation_error: mem.Allocator_Error;
	backing, allocation_error = make([]u64, layout.word_count);
	if allocation_error != .None
	{
		return nil, .Capacity_Missing;
	}
	defer delete(backing);
	workspace: cooking.Fracture_Bond_Workspace;
	workspace, bond_status = cooking.fracture_bonds_bind(recipe, 10, backing);
	if bond_status != .Ok
	{
		return nil, .Capacity_Missing;
	}
	generated: cooking.Fracture_Bonds;
	report: cooking.Fracture_Bond_Report;
	generated, report = cooking.fracture_bonds_prepare(recipe, 8, &workspace, {pairs=1000, clip_tests=10000});
	if report.status != .Ok
	{
		fmt.eprintf("bond preparation failed: %v\n", report);
		return nil, .Invalid_Description;
	}
	hulls: [8]cooking.Cooked_Hull;
	slots: [8]^cooking.Cooked_Hull;
	chunks: [8]destruction.Chunk;
	bonds: [10]destruction.Bond;
	description: destruction.Asset_Description;
	asset_status: destruction.Asset_Status;
	description, asset_status = destruction.asset_recipe_description(generated, physics.material_default(), {
		hulls=hulls[:], slots=slots[:], chunks=chunks[:], bonds=bonds[:],
	});
	if asset_status != .Ok
	{
		return nil, .Invalid_Description;
	}
	// opaque application references are separate from physical material fields
	render: [8]destruction.Asset_Bundle_Render_Reference;
	for &reference, index in render
	{
		reference = {mesh_id=u64(index+1), material_id=500};
	}
	asset: destruction.Asset;
	asset, asset_status = destruction.asset_create(recipe.owner, description);
	if asset_status != .Ok
	{
		fmt.eprintf("asset creation rejected: %v\n", asset_status);
		return nil, .Invalid_Description;
	}
	bytes: int;
	status: physics.Status;
	bytes, status = destruction.asset_bundle_encoded_size(&asset, render[:], 1<<20);
	if status != .Ok
	{
		_ = destruction.asset_destroy(&asset);
		return nil, status;
	}
	encoded: []byte;
	encoded, allocation_error = make([]byte, bytes);
	if allocation_error != .None
	{
		_ = destruction.asset_destroy(&asset);
		return nil, .Capacity_Missing;
	}
	written: int;
	written, status = destruction.asset_bundle_encode(&asset, render[:], 1<<20, encoded);
	asset_status = destruction.asset_destroy(&asset);
	if status != .Ok || written != bytes || asset_status != .Ok
	{
		delete(encoded);
		return nil, .Invalid_Description;
	}
	fmt.printf("encoded_asset_bytes=%d chunks=%d bonds=%d shape_slots=%d render_references=%d\n",
		written, len(description.chunks), len(description.bonds), len(description.shape_slots), len(render));
	return encoded, .Ok;
}
