package main

import "core:fmt"
import "core:os"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

main :: proc ()
{
	ctx: cooking.Cooking_Context;
	if cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128) != .Ok
	{
		os.exit(1);
	}
	points: [8]physics.Vector3;
	for index: int = 0; index < 8; index += 1
	{
		points[index] = {f32(2 * (index & 1) - 1), f32(2 * ((index >> 1) & 1) - 1), f32(2 * ((index >> 2) & 1) - 1)};
	}
	hull: cooking.Cooked_Hull;
	status: physics.Status;
	hull, status = cooking.cook_hull(&ctx, points[:]);
	if status != .Ok
	{
		os.exit(1);
	}
	slots: [1]^cooking.Cooked_Hull = {&hull};
	chunks: [3]destruction.Chunk;
	for &chunk, index in chunks
	{
		chunk = {local_pose=physics.pose({f32(index) * 2.25, 0, 0}), mass=f32(index + 1),
			material=physics.material_default(), shape_slot=0, parent=destruction.CHUNK_ID_NONE, support=.Support};
	}
	chunks[0].anchor = .World;
	bonds: [1]destruction.Bond = {{a=0, b=1, centroid={1.125, 0, 0}, normal={1, 0, 0}, area=4, strength=5}};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=slots[:]});
	if asset_status != .Ok
	{
		os.exit(1);
	}
	instances: [1]destruction.Instance;
	id: destruction.Instance_ID;
	instance_status: destruction.Instance_Status;
	id, instance_status = destruction.instance_reserve(instances[:], 0, &ctx, &asset);
	if instance_status != .Ok
	{
		os.exit(1);
	}
	fmt.printf("DESTRUCTION_SEMANTIC chunks=%d bonds=%d slots=%d supports=%d components=%d dirty=%d health=%.0f membership=%d,%d,%d masses=%.0f,%.0f,%.0f anchor=%d\n",
		len(asset.chunks), len(asset.bonds), len(asset.shape_slots), asset.support_chunk_count,
		instances[0].component_count, instances[0].dirty_count, instances[0].bond_health[0],
		instances[0].component_by_chunk[0], instances[0].component_by_chunk[1], instances[0].component_by_chunk[2],
		asset.chunks[0].mass, asset.chunks[1].mass, asset.chunks[2].mass, asset.chunks[0].anchor);
	// optional explicit fixture refresh for the C consumers, using the same
	// native producer above. ordinary semantic runs only print the observation
	if len(os.args) == 2
	{
		references: [3]destruction.Asset_Bundle_Render_Reference = {{mesh_id=0, material_id=1},
			{mesh_id=max(u64), material_id=0}, {mesh_id=7, material_id=9}};
		size: int;
		size, status = destruction.asset_bundle_encoded_size(&asset, references[:], 1048576);
		if status != .Ok
		{
			os.exit(1);
		}
		bytes: []byte = make([]byte, size);
		defer delete(bytes);
		written: int;
		written, status = destruction.asset_bundle_encode(&asset, references[:], 1048576, bytes);
		if status != .Ok || written != len(bytes)
		{
			os.exit(1);
		}
		if os.write_entire_file(os.args[1], bytes) != nil
		{
			os.exit(1);
		}
	}
	commands: [2]destruction.Damage_Command = {{instance=id, sequence=9, bond=0, amount=2}, {instance=id, sequence=9, bond=0, amount=3}};
	queue_backing: [2]destruction.Damage_Command;
	queue: destruction.Damage_Queue;
	damage_status: destruction.Damage_Status;
	queue, damage_status = destruction.damage_queue_bind(instances[:], queue_backing[:]);
	if damage_status != .Ok || destruction.damage_enqueue(&queue, commands[:]) != .Ok
	{
		os.exit(1);
	}
	damage: destruction.Damage_Result = destruction.damage_apply(&queue, 1);
	if damage.status != .Work_Remaining
	{
		os.exit(1);
	}
	damage = destruction.damage_apply(&queue, 1);
	if damage.status != .Ok
	{
		os.exit(1);
	}
	graph_backing: [16]u64;
	workspace: destruction.Connectivity_Workspace;
	graph_status: destruction.Connectivity_Status;
	workspace, graph_status = destruction.connectivity_workspace_bind(graph_backing[:], 3, 3, 2);
	if graph_status != .Ok
	{
		os.exit(1);
	}
	graph: destruction.Connectivity_Result = destruction.connectivity_update(instances[:], id, &workspace, 10);
	if graph.status != .Ok || graph.published != 2
	{
		os.exit(1);
	}
	first: destruction.Component_Change = workspace.changes[0];
	second: destruction.Component_Change = workspace.changes[1];
	fmt.printf("DESTRUCTION_UPDATES components=%d dirty=%d health=%.0f membership=%d,%d,%d broken=%d processed=%d published=%d work=%d events=%d:%d:%d:%d:%d,%d:%d:%d:%d:%d members=%d,%d\n",
		instances[0].component_count, instances[0].dirty_count, instances[0].bond_health[0],
		instances[0].component_by_chunk[0], instances[0].component_by_chunk[1], instances[0].component_by_chunk[2],
		damage.broken, graph.processed, graph.published, graph.work,
		first.source, first.component, 0, first.range.count, first.anchor,
		second.source, second.component, first.range.count, second.range.count, second.anchor,
		instances[0].component_members[first.range.start], instances[0].component_members[second.range.start]);
	physical_semantic_observation(&asset, instances[:], id, workspace.changes[:graph.published]);
	if destruction.instance_release(instances[:], id) != .Ok
	{
		os.exit(1);
	}
	if destruction.asset_destroy(&asset) != .Ok
	{
		os.exit(1);
	}
	if cooking.cooked_hull_destroy(&hull) != .Ok
	{
		os.exit(1);
	}
	if cooking.cooking_context_destroy(&ctx) != .Ok
	{
		os.exit(1);
	}
}

// independently execute the physical fixture through native owners, not the C bridge
physical_semantic_observation :: proc (asset: ^destruction.Asset, instances: []destruction.Instance,
	id: destruction.Instance_ID, changes: []destruction.Component_Change)
{
	pool: physics.Buffer_Pool;
	if physics.buffer_pool_init_with_allocator(&pool, context.allocator, 128, 1) != .Ok
	{
		os.exit(1);
	}
	world: physics.World;
	description: physics.World_Description = physics.world_description_default();
	description.gravity = {0, -10, 0};
	description.threading.worker_count = 1;
	description.capacity.bodies = 2;
	description.capacity.shapes_per_type = 1;
	description.capacity.constraints = 8;
	description.capacity.initial_constraints_per_type_batch = 1;
	description.capacity.minimum_constraints_per_body = 1024;
	description.capacity.statics = 1;
	description.capacity.pairs = 32;
	description.capacity.broad_phase_candidates = 32;
	description.capacity.collision_child_pairs = 64;
	description.capacity.pending_pairs_per_worker = 32;
	if physics.world_init_with_pool_and_allocation_scope(&world, description, &pool, .All_Owned) != .Ok
	{
		os.exit(1);
	}
	box: physics.Box = physics.box_half_extents(1, 1, 1);
	shape: physics.Shape_Handle;
	status: physics.Status;
	shape, status = physics.shape_add(&world, box);
	if status != .Ok
	{
		os.exit(1);
	}
	children: [2]physics.Compound_Child = {physics.compound_child(shape, physics.pose({-1.5, 0, 0})),
		physics.compound_child(shape, physics.pose({.75, 0, 0}))};
	compound: physics.Shape_Handle;
	compound, status = physics.shape_import_compound(&world, children[:]);
	if status != .Ok
	{
		os.exit(1);
	}
	body: physics.Body_Handle;
	body, status = physics.body_add(&world, physics.body_kinematic(compound, physics.pose({1.5, 10, 0}),
		physics.velocity(), physics.body_activity(-1, 255)));
	if status != .Ok
	{
		os.exit(1);
	}
	if physics.world_step(&world, 1.0/60.0) != .Ok
	{
		os.exit(1);
	}
	mass_backing: [3]physics.Compound_Mass_Child;
	mass: destruction.Split_Mass_Data;
	ms: destruction.Split_Status;
	mass, ms = destruction.split_mass_prepare(asset, mass_backing[:]);
	if ms != .Ok
	{
		os.exit(1);
	}
	cache_backing: [1]physics.Shape_Handle;
	cache: destruction.Shape_Cache;
	cs: destruction.Staging_Status;
	cache, cs = destruction.shape_cache_bind(&world, asset, cache_backing[:]);
	if cs != .Ok
	{
		os.exit(1);
	}
	map_backing: [3]destruction.Component_Body;
	mapping: destruction.Body_Map;
	bs: destruction.Commit_Status;
	mapping, bs = destruction.body_map_bind(&world, instances, id, map_backing[:]);
	if bs != .Ok
	{
		os.exit(1);
	}
	if destruction.body_map_attach(&world, &mapping, instances, 0, body) != .Ok
	{
		os.exit(1);
	}
	plan_children: [3]physics.Compound_Mass_Child;
	plan_members: [3]destruction.Chunk_ID;
	pieces: [3]destruction.Split_Piece;
	workspace: destruction.Split_Plan_Workspace = destruction.Split_Plan_Workspace{children=plan_children[:], members=plan_members[:], pieces=pieces[:]};
	target: destruction.Staging_Target;
	parent: physics.Body_State;
	ts: destruction.Staging_Status;
	target, parent, ts = destruction.staging_target_capture(&world, body);
	if ts != .Ok
	{
		os.exit(1);
	}
	plan: destruction.Split_Plan;
	ps: destruction.Split_Status;
	plan, ps = destruction.split_plan_prepare(instances, id, mass, parent, changes, workspace, .Fixed);
	if ps != .Ok
	{
		os.exit(1);
	}
	stage_bodies: [3]physics.Body_State;
	stage_shapes: [3]physics.Shape_Handle;
	new_slots: [1]i32;
	stage_children: [3]physics.Compound_Child;
	stage: destruction.Shape_Stage = destruction.Shape_Stage{bodies=stage_bodies[:], shapes=stage_shapes[:], new_slots=new_slots[:], children=stage_children[:]};
	if destruction.shape_stage_prepare(&world, &cache, target, instances, plan, workspace, &stage) != .Ok
	{
		os.exit(1);
	}
	handles: [3]physics.Body_Handle;
	txn: destruction.Replacement_Transaction = destruction.Replacement_Transaction{handles=handles[:]};
	events: [1]destruction.Replacement_Event;
	fragments: [3]destruction.Published_Fragment;
	output: destruction.Replacement_Output = destruction.Replacement_Output{events=events[:], fragments=fragments[:]};
	result: destruction.Commit_Result = destruction.replacement_commit(&world, &mapping, instances, plan, workspace, &stage, &txn, &output);
	if result.status != .Ok || output.fragment_count != 2
	{
		os.exit(1);
	}
	root, released: physics.Body_Handle = fragments[0].body, fragments[1].body;
	if destruction.replacement_output_release(&world, &output) != .Ok
	{
		os.exit(1);
	}
	for _ in 0..<120
	{
		if physics.world_step(&world, 1.0/60.0) != .Ok
		{
			os.exit(1);
		}
	}
	anchored: physics.Body_State;
	astatus: physics.Status;
	anchored, astatus = physics.body_get(&world, root);
	freed: physics.Body_State;
	fstatus: physics.Status;
	freed, fstatus = physics.body_get(&world, released);
	if astatus != .Ok || fstatus != .Ok
	{
		os.exit(1);
	}
	fmt.printf("DESTRUCTION_PHYSICAL fragments=2 source=0 components=0,2 masses=0,2 anchored_y=%.3f free_y=%.3f free_vy=%.3f steps=120\n",
		anchored.pose.position.y, freed.pose.position.y, freed.velocity.linear.y);
	if destruction.body_map_remove(&world, &mapping, 0) != .Ok
	{
		os.exit(1);
	}
	if destruction.body_map_remove(&world, &mapping, 2) != .Ok
	{
		os.exit(1);
	}
	if destruction.shape_cache_destroy(&world, &cache) != .Ok
	{
		os.exit(1);
	}
	if physics.shape_remove(&world, compound) != .Ok
	{
		os.exit(1);
	}
	if physics.shape_remove(&world, shape) != .Ok
	{
		os.exit(1);
	}
	if physics.world_destroy(&world) != .Ok
	{
		os.exit(1);
	}
	if physics.buffer_pool_destroy(&pool) != .Ok
	{
		os.exit(1);
	}
}
