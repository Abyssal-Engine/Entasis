package destruction_tests

import math "entasis:math"

import "core:mem"
import "core:testing"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Revision_Activation_Test :: struct
{
	edit: Asset_Update_Test_Fixture,
	revision: destruction.Asset_Revision,
	next_revision: destruction.Asset_Revision,
	revision_work: Asset_Update_Test_Workspace,
	instances: [2]destruction.Instance,
	ids: [2]destruction.Instance_ID,
	migration: destruction.Revision_Instance,
	pool: physics.Buffer_Pool,
	world: physics.World,
	parent: physics.Body_Handle,
	initial_shape: physics.Shape_Handle,
	maps: [2]destruction.Body_Map,
	map_entries: [2][8]destruction.Component_Body,
	caches: [2]destruction.Shape_Cache,
	cache_handles: [2][9]physics.Shape_Handle,
	mass: [8]physics.Compound_Mass_Child,
	graph: destruction.Connectivity_Workspace,
	graph_storage: [256]u64,
	plan: destruction.Split_Plan,
	plan_workspace: destruction.Split_Plan_Workspace,
	plan_storage: [512]u64,
	stage: destruction.Shape_Stage,
	stage_bodies: [8]physics.Body_State,
	stage_shapes: [8]physics.Shape_Handle,
	stage_slots: [9]i32,
	stage_children: [8]physics.Compound_Child,
	commit: destruction.Revision_Commit,
	journal: [8]physics.Body_Handle,
	output: destruction.Replacement_Output,
	events: [8]destruction.Replacement_Event,
	fragments: [16]destruction.Published_Fragment,
	detached: [8]physics.Constraint_Info,
}

revision_activation_test_init :: proc (
	t: ^testing.T, f: ^Revision_Activation_Test, workers: i32 = 1,
	allocator: mem.Allocator = context.allocator,
	pose: physics.Rigid_Pose = {orientation={w=1}},
	anchor: destruction.Anchor_Policy = .Reject_Anchored,
)
{
	root: destruction.Chunk_Anchor = .Free;
	if anchor != .Reject_Anchored
	{
		root = .World;
	}
	asset_update_test_fixture_init(t, &f.edit, pose, root);
	instance_status: destruction.Instance_Status;
	f.ids[0], instance_status = destruction.instance_reserve(f.instances[:], 0, &f.edit.source.ctx, &f.edit.asset);
	testing.expect_value(t, instance_status, destruction.Instance_Status.Ok);
	testing.expect_value(t, physics.buffer_pool_init_with_allocator(&f.pool, allocator, 128, 1), physics.Status.Ok);
	description: physics.World_Description = physics.world_description_default();
	description.allocator = allocator;
	description.threading.worker_count = workers;
	description.gravity = {0, -9.81, 0};
	description.capacity.shapes_per_type = 1;
	testing.expect_value(t, physics.world_init_with_pool_and_allocation_scope(&f.world, description, &f.pool, .All_Owned), physics.Status.Ok);
	cache_status: destruction.Staging_Status;
	f.caches[0], cache_status = destruction.shape_cache_bind(&f.world, &f.edit.asset, f.cache_handles[0][:]);
	testing.expect_value(t, cache_status, destruction.Staging_Status.Ok);
	native_status: physics.Status;
	// capture the native import directly into its sole deletion owner
	f.caches[0].handles[0], native_status = physics.shape_import_convex_hull(&f.world, &f.edit.source.hull.hull);
	testing.expect_value(t, native_status, physics.Status.Ok);
	members: [3]destruction.Chunk_ID = {0, 1, 2};
	center: Split_Test_Vector;
	tensor: Split_Test_Matrix;
	mass: f64;
	mass, center, tensor = split_test_reference(f.edit.asset.chunks, members[:], {1, 1, 1});
	origin: physics.Vector3 = f.edit.asset.chunks[0].local_pose.position;
	local_weight: [3]f64;
	for chunk in f.edit.asset.chunks
	{
		delta: physics.Vector3 = math.vector3_subtract(chunk.local_pose.position, origin);
		local_weight += [3]f64{f64(delta.x), f64(delta.y), f64(delta.z)} * f64(chunk.mass);
	}
	local_center: physics.Vector3 = {f32(local_weight[0] / mass), f32(local_weight[1] / mass), f32(local_weight[2] / mass)};
	children: [3]physics.Compound_Child;
	for chunk, index in f.edit.asset.chunks
	{
		children[index] = physics.compound_child(f.caches[0].handles[0], {
			position=math.vector3_subtract(math.vector3_subtract(chunk.local_pose.position, origin), local_center),
			orientation=chunk.local_pose.orientation,
		});
	}
	f.initial_shape, native_status = physics.shape_import_compound(&f.world, children[:]);
	testing.expect_value(t, native_status, physics.Status.Ok);
	body: physics.Body_State = split_test_parent(f.edit.asset.chunks, members[:], {1, 1, 1},
		physics.pose({11, 20, -7}, {0, 0.25881904, 0, 0.9659258}), physics.velocity({1, -2, 3}, {0.2, -0.1, 0.3}));
	body.collidable.shape = f.initial_shape;
	body.activity.sleep_threshold = -1;
	if anchor != .Reject_Anchored
	{
		body.local_inertia = {};
		if anchor == .Fixed
		{
			body.velocity = {};
		}
	}
	f.parent, native_status = physics.body_add(&f.world, body);
	testing.expect_value(t, native_status, physics.Status.Ok);
	commit_status: destruction.Commit_Status;
	f.maps[0], commit_status = destruction.body_map_bind(&f.world, f.instances[:], f.ids[0], f.map_entries[0][:]);
	testing.expect_value(t, commit_status, destruction.Commit_Status.Ok);
	testing.expect_value(t, destruction.body_map_attach(&f.world, &f.maps[0], f.instances[:], 0, f.parent), destruction.Commit_Status.Ok);
	f.stage = {bodies=f.stage_bodies[:], shapes=f.stage_shapes[:], new_slots=f.stage_slots[:], children=f.stage_children[:]};
	f.commit.native.handles = f.journal[:];
	f.output = {events=f.events[:], fragments=f.fragments[:], detached=f.detached[:]};
}

revision_activation_test_prepare :: proc (
	t: ^testing.T, f: ^Revision_Activation_Test, anchor: destruction.Anchor_Policy = .Reject_Anchored,
) -> destruction.Staging_Status
{
	update_status: destruction.Asset_Update_Status;
	f.revision, update_status = asset_update_test_create(&f.edit, &f.revision_work, &f.edit.source.ctx);
	if !testing.expect_value(t, update_status, destruction.Asset_Update_Status.Ok)
	{
		return .Invalid_Asset;
	}
	f.migration, update_status = destruction.instance_revision_reserve(f.instances[:], f.ids[0], 1,
		&f.edit.source.ctx, &f.revision, f.edit.view.token, .Conserve_By_Area, 1 << 32);
	if !testing.expect_value(t, update_status, destruction.Asset_Update_Status.Ok)
	{
		return .Invalid_Asset;
	}
	f.ids[1] = f.migration.target;
	return revision_activation_test_stage(t, f, anchor);
}

revision_activation_test_stage :: proc (
	t: ^testing.T, f: ^Revision_Activation_Test, anchor: destruction.Anchor_Policy = .Reject_Anchored,
) -> destruction.Staging_Status
{
	graph_status: destruction.Connectivity_Status;
	f.graph, graph_status = destruction.connectivity_workspace_bind(f.graph_storage[:], 8, 8, 8);
	testing.expect_value(t, graph_status, destruction.Connectivity_Status.Ok);
	result: destruction.Connectivity_Result = destruction.connectivity_update(f.instances[:], f.ids[1], &f.graph, 10000);
	testing.expect_value(t, result.status, destruction.Connectivity_Status.Ok);
	mass_data: destruction.Split_Mass_Data;
	split_status: destruction.Split_Status;
	mass_data, split_status = destruction.split_mass_prepare(&f.revision.asset, f.mass[:]);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
	f.plan_workspace, split_status = destruction.split_plan_workspace_bind(f.plan_storage[:], 8, 8);
	testing.expect_value(t, split_status, destruction.Split_Status.Ok);
	target: destruction.Staging_Target;
	parent: physics.Body_State;
	stage_status: destruction.Staging_Status;
	// binding borrows the World pool, so capture after all setup borrows
	f.caches[1], stage_status = destruction.shape_cache_revision_bind(&f.world, &f.caches[0], &f.revision, f.cache_handles[1][:]);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	commit_status: destruction.Commit_Status;
	f.maps[1], commit_status = destruction.body_map_bind(&f.world, f.instances[:], f.ids[1], f.map_entries[1][:]);
	testing.expect_value(t, commit_status, destruction.Commit_Status.Ok);
	target, parent, stage_status = destruction.staging_target_capture(&f.world, f.parent);
	testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
	f.plan, split_status = destruction.split_plan_prepare(f.instances[:], f.ids[1], mass_data, parent,
		f.graph.changes[:result.published], f.plan_workspace, anchor, .Geometry_Revision);
	if !testing.expect_value(t, split_status, destruction.Split_Status.Ok)
	{
		return .Invalid_Asset;
	}
	bytes: u64;
	stage_status, bytes = destruction.revision_shape_stage_prepare(&f.world, &f.maps[0], f.instances[:], f.migration,
		f.edit.view.token, &f.caches[1], target, f.plan, f.plan_workspace, &f.stage, {live_bytes=1 << 34});
	return stage_status;
}

revision_activation_test_apply :: proc (f: ^Revision_Activation_Test) -> destruction.Commit_Result
{
	return destruction.revision_commit_apply(&f.world, &f.maps[0], &f.maps[1], f.instances[:],
		f.migration, f.edit.view.token, f.edit.cuts[:], f.plan, f.plan_workspace, &f.stage, &f.commit, &f.output);
}

revision_activation_test_destroy :: proc (t: ^testing.T, f: ^Revision_Activation_Test)
{
	if f.commit.predecessor != nil
	{
		testing.expect_value(t, destruction.revision_commit_cleanup(&f.world, &f.commit), destruction.Commit_Status.Ok);
	}
	if f.stage.state != .Empty
	{
		testing.expect_value(t, destruction.shape_stage_discard(&f.world, &f.stage), destruction.Staging_Status.Ok);
	}
	for &mapping in f.maps
	{
		if mapping.state == .Ready
		{
			for entry, id in mapping.entries
			{
				if entry.body != physics.body_handle_invalid()
				{
					testing.expect_value(t, destruction.body_map_remove(&f.world, &mapping, destruction.Component_ID(id)), destruction.Commit_Status.Ok);
				}
			}
		}
	}
	if f.output.world != nil
	{
		testing.expect_value(t, destruction.replacement_output_release(&f.world, &f.output), destruction.Commit_Status.Ok);
	}
	if f.initial_shape != physics.shape_handle_invalid()
	{
		testing.expect_value(t, physics.shape_remove(&f.world, f.initial_shape), physics.Status.Ok);
		f.initial_shape = physics.shape_handle_invalid();
	}
	for index: int = 1; index >= 0; index -= 1
	{
		if f.caches[index].state != .Empty
		{
			testing.expect_value(t, destruction.shape_cache_destroy(&f.world, &f.caches[index]), destruction.Staging_Status.Ok);
		}
		if f.instances[index].state == .Live
		{
			testing.expect_value(t, destruction.instance_release(f.instances[:], f.ids[index]), destruction.Instance_Status.Ok);
		}
	}
	if f.next_revision.asset.state == .Ready
	{
		testing.expect_value(t, destruction.asset_revision_destroy(&f.next_revision), destruction.Asset_Update_Status.Ok);
	}
	if f.revision.asset.state == .Ready
	{
		testing.expect_value(t, destruction.asset_revision_destroy(&f.revision), destruction.Asset_Update_Status.Ok);
	}
	testing.expect_value(t, physics.world_destroy(&f.world), physics.Status.Ok);
	testing.expect_value(t, physics.buffer_pool_destroy(&f.pool), physics.Status.Ok);
	asset_update_test_fixture_destroy(t, &f.edit);
}

revision_activation_test_conservation :: proc (t: ^testing.T, f: ^Revision_Activation_Test, parent: physics.Body_State, first: int = 0)
{
	r: Split_Test_Matrix = split_test_rotation(parent.pose.orientation);
	linear, angular, weighted_position: Split_Test_Vector;
	mass: f64;
	for fragment in f.output.fragments[first:int(f.output.fragment_count)]
	{
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&f.world, fragment.body);
		testing.expect_value(t, status, physics.Status.Ok);
		m: f64 = 1 / f64(body.local_inertia.inverse_mass);
		v: Split_Test_Vector = split_test_vector(body.velocity.linear);
		p: Split_Test_Vector = split_test_vector(body.pose.position);
		delta: Split_Test_Vector = p - split_test_vector(parent.pose.position);
		expected: Split_Test_Vector = split_test_vector(parent.velocity.linear) + split_test_cross(split_test_vector(parent.velocity.angular), delta);
		for axis: int = 0; axis < 3; axis += 1
		{
			split_test_close(t, v[axis], expected[axis], 1);
		}
		mass += m;
		linear += m * v;
		weighted_position += m * p;
		angular += split_test_transform(split_test_rotate_tensor(r, split_test_invert(split_test_matrix(body.local_inertia.inverse_inertia_tensor))),
			split_test_vector(body.velocity.angular)) + split_test_cross(delta, m * v);
	}
	old_mass: f64 = 1 / f64(parent.local_inertia.inverse_mass);
	split_test_close(t, mass, old_mass, old_mass);
	old_angular: Split_Test_Vector = split_test_transform(split_test_rotate_tensor(r, split_test_invert(split_test_matrix(parent.local_inertia.inverse_inertia_tensor))), split_test_vector(parent.velocity.angular));
	for axis: int = 0; axis < 3; axis += 1
	{
		split_test_close(t, linear[axis], old_mass * split_test_vector(parent.velocity.linear)[axis], old_mass);
		split_test_close(t, weighted_position[axis] / mass, split_test_vector(parent.pose.position)[axis], 1);
		split_test_close(t, angular[axis], old_angular[axis], old_mass);
	}
}

@(test)
revision_activation_preserves_registered_children_and_physical_motion :: proc (t: ^testing.T)
{
	for workers: i32 = 1; workers <= 4; workers *= 2
	{
		for variant: int = 0; variant < 3; variant += 1
		{
			f: Revision_Activation_Test;
			pose: physics.Rigid_Pose = {orientation={w=1}};
			if variant > 0
			{
				pose = physics.pose({0.375, -0.25, 0.125}, {0.38268343, 0, 0, 0.9238795});
			}
			revision_activation_test_init(t, &f, workers, context.allocator, pose);
			defer revision_activation_test_destroy(t, &f);
			testing.expect_value(t, revision_activation_test_prepare(t, &f), destruction.Staging_Status.Ok);
			parent: physics.Body_State;
			status: physics.Status;
			parent, status = physics.body_get(&f.world, f.parent);
			testing.expect_value(t, status, physics.Status.Ok);
			handle: physics.Shape_Handle = f.caches[0].handles[0];
			testing.expect_value(t, f.caches[1].handles[0], handle);
			testing.expect_value(t, destruction.shape_cache_destroy(&f.world, &f.caches[0]), destruction.Staging_Status.In_Use);
			if variant == 2
			{
				// the same flat topology through a tree-backed original source
				compound: ^simulation.Compound;
				compound, status = physics.shape_borrow_typed(&f.world, f.initial_shape, simulation.Compound);
				testing.expect_value(t, status, physics.Status.Ok);
				big: physics.Shape_Handle;
				big, status = physics.shape_import_big_compound(&f.world, compound.children.memory[:int(compound.children.length)]);
				testing.expect_value(t, status, physics.Status.Ok);
				// replace only before capturing/staging again. old source remains owned
				testing.expect_value(t, destruction.shape_stage_discard(&f.world, &f.stage), destruction.Staging_Status.Ok);
				parent.collidable.shape = big;
				testing.expect_value(t, physics.body_apply(&f.world, f.parent, parent), physics.Status.Ok);
				testing.expect_value(t, physics.shape_remove(&f.world, f.initial_shape), physics.Status.Ok);
				f.initial_shape = big;
				f.plan.parent = parent;
				target: destruction.Staging_Target;
				stage_status: destruction.Staging_Status;
				target, parent, stage_status = destruction.staging_target_capture(&f.world, f.parent);
				testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
				testing.expect_value(t, destruction.shape_stage_prepare(&f.world, &f.caches[1], target, f.instances[:], f.plan, f.plan_workspace, &f.stage), destruction.Staging_Status.Ok);
			}
			result: destruction.Commit_Result = revision_activation_test_apply(&f);
			if !testing.expect_value(t, result.status, destruction.Commit_Status.Ok)
			{
				continue;
			}
			testing.expect_value(t, f.maps[0].state, destruction.Body_Map_State.Empty);
			testing.expect_value(t, f.caches[0].state, destruction.Shape_Cache_State.Empty);
			testing.expect_value(t, f.caches[1].handles[0], handle);
			testing.expect_value(t, f.output.fragment_count, i32(2));
			revision_activation_test_conservation(t, &f, parent);
			testing.expect_value(t, physics.shape_remove(&f.world, f.initial_shape), physics.Status.Ok);
			f.initial_shape = physics.shape_handle_invalid();
			info: physics.Shape_Info;
			info, status = physics.shape_inspect(&f.world, handle);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, info.reference_count, 2);
			// old metadata can go once its instance/readers join. live native
			// compounds and new metadata still use the same original hull owner
			testing.expect_value(t, destruction.instance_release(f.instances[:], f.ids[0]), destruction.Instance_Status.Ok);
			testing.expect_value(t, destruction.asset_destroy(&f.edit.asset), destruction.Asset_Status.Ok);
			for step: int = 0; step < 24; step += 1
			{
				testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
			}
		}
	}
}

@(test)
revision_activation_rejects_stale_inputs_and_output_pressure_without_publication :: proc (t: ^testing.T)
{
	f: Revision_Activation_Test;
	revision_activation_test_init(t, &f);
	defer revision_activation_test_destroy(t, &f);
	testing.expect_value(t, revision_activation_test_prepare(t, &f), destruction.Staging_Status.Ok);
	parent: physics.Body_State;
	status: physics.Status;
	parent, status = physics.body_get(&f.world, f.parent);
	testing.expect_value(t, status, physics.Status.Ok);
	for variant: int = 0; variant < 4; variant += 1
	{
		current: destruction.Fracture_Token = f.edit.view.token;
		if variant == 0
		{
			current.revision += 1;
		}
		if variant == 1
		{
			f.output.fragments = nil;
		}
		if variant == 2
		{
			destruction.fracture_job_request_cancel(&f.edit.jobs[0]);
		}
		result: destruction.Commit_Result = destruction.revision_commit_apply(&f.world, &f.maps[0], &f.maps[1], f.instances[:],
			f.migration, current, f.edit.cuts[:], f.plan, f.plan_workspace, &f.stage, &f.commit, &f.output);
		testing.expect(t, result.status != .Ok);
		testing.expect_value(t, f.output.event_count, i32(0));
		testing.expect_value(t, f.output.fragment_count, i32(0));
		testing.expect_value(t, f.maps[0].state, destruction.Body_Map_State.Ready);
		testing.expect_value(t, f.maps[0].entries[0].body, f.parent);
		for entry in f.maps[1].entries
		{
			testing.expect_value(t, entry.body, physics.body_handle_invalid());
		}
		actual: physics.Body_State;
		actual, status = physics.body_get(&f.world, f.parent);
		testing.expect_value(t, status, physics.Status.Ok);
		testing.expect_value(t, actual, parent);
		f.output.fragments = f.fragments[:];
	}
}

@(test)
revision_successor_cache_cancellation_preserves_native_predecessor :: proc (t: ^testing.T)
{
	f: Revision_Activation_Test;
	revision_activation_test_init(t, &f);
	defer revision_activation_test_destroy(t, &f);
	testing.expect_value(t, revision_activation_test_prepare(t, &f), destruction.Staging_Status.Ok);
	handle: physics.Shape_Handle = f.caches[0].handles[0];
	testing.expect_value(t, destruction.shape_stage_discard(&f.world, &f.stage), destruction.Staging_Status.Ok);
	// one private imported half has an external reference, so cancellation
	// must retain both the exact deletion journal and the predecessor lease
	child: [1]physics.Compound_Child = {physics.compound_child(f.caches[1].handles[1], physics.pose({}))};
	blocker: physics.Shape_Handle;
	status: physics.Status;
	blocker, status = physics.shape_import_compound(&f.world, child[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, destruction.shape_cache_destroy(&f.world, &f.caches[1]), destruction.Staging_Status.Cleanup_Blocked);
	testing.expect_value(t, f.caches[0].state, destruction.Shape_Cache_State.Lent);
	testing.expect_value(t, f.caches[1].handles[0], handle);
	testing.expect_value(t, physics.shape_remove(&f.world, blocker), physics.Status.Ok);
	testing.expect_value(t, destruction.shape_cache_destroy(&f.world, &f.caches[1]), destruction.Staging_Status.Ok);
	testing.expect_value(t, f.caches[0].state, destruction.Shape_Cache_State.Ready);
	testing.expect_value(t, f.caches[0].handles[0], handle);
	info: physics.Shape_Info;
	info, status = physics.shape_inspect(&f.world, handle);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, info.reference_count, 3);
}

@(test)
revision_connected_geometry_rebuild_and_explicit_support_policies :: proc (t: ^testing.T)
{
	for variant: int = 0; variant < 3; variant += 1
	{
		anchor: destruction.Anchor_Policy = .Reject_Anchored;
		if variant == 1
		{
			anchor = .Fixed;
		}
		else if variant == 2
		{
			anchor = .Kinematic;
		}
		f: Revision_Activation_Test;
		revision_activation_test_init(t, &f, 1, context.allocator, {orientation={w=1}}, anchor);
		defer revision_activation_test_destroy(t, &f);
		bonds: [4]destruction.Bond;
		if variant == 0
		{
			// both descendants still connect through existing parent bonds. no
			// invented cap bond is necessary, and there is exactly one new body
			bonds = {asset_test_bond(0, 1), asset_test_bond(0, 3), asset_test_bond(1, 2), asset_test_bond(3, 2)};
			for &bond in bonds
			{
				bond.area = 1;
			}
			f.edit.edits[0].replacements = bonds[:2];
			f.edit.edits[1].replacements = bonds[2:];
		}
		testing.expect_value(t, revision_activation_test_prepare(t, &f, anchor), destruction.Staging_Status.Ok);
		if variant == 0
		{
			testing.expect_value(t, f.plan.piece_count, i32(1));
			mass_data: destruction.Split_Mass_Data = {asset=&f.revision.asset, children=f.mass[:4]};
			ignored: destruction.Split_Plan;
			split_status: destruction.Split_Status;
			ignored, split_status = destruction.split_plan_prepare(f.instances[:], f.ids[1], mass_data, f.plan.parent,
				f.graph.changes[:1], f.plan_workspace);
			testing.expect_value(t, split_status, destruction.Split_Status.No_Split);
		}
		parent: physics.Body_State = f.plan.parent;
		result: destruction.Commit_Result = revision_activation_test_apply(&f);
		if !testing.expect_value(t, result.status, destruction.Commit_Status.Ok)
		{
			continue;
		}
		if variant == 0
		{
			revision_activation_test_conservation(t, &f, parent);
		}
		else
		{
			anchor_body: physics.Body_State;
			free_body: physics.Body_State;
			status: physics.Status;
			anchor_body, status = physics.body_get(&f.world, f.maps[1].entries[0].body);
			testing.expect_value(t, status, physics.Status.Ok);
			free_body, status = physics.body_get(&f.world, f.maps[1].entries[1].body);
			testing.expect_value(t, status, physics.Status.Ok);
			testing.expect_value(t, anchor_body.local_inertia.inverse_mass, f32(0));
			split_test_close(t, f64(free_body.local_inertia.inverse_mass), 1 / f64(1.5), 1);
			if variant == 1
			{
				for step: int = 0; step < 120; step += 1
				{
					testing.expect_value(t, physics.world_step(&f.world, 1.0 / 60.0), physics.Status.Ok);
				}
				after: physics.Body_State;
				after, status = physics.body_get(&f.world, f.maps[1].entries[0].body);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, after.pose, anchor_body.pose);
				after, status = physics.body_get(&f.world, f.maps[1].entries[1].body);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect(t, after.pose.position.y < free_body.pose.position.y - 5);
			}
			else
			{
				bodies: [2]physics.Body_State = {anchor_body, free_body};
				for body in bodies
				{
					displacement: Split_Test_Vector = split_test_vector(body.pose.position) - split_test_vector(parent.pose.position);
					expected: Split_Test_Vector = split_test_vector(parent.velocity.linear) + split_test_cross(split_test_vector(parent.velocity.angular), displacement);
					for axis: int = 0; axis < 3; axis += 1
					{
						split_test_close(t, split_test_vector(body.velocity.linear)[axis], expected[axis], 1);
					}
				}
			}
		}
	}
}

@(test)
revision_staging_budget_and_warm_retry_do_not_duplicate_hulls :: proc (t: ^testing.T)
{
	probe: Asset_Allocation_Probe = {backing=context.allocator};
	f: Revision_Activation_Test;
	revision_activation_test_init(t, &f, 1, {procedure=asset_test_allocator, data=&probe});
	defer revision_activation_test_destroy(t, &f);
	testing.expect_value(t, revision_activation_test_prepare(t, &f), destruction.Staging_Status.Ok);
	testing.expect_value(t, destruction.shape_stage_discard(&f.world, &f.stage), destruction.Staging_Status.Ok);
	for variant: int = 0; variant < 3; variant += 1
	{
		target: destruction.Staging_Target;
		parent: physics.Body_State;
		status: destruction.Staging_Status;
		target, parent, status = destruction.staging_target_capture(&f.world, f.parent);
		testing.expect_value(t, status, destruction.Staging_Status.Ok);
		limits: destruction.Revision_Staging_Limits = {live_bytes=1 << 34};
		if variant == 0
		{
			limits.live_bytes = 0;
		}
		else if variant == 1
		{
			limits.other_live_bytes = max(u64);
		}
		else
		{
			limits.live_bytes = f.revision.admitted_live_bytes;
		}
		probe.requests = 0;
		probe.fail_at = 1;
		bytes: u64;
		status, bytes = destruction.revision_shape_stage_prepare(&f.world, &f.maps[0], f.instances[:], f.migration, f.edit.view.token,
			&f.caches[1], target, f.plan, f.plan_workspace, &f.stage, limits);
		testing.expect_value(t, status, destruction.Staging_Status.Capacity_Missing);
		testing.expect_value(t, probe.requests, 0);
		testing.expect_value(t, f.stage.state, destruction.Shape_Stage_State.Empty);
	}
	probe.requests = 0;
	probe.fail_at = 1;
	for cycle: int = 0; cycle < 64; cycle += 1
	{
		target: destruction.Staging_Target;
		parent: physics.Body_State;
		status: destruction.Staging_Status;
		target, parent, status = destruction.staging_target_capture(&f.world, f.parent);
		testing.expect_value(t, status, destruction.Staging_Status.Ok);
		bytes: u64;
		status, bytes = destruction.revision_shape_stage_prepare(&f.world, &f.maps[0], f.instances[:], f.migration, f.edit.view.token,
			&f.caches[1], target, f.plan, f.plan_workspace, &f.stage, {live_bytes=1 << 34});
		testing.expect_value(t, status, destruction.Staging_Status.Ok);
		testing.expect(t, bytes > f.revision.admitted_live_bytes);
		testing.expect_value(t, f.stage.new_count, i32(0));
		testing.expect_value(t, destruction.shape_stage_discard(&f.world, &f.stage), destruction.Staging_Status.Ok);
	}
	testing.expect_value(t, probe.requests, 0);
	probe.fail_at = 0;
}

@(test)
revision_cold_failures_preserve_parent_and_retry_same_state :: proc (t: ^testing.T)
{
	for phase: int = 0; phase < 2; phase += 1
	{
		sites, after_add: int;
		for failure: int = 0; failure <= sites; failure += 1
		{
			tracker: mem.Tracking_Allocator;
			mem.tracking_allocator_init(&tracker, context.allocator);
			probe: Asset_Allocation_Probe = {backing=mem.tracking_allocator(&tracker)};
			f: Revision_Activation_Test;
			revision_activation_test_init(t, &f, 1, {procedure=asset_test_allocator, data=&probe});
			if phase == 1
			{
				// exercise each body's real cold constraint-list allocation after
				// common bulk admission, including a failed added-body prefix
				simulation_value: ^physics.Simulation;
				status: physics.Status;
				simulation_value, status = physics.world_borrow_simulation(&f.world);
				testing.expect_value(t, status, physics.Status.Ok);
				simulation_value.bodies.minimum_constraint_capacity_per_body = 4097;
			}
			if phase == 0
			{
				probe.requests = 0;
				probe.fail_at = failure;
			}
			stage_status: destruction.Staging_Status = revision_activation_test_prepare(t, &f);
			result: destruction.Commit_Result;
			if phase == 1
			{
				testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
				probe.requests = 0;
				probe.fail_at = failure;
				result = revision_activation_test_apply(&f);
			}
			if failure == 0
			{
				sites = probe.requests;
				testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
				if phase == 1
				{
					testing.expect_value(t, result.status, destruction.Commit_Status.Ok);
				}
			}
			else
			{
				if phase == 0
				{
					testing.expect_value(t, stage_status, destruction.Staging_Status.Import_Failed);
				}
				else
				{
					testing.expect(t, result.status != .Ok);
					if result.added > 0
					{
						after_add += 1;
					}
				}
				testing.expect_value(t, f.maps[0].entries[0].body, f.parent);
				testing.expect_value(t, f.maps[0].state, destruction.Body_Map_State.Ready);
				testing.expect_value(t, f.output.event_count, i32(0));
				testing.expect_value(t, f.output.fragment_count, i32(0));
				body: physics.Body_State;
				status: physics.Status;
				body, status = physics.body_get(&f.world, f.parent);
				testing.expect_value(t, status, physics.Status.Ok);
				testing.expect_value(t, body.collidable.shape, f.initial_shape);
				probe.fail_at = 0;
				if f.stage.state == .Empty
				{
					target: destruction.Staging_Target;
					target, body, stage_status = destruction.staging_target_capture(&f.world, f.parent);
					testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
					bytes: u64;
					stage_status, bytes = destruction.revision_shape_stage_prepare(&f.world, &f.maps[0], f.instances[:], f.migration, f.edit.view.token,
						&f.caches[1], target, f.plan, f.plan_workspace, &f.stage, {live_bytes=1 << 34});
					testing.expect_value(t, stage_status, destruction.Staging_Status.Ok);
				}
				result = revision_activation_test_apply(&f);
				testing.expect_value(t, result.status, destruction.Commit_Status.Ok);
				testing.expect_value(t, f.output.event_count, i32(1));
			}
			probe.fail_at = 0;
			revision_activation_test_destroy(t, &f);
			testing.expect_value(t, len(tracker.allocation_map), 0);
			testing.expect_value(t, len(tracker.bad_free_array), 0);
			mem.tracking_allocator_destroy(&tracker);
		}
		if phase == 1
		{
			testing.expect(t, after_add > 0);
		}
	}
}
