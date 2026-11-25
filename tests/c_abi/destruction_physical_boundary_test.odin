#+vet !unused-imports

package destruction_physical_boundary_tests

import memory "entasis:memory"
import simulation "entasis:internal/simulation"

import "base:runtime"
import "core:mem"
import "core:testing"
import entasis_c "entasis:bindings/c"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

when simulation.PRECISION_MODE != .Double_Coordinates
{
	physical_fixture :: struct
	{
		owner: entasis_c.Entasis_Destruction_Context,
		asset: entasis_c.Entasis_Destruction_Asset,
		instance: entasis_c.Entasis_Destruction_Instance,
		workspace: entasis_c.Entasis_Destruction_Workspace,
		world: entasis_c.Entasis_World,
		physical: entasis_c.Entasis_Destruction_Physical,
		hull, shape: physics.Shape_Handle,
		parent: physics.Body_Handle,
	}

	physical_fixture_init :: proc (f: ^physical_fixture, workers: u32 = 1) -> physics.Status
	{
		ctx: cooking.Cooking_Context;
		if cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 128) != .Ok
		{
			return .Capacity_Missing;
		}
		defer _ = cooking.cooking_context_destroy(&ctx);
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
			return status;
		}
		defer _ = cooking.cooked_hull_destroy(&hull);
		chunks: [3]destruction.Chunk;
		for &chunk, index in chunks
		{
			chunk = {local_pose=physics.pose({f32(index - 1) * 2.25, 0, 0}), mass=1,
				material=physics.material_default(), shape_slot=0, parent=destruction.CHUNK_ID_NONE, support=.Support};
		}
		bonds: [2]destruction.Bond = {{a=0, b=1, centroid={-1.125, 0, 0}, normal={1, 0, 0}, area=4, strength=5},
			{a=1, b=2, centroid={1.125, 0, 0}, normal={1, 0, 0}, area=4, strength=5}};
		slots: [1]^cooking.Cooked_Hull = {&hull};
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=slots[:]});
		if asset_status != .Ok
		{
			return .Invalid_Description;
		}
		defer _ = destruction.asset_destroy(&asset);
		size: int;
		size, status = destruction.asset_bundle_encoded_size(&asset, nil, 1048576);
		if status != .Ok
		{
			return status;
		}
		bytes: []u8 = make([]u8, size);
		defer delete(bytes);
		_, status = destruction.asset_bundle_encode(&asset, nil, 1048576, bytes);
		if status != .Ok
		{
			return status;
		}
		description: entasis_c.Entasis_Destruction_Context_Description;
		_ = entasis_c.abi_destruction_context_description_init(&description);
		if entasis_c.abi_destruction_context_create(&description, &f.owner, nil) != entasis_c.Entasis_Status(0)
		{
			return .Capacity_Missing;
		}
		limits: entasis_c.Entasis_Destruction_Decode_Limits = {chunks=16, bonds=16, shape_slots=16, record_bytes=1048576,
			live_span_bytes=16777216, work=2000000, hull_points=1024, hull_faces=1024, hull_indices=4096,
			hull_record_bytes=1048576, hull_live_span_bytes=4194304, hull_work=1000000};
		consumed: u64;
		if entasis_c.abi_destruction_asset_load(&f.owner, 0, raw_data(bytes), u64(len(bytes)), &limits, &f.asset, &consumed, nil) != 0 ||
			entasis_c.abi_destruction_instance_create(&f.owner, 0, f.asset, &f.instance, nil) != 0
		{
			return .Invalid_Description;
		}
		work: entasis_c.Entasis_Destruction_Workspace_Description;
		_ = entasis_c.abi_destruction_workspace_description_init(&work);
		work.command_capacity = 4;
		work.change_capacity = 3;
		if entasis_c.abi_destruction_workspace_create(&f.owner, f.instance, &work, &f.workspace, nil) != 0
		{
			return .Capacity_Missing;
		}
		world_description: entasis_c.Entasis_World_Description = entasis_c.abi_world_description_default();
		world_description.gravity = {};
		world_description.threading.worker_count = workers;
		world_description.capacity.bodies = 4;
		world_description.capacity.shapes_per_type = 2;
		world_description.capacity.constraints = 8;
		world_description.capacity.pairs = 64;
		world_description.capacity.collision_child_pairs = 128;
		world_description.damping.linear = 0;
		world_description.damping.angular = 0;
		extensions: entasis_c.Entasis_World_Extensions = entasis_c.abi_world_extensions_default();
		extensions.allocation_scope = 1;
		if entasis_c.abi_world_init_extended(&f.world, &world_description, &extensions, nil) != 0
		{
			return .Capacity_Missing;
		}
		world: ^physics.World = &entasis_c.abi_world_get(&f.world).world;
		f.hull, status = physics.shape_import_convex_hull(world, &hull.hull);
		if status != .Ok
		{
			return status;
		}
		children: [3]physics.Compound_Child;
		for chunk, index in chunks
		{
			children[index] = physics.compound_child(f.hull, chunk.local_pose);
		}
		f.shape, status = physics.shape_import_compound(world, children[:]);
		if status != .Ok
		{
			return status;
		}
		inertia: physics.Body_Inertia = {inverse_mass=1.0 / 3.0,
			inverse_inertia_tensor={xx=0.5, yy=1.0 / 12.125, zz=1.0 / 12.125}};
		parent: physics.Body_State = physics.body_dynamic(f.shape, inertia,
			physics.pose({10, 20, -5}, {0, 0, 0.25881904, 0.9659258}),
			physics.velocity({1, 2, 3}, {0.3, -0.2, 0.1}), physics.body_activity(-1, 255));
		f.parent, status = physics.body_add(world, parent);
		if status != .Ok
		{
			return status;
		}
		physical: entasis_c.Entasis_Destruction_Physical_Description;
		_ = entasis_c.abi_destruction_physical_description_init(&physical);
		physical.detached_capacity = 4;
		if entasis_c.abi_destruction_physical_create(&f.workspace, &f.world, &physical, &f.physical, nil) != 0 ||
			entasis_c.abi_destruction_physical_attach(&f.physical, 0, entasis_c.abi_body_handle_from_core(f.parent), nil) != 0
		{
			return .Invalid_Description;
		}
		return .Ok;
	}

	physical_fixture_break :: proc (t: ^testing.T, f: ^physical_fixture, bond: i32) -> u64
	{
		command: entasis_c.Entasis_Destruction_Damage_Command = {sequence=91, bond=bond, amount=5};
		damage: entasis_c.Entasis_Destruction_Damage_Result;
		graph: entasis_c.Entasis_Destruction_Connectivity_Result;
		testing.expect_value(t, entasis_c.abi_destruction_damage_enqueue(&f.workspace, &command, 1, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_damage_apply(&f.workspace, 1, &damage, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, damage.broken, u64(1));
		testing.expect_value(t, entasis_c.abi_destruction_connectivity_update(&f.workspace, 1000, &graph, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, graph.published, u64(2));
		return graph.batch;
	}

	physical_fixture_commit :: proc (t: ^testing.T, f: ^physical_fixture, batch: u64, source: i32) -> u64
	{
		pieces: u64;
		diagnostic: entasis_c.Entasis_Diagnostic;
		prepared: entasis_c.Entasis_Status = entasis_c.abi_destruction_physical_prepare(&f.physical, batch, source, 0, &pieces, &diagnostic);
		testing.expect_value(t, prepared, entasis_c.Entasis_Status(0));
		testing.expect_value(t, pieces, u64(2));
		result: entasis_c.Entasis_Destruction_Replacement_Result;
		testing.expect_value(t, entasis_c.abi_destruction_physical_commit(&f.physical, 0, &result, &diagnostic), entasis_c.Entasis_Status(0));
		testing.expect_value(t, result.added, u64(2));
		return result.batch;
	}

	physical_fixture_close :: proc (t: ^testing.T, f: ^physical_fixture)
	{
		if f.physical.opaque != nil
		{
			event: entasis_c.Entasis_Destruction_Replacement_Event;
			if entasis_c.abi_destruction_physical_event_get(&f.physical, &event, nil) == 0
			{
				testing.expect_value(t, entasis_c.abi_destruction_physical_event_release(&f.physical, event.batch, nil), entasis_c.Entasis_Status(0));
			}
			testing.expect_value(t, entasis_c.abi_destruction_physical_discard(&f.physical, nil), entasis_c.Entasis_Status(0));
			for component: i32 = 0; component < 3; component += 1
			{
				testing.expect_value(t, entasis_c.abi_destruction_physical_remove_body(&f.physical, component, nil), entasis_c.Entasis_Status(0));
			}
			testing.expect_value(t, entasis_c.abi_destruction_physical_destroy(&f.physical, nil), entasis_c.Entasis_Status(0));
		}
		counts: entasis_c.Entasis_Destruction_Workspace_Counts;
		testing.expect_value(t, entasis_c.abi_destruction_workspace_get_counts(&f.workspace, &counts, nil), entasis_c.Entasis_Status(0));
		if counts.component_events != 0
		{
			testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&f.workspace, counts.batch, nil), entasis_c.Entasis_Status(0));
		}
		world: ^physics.World = &entasis_c.abi_world_get(&f.world).world;
		testing.expect_value(t, physics.shape_remove(world, f.shape), physics.Status.Ok);
		testing.expect_value(t, physics.shape_remove(world, f.hull), physics.Status.Ok);
		testing.expect_value(t, entasis_c.abi_world_destroy(&f.world, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_workspace_destroy(&f.workspace, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_instance_destroy(&f.owner, &f.instance, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_asset_destroy(&f.owner, &f.asset, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_context_destroy(&f.owner, nil), entasis_c.Entasis_Status(0));
	}

	// independent double-precision quaternion rotation and rigid velocity field
	physical_reference_offset :: proc "contextless" (q: physics.Quaternion, x: f64) -> [3]f64
	{
		return {x * (1 - 2 * (f64(q.y) * f64(q.y) + f64(q.z) * f64(q.z))),
			2 * x * (f64(q.x) * f64(q.y) + f64(q.w) * f64(q.z)),
			2 * x * (f64(q.x) * f64(q.z) - f64(q.w) * f64(q.y))};
	}

	@(test)
	destruction_c_physical_inherited_motion_and_repeated_split :: proc (t: ^testing.T)
	{
		for workers: u32 = 1; workers <= 4; workers *= 2
		{
			f: physical_fixture;
			if !testing.expect_value(t, physical_fixture_init(&f, workers), physics.Status.Ok)
			{
				return;
			}
			defer physical_fixture_close(t, &f);
			world: ^physics.World = &entasis_c.abi_world_get(&f.world).world;
			parent: physics.Body_State;
			parent, _ = physics.body_get(world, f.parent);
			batch: u64 = physical_fixture_break(t, &f, 0);
			physical_batch: u64 = physical_fixture_commit(t, &f, batch, 0);
			fragments: [2]entasis_c.Entasis_Destruction_Fragment;
			required: u64;
			testing.expect_value(t, entasis_c.abi_destruction_physical_fragments_copy(&f.physical, physical_batch, raw_data(fragments[:]), 2, &required, nil), entasis_c.Entasis_Status(0));
			centers: [2]f64 = {-2.25, 1.125};
			masses: [2]f64 = {1, 2};
			for fragment, index in fragments
			{
				body: physics.Body_State;
				body, _ = physics.body_get(world, entasis_c.abi_body_handle_to_core(fragment.body));
				d: [3]f64 = physical_reference_offset(parent.pose.orientation, centers[index]);
				position: [3]f64 = {f64(parent.pose.position.x) + d[0], f64(parent.pose.position.y) + d[1], f64(parent.pose.position.z) + d[2]};
				w: [3]f64 = {f64(parent.velocity.angular.x), f64(parent.velocity.angular.y), f64(parent.velocity.angular.z)};
				velocity: [3]f64 = {f64(parent.velocity.linear.x) + w[1] * d[2] - w[2] * d[1],
					f64(parent.velocity.linear.y) + w[2] * d[0] - w[0] * d[2], f64(parent.velocity.linear.z) + w[0] * d[1] - w[1] * d[0]};
				actual_position: [3]f64 = {f64(body.pose.position.x), f64(body.pose.position.y), f64(body.pose.position.z)};
				actual_velocity: [3]f64 = {f64(body.velocity.linear.x), f64(body.velocity.linear.y), f64(body.velocity.linear.z)};
				for axis: int = 0; axis < 3; axis += 1
				{
					testing.expect(t, abs(actual_position[axis] - position[axis]) < 0.00003);
					testing.expect(t, abs(actual_velocity[axis] - velocity[axis]) < 0.00003);
				}
				testing.expect(t, abs(f64(body.local_inertia.inverse_mass) - 1 / masses[index]) < 0.000001);
				testing.expect_value(t, body.velocity.angular, parent.velocity.angular);
			}
			testing.expect_value(t, entasis_c.abi_destruction_physical_event_release(&f.physical, physical_batch, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&f.workspace, batch, nil), entasis_c.Entasis_Status(0));
			for step: int = 0; step < 16; step += 1
			{
				testing.expect_value(t, entasis_c.abi_world_step(&f.world, 1.0 / 60.0, nil), entasis_c.Entasis_Status(0));
			}
			batch = physical_fixture_break(t, &f, 1);
			physical_batch = physical_fixture_commit(t, &f, batch, 1);
			testing.expect_value(t, physical_batch, u64(2));
			testing.expect_value(t, entasis_c.abi_destruction_physical_event_release(&f.physical, physical_batch, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&f.workspace, batch, nil), entasis_c.Entasis_Status(0));
			for step: int = 0; step < 120; step += 1
			{
				testing.expect_value(t, entasis_c.abi_world_step(&f.world, 1.0 / 60.0, nil), entasis_c.Entasis_Status(0));
			}
		}
	}

	@(test)
	destruction_c_physical_retired_shape_and_cache_cleanup :: proc (t: ^testing.T)
	{
		f: physical_fixture;
		if !testing.expect_value(t, physical_fixture_init(&f), physics.Status.Ok)
		{
			return;
		}
		defer physical_fixture_close(t, &f);
		world: ^physics.World = &entasis_c.abi_world_get(&f.world).world;
		batch: u64 = physical_fixture_break(t, &f, 0);
		physical_batch: u64 = physical_fixture_commit(t, &f, batch, 0);
		testing.expect_value(t, entasis_c.abi_destruction_physical_event_release(&f.physical, physical_batch, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&f.workspace, batch, nil), entasis_c.Entasis_Status(0));
		resource: ^entasis_c.abi_destruction_physical_resource = entasis_c.abi_destruction_physical_get(&f.physical);
		retired_shape: physics.Shape_Handle = resource.mapping.entries[1].owned_shape;
		testing.expect(t, retired_shape != physics.shape_handle_invalid());
		blocker: physics.Body_Handle;
		status: physics.Status;
		blocker, status = physics.body_add(world, physics.body_kinematic(retired_shape, physics.pose({1000, 0, 0}), {}, physics.body_activity(-1, 255)));
		testing.expect_value(t, status, physics.Status.Ok);
		batch = physical_fixture_break(t, &f, 1);
		physical_batch = physical_fixture_commit(t, &f, batch, 1);
		testing.expect_value(t, entasis_c.abi_destruction_physical_event_release(&f.physical, physical_batch, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&f.workspace, batch, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		event: entasis_c.Entasis_Destruction_Replacement_Event;
		testing.expect_value(t, entasis_c.abi_destruction_physical_event_get(&f.physical, &event, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, event.batch, physical_batch);
		testing.expect_value(t, physics.body_remove(world, blocker), physics.Status.Ok);
		testing.expect_value(t, entasis_c.abi_destruction_physical_event_release(&f.physical, physical_batch, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_component_events_release(&f.workspace, batch, nil), entasis_c.Entasis_Status(0));
		blocker, status = physics.body_add(world, physics.body_kinematic(resource.cache.handles[0], physics.pose({1000, 0, 0}), {}, physics.body_activity(-1, 255)));
		testing.expect_value(t, status, physics.Status.Ok);
		for component: i32 = 0; component < 3; component += 1
		{
			testing.expect_value(t, entasis_c.abi_destruction_physical_remove_body(&f.physical, component, nil), entasis_c.Entasis_Status(0));
		}
		testing.expect_value(t, entasis_c.abi_destruction_physical_destroy(&f.physical, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect(t, f.physical.opaque != nil);
		testing.expect_value(t, entasis_c.abi_world_destroy(&f.world, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, entasis_c.abi_world_clear(&f.world, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, entasis_c.abi_destruction_workspace_destroy(&f.workspace, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, physics.body_remove(world, blocker), physics.Status.Ok);
		testing.expect_value(t, entasis_c.abi_destruction_physical_destroy(&f.physical, nil), entasis_c.Entasis_Status(0));
	}

	@(test)
	destruction_c_physical_serial_capacity_and_reader_fence :: proc (t: ^testing.T)
	{
		f: physical_fixture;
		if !testing.expect_value(t, physical_fixture_init(&f), physics.Status.Ok)
		{
			return;
		}
		defer physical_fixture_close(t, &f);
		batch: u64 = physical_fixture_break(t, &f, 0);
		pieces: u64 = 99;
		testing.expect_value(t, entasis_c.abi_world_begin_read(&f.world, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_physical_prepare(&f.physical, batch, 0, 0, &pieces, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, pieces, u64(99));
		testing.expect_value(t, entasis_c.abi_world_end_read(&f.world, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_physical_prepare(&f.physical, batch, 0, 99, &pieces, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, entasis_c.abi_destruction_physical_prepare(&f.physical, batch, 0, 0, &pieces, nil), entasis_c.Entasis_Status(0));
		resource: ^entasis_c.abi_destruction_physical_resource = entasis_c.abi_destruction_physical_get(&f.physical);
		resource.physical_serial = max(u64);
		result: entasis_c.Entasis_Destruction_Replacement_Result = {batch=99};
		testing.expect_value(t, entasis_c.abi_destruction_physical_commit(&f.physical, 0, &result, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
		testing.expect_value(t, result.batch, u64(99));
		resource.physical_serial = 0;
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&resource.world.world, f.parent);
		testing.expect_value(t, status, physics.Status.Ok);
		body.velocity.linear.x += 1;
		testing.expect_value(t, physics.body_set_velocity(&resource.world.world, f.parent, body.velocity), physics.Status.Ok);
		testing.expect_value(t, entasis_c.abi_destruction_physical_commit(&f.physical, 0, &result, nil), entasis_c.Entasis_Status(physics.Status.Not_Found));
		testing.expect_value(t, result.batch, u64(0));
		testing.expect_value(t, entasis_c.abi_destruction_physical_discard(&f.physical, nil), entasis_c.Entasis_Status(0));
		physical_batch: u64 = physical_fixture_commit(t, &f, batch, 0);
		testing.expect_value(t, physical_batch, u64(1));
	}

	@(test)
	destruction_c_physical_external_constraint_admission_and_complete_report :: proc (t: ^testing.T)
	{
		f: physical_fixture;
		if !testing.expect_value(t, physical_fixture_init(&f), physics.Status.Ok)
		{
			return;
		}
		defer physical_fixture_close(t, &f);
		resource: ^entasis_c.abi_destruction_physical_resource = entasis_c.abi_destruction_physical_get(&f.physical);
		joint: physics.Constraint_Handle;
		status: physics.Status;
		joint, status = physics.constraint_add_1(&resource.world.world, f.parent,
			physics.One_Body_Linear_Motor{target_velocity={1, 0, 0}, settings={maximum_force=10, damping=1}});
		testing.expect_value(t, status, physics.Status.Ok);
		batch: u64 = physical_fixture_break(t, &f, 0);
		pieces: u64;
		testing.expect_value(t, entasis_c.abi_destruction_physical_prepare(&f.physical, batch, 0, 0, &pieces, nil), entasis_c.Entasis_Status(0));
		result: entasis_c.Entasis_Destruction_Replacement_Result;
		testing.expect_value(t, entasis_c.abi_destruction_physical_commit(&f.physical, 0, &result, nil), entasis_c.Entasis_Status(physics.Status.Invalid_Argument));
		testing.expect_value(t, result.added, u64(0));
		// the same stage can retry an explicit policy without recooking or adding bodies
		reserved: []physics.Constraint_Info = resource.output.detached;
		resource.output.detached = reserved[:0];
		testing.expect_value(t, entasis_c.abi_destruction_physical_commit(&f.physical, 1, &result, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
		resource.output.detached = reserved;
		testing.expect_value(t, entasis_c.abi_destruction_physical_commit(&f.physical, 1, &result, nil), entasis_c.Entasis_Status(0));
		event: entasis_c.Entasis_Destruction_Replacement_Event;
		testing.expect_value(t, entasis_c.abi_destruction_physical_event_get(&f.physical, &event, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, event.detached_count, u64(1));
		records: [1]entasis_c.Entasis_Constraint_Info = {{body_count=77}};
		required: u64 = 99;
		testing.expect_value(t, entasis_c.abi_destruction_physical_detached_copy(&f.physical, event.batch, raw_data(records[:]), 0, &required, nil), entasis_c.Entasis_Status(physics.Status.Capacity_Missing));
		testing.expect_value(t, records[0].body_count, u8(77));
		testing.expect_value(t, required, u64(1));
		testing.expect_value(t, entasis_c.abi_destruction_physical_detached_copy(&f.physical, event.batch, raw_data(records[:]), 1, &required, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, records[0].handle, entasis_c.abi_constraint_handle_from_core(joint));
		testing.expect_value(t, records[0].body_count, u8(1));
		testing.expect_value(t, records[0].bodies[0], entasis_c.abi_body_handle_from_core(f.parent));
		testing.expect_value(t, entasis_c.abi_destruction_physical_event_release(&f.physical, event.batch, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_destruction_physical_detached_copy(&f.physical, event.batch, raw_data(records[:]), 1, &required, nil), entasis_c.Entasis_Status(physics.Status.Not_Found));
	}
}
else
{
	precision_allocator_probe :: struct
	{
		requests: int,
		live: int,
	}

	precision_allocate :: proc "c" (user: rawptr, size, alignment: u64) -> rawptr
	{
		context = runtime.default_context();
		probe: ^precision_allocator_probe = (^precision_allocator_probe)(user);
		probe.requests += 1;
		memory: rawptr;
		error: mem.Allocator_Error;
		memory, error = mem.alloc(int(size), int(alignment), runtime.heap_allocator());
		if error != nil
		{
			return nil;
		}
		probe.live += 1;
		return memory;
	}

	precision_deallocate :: proc "c" (user, memory: rawptr, size, alignment: u64)
	{
		context = runtime.default_context();
		probe: ^precision_allocator_probe = (^precision_allocator_probe)(user);
		_ = size;
		_ = alignment;
		mem.free(memory, runtime.heap_allocator());
		probe.live -= 1;
	}

	@(test)
	mixed64_c_world_ingresses_preserve_access :: proc (t: ^testing.T)
	{
		probe: precision_allocator_probe;
		allocator: entasis_c.Entasis_Allocator = {struct_size=u32(size_of(entasis_c.Entasis_Allocator)),
			struct_version=entasis_c.ENTASIS_STRUCT_VERSION, user_context=&probe,
			allocate=precision_allocate, deallocate=precision_deallocate};
		owner: entasis_c.Entasis_Destruction_Context;
		description: entasis_c.Entasis_Destruction_Context_Description;
		_ = entasis_c.abi_destruction_context_description_init(&description);
		description.allocator = allocator;
		if !testing.expect_value(t, entasis_c.abi_destruction_context_create(&description, &owner, nil), entasis_c.Entasis_Status(0))
		{
			return;
		}
		defer testing.expect_value(t, entasis_c.abi_destruction_context_destroy(&owner, nil), entasis_c.Entasis_Status(0));
		asset: entasis_c.Entasis_Destruction_Asset;
		limits: entasis_c.Entasis_Destruction_Decode_Limits = {chunks=256, bonds=512, shape_slots=256,
			record_bytes=1048576, live_span_bytes=16777216, work=20000000, hull_points=1024,
			hull_faces=1024, hull_indices=4096, hull_record_bytes=1048576,
			hull_live_span_bytes=4194304, hull_work=10000000};
		bytes: string = #load("destruction_fixture.entd");
		consumed: u64;
		if !testing.expect_value(t, entasis_c.abi_destruction_asset_load(&owner, 0, ([^]u8)(raw_data(bytes)),
			u64(len(bytes)), &limits, &asset, &consumed, nil), entasis_c.Entasis_Status(0))
		{
			return;
		}
		defer testing.expect_value(t, entasis_c.abi_destruction_asset_destroy(&owner, &asset, nil), entasis_c.Entasis_Status(0));
		instance: entasis_c.Entasis_Destruction_Instance;
		testing.expect_value(t, entasis_c.abi_destruction_instance_create(&owner, 0, asset, &instance, nil), entasis_c.Entasis_Status(0));
		defer testing.expect_value(t, entasis_c.abi_destruction_instance_destroy(&owner, &instance, nil), entasis_c.Entasis_Status(0));
		workspace: entasis_c.Entasis_Destruction_Workspace;
		work_description: entasis_c.Entasis_Destruction_Workspace_Description;
		_ = entasis_c.abi_destruction_workspace_description_init(&work_description);
		testing.expect_value(t, entasis_c.abi_destruction_workspace_create(&owner, instance, &work_description, &workspace, nil), entasis_c.Entasis_Status(0));
		defer testing.expect_value(t, entasis_c.abi_destruction_workspace_destroy(&workspace, nil), entasis_c.Entasis_Status(0));
		worker: entasis_c.Entasis_Fracture_Worker;
		worker_description: entasis_c.Entasis_Fracture_Worker_Description;
		_ = entasis_c.abi_fracture_worker_description_init(&worker_description);
		worker_description.allocator = allocator;
		testing.expect_value(t, entasis_c.abi_fracture_worker_create(&worker_description, &worker, nil), entasis_c.Entasis_Status(0));
		defer testing.expect_value(t, entasis_c.abi_fracture_worker_destroy(&worker, nil), entasis_c.Entasis_Status(0));
		request: entasis_c.Entasis_Fracture_Request;
		_ = entasis_c.abi_fracture_request_init(&request);
		request.token = {object=65539, generation=9987, revision=123};
		request.sequence = 1;
		request.mass = 8;
		request.offset = 0.25;
		job: entasis_c.Entasis_Fracture_Job;
		testing.expect_value(t, entasis_c.abi_fracture_job_submit(&worker, &owner, asset, 0, &request, &job, nil), entasis_c.Entasis_Status(0));
		defer testing.expect_value(t, entasis_c.abi_fracture_job_release(&worker, &job, nil), entasis_c.Entasis_Status(0));
		operations: u32;
		testing.expect_value(t, entasis_c.abi_fracture_job_advance(&worker, job, 4, &operations, nil), entasis_c.Entasis_Status(0));
		ready: entasis_c.Entasis_Fracture_Completion;
		testing.expect_value(t, entasis_c.abi_fracture_collect_next(&worker, &request.token, &ready, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, ready.state, u32(destruction.Fracture_Job_State.Ready));
		world: entasis_c.Entasis_World;
		world_description: entasis_c.Entasis_World_Description = entasis_c.abi_world_description_default();
		world_description.allocator = allocator;
		world_description.gravity = {};
		world_description.threading.worker_count = 1;
		extensions: entasis_c.Entasis_World_Extensions = entasis_c.abi_world_extensions_default();
		extensions.allocation_scope = 1;
		testing.expect_value(t, entasis_c.abi_world_init_extended(&world, &world_description, &extensions, nil), entasis_c.Entasis_Status(0));
		world_owner: ^entasis_c.abi_world_resource = entasis_c.abi_world_get(&world);
		shape: physics.Shape_Handle;
		status: physics.Status;
		shape, status = physics.shape_add(&world_owner.world, physics.sphere(1));
		testing.expect_value(t, status, .Ok);
		parent: physics.Body_Handle;
		position: physics.Global_Position = {1e9 + 0.002, -1e9 - 0.004, 1e9 + 0.008};
		parent, status = physics.body_add_global(&world_owner.world, physics.body_dynamic(shape,
			{inverse_mass=1, inverse_inertia_tensor={xx=2.5, yy=2.5, zz=2.5}}, physics.pose(), {},
			physics.body_activity(-1, 255)), position);
		testing.expect_value(t, status, .Ok);
		pose_before: physics.Global_Pose;
		pose_before, status = physics.body_get_global_pose(&world_owner.world, parent);
		testing.expect_value(t, status, .Ok);
		pool: ^memory.Buffer_Pool;
		pool, status = physics.world_borrow_pool(&world_owner.world);
		testing.expect_value(t, status, .Ok);
		pool_before: memory.Buffer_Pool = pool^;
		requests_before: int = probe.requests;
		live_before: int = probe.live;
		work: ^entasis_c.abi_destruction_workspace_resource = entasis_c.abi_destruction_workspace_get(&workspace);
		jobs: ^entasis_c.abi_fracture_worker_resource = entasis_c.abi_fracture_worker_get(&worker);
		reserved_before: u64 = jobs.native.reserved_bytes;
		state_before: destruction.Fracture_Job_State = jobs.jobs[int(job.slot)].state;
		physical: entasis_c.Entasis_Destruction_Physical;
		activation: entasis_c.Entasis_Fracture_Activation;
		physical_description: entasis_c.Entasis_Destruction_Physical_Description;
		_ = entasis_c.abi_destruction_physical_description_init(&physical_description);
		diagnostic: entasis_c.Entasis_Diagnostic;
		rejected: entasis_c.Entasis_Status = entasis_c.Entasis_Status(physics.Status.Invalid_Argument);
		testing.expect_value(t, entasis_c.abi_destruction_physical_create(&workspace, &world, &physical_description,
			&physical, &diagnostic), rejected);
		testing.expect_value(t, physical.opaque, rawptr(nil));
		testing.expect_value(t, work.physical, (^entasis_c.abi_destruction_physical_resource)(nil));
		testing.expect_value(t, entasis_c.abi_fracture_activation_create(&world, &physical_description, &activation, &diagnostic), rejected);
		testing.expect_value(t, activation.opaque, rawptr(nil));
		imported: entasis_c.Entasis_Shape_Handle = {packed=0x12345678};
		inertia: entasis_c.Entasis_Body_Inertia = {inverse_mass=-9, inverse_inertia_tensor={xx=-7}};
		inertia_before: entasis_c.Entasis_Body_Inertia = inertia;
		testing.expect_value(t, entasis_c.abi_fracture_job_import_source(&worker, job, &world, &imported, &inertia, &diagnostic), rejected);
		testing.expect_value(t, imported.packed, u32(0x12345678));
		testing.expect_value(t, inertia, inertia_before);
		testing.expect_value(t, pool^, pool_before);
		testing.expect_value(t, probe.requests, requests_before);
		testing.expect_value(t, probe.live, live_before);
		testing.expect_value(t, jobs.native.reserved_bytes, reserved_before);
		testing.expect_value(t, jobs.native.job_count, 1);
		testing.expect_value(t, jobs.slots[int(job.slot)].activation, (^entasis_c.abi_fracture_activation_resource)(nil));
		testing.expect_value(t, jobs.jobs[int(job.slot)].state, state_before);
		testing.expect_value(t, world_owner.destruction_binding_count, i32(0));
		testing.expect_value(t, world_owner.header.access, .Ready);
		pose_after: physics.Global_Pose;
		pose_after, status = physics.body_get_global_pose(&world_owner.world, parent);
		testing.expect_value(t, status, .Ok);
		testing.expect_value(t, pose_after, pose_before);
		query: entasis_c.Entasis_Query_Context;
		testing.expect_value(t, entasis_c.abi_query_context_init(&query, &world, nil, nil, nil), entasis_c.Entasis_Status(0));
		stack: [128]i32;
		hit: entasis_c.Entasis_Global_Ray_Hit;
		segment: entasis_c.Entasis_World_Precision_Segment = {start={position.x - 2, position.y, position.z},
			end={position.x + 2, position.y, position.z}};
		testing.expect_value(t, entasis_c.abi_query_context_ray_cast_global_closest(&query, segment, nil, &hit,
			raw_data(stack[:]), u64(len(stack)), nil), entasis_c.Entasis_Status(0));
		testing.expect(t, hit.t > 0 && hit.t < 1);
		queried: entasis_c.Entasis_Body_Handle;
		testing.expect_value(t, entasis_c.abi_collidable_body_handle(hit.collidable, &queried, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, queried, entasis_c.abi_body_handle_from_core(parent));
		testing.expect_value(t, entasis_c.abi_query_context_destroy(&query, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_world_step(&world, 1.0 / 60.0, nil), entasis_c.Entasis_Status(0));
		testing.expect_value(t, entasis_c.abi_world_destroy(&world, nil), entasis_c.Entasis_Status(0));
	}
}
