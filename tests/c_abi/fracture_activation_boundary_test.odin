package fracture_activation_boundary_tests

import "core:testing"
import entasis_c "entasis:bindings/c"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

activation_world_init :: proc (world: ^entasis_c.Entasis_World, workers: u32) -> entasis_c.Entasis_Status
{
	description: entasis_c.Entasis_World_Description = entasis_c.abi_world_description_default();
	description.threading.worker_count = workers;
	description.gravity = {0, -10, 0};
	description.damping.linear = 0;
	description.damping.angular = 0;
	description.capacity.bodies = 8;
	description.capacity.statics = 1;
	description.capacity.shapes_per_type = 8;
	description.capacity.constraints = 16;
	description.capacity.initial_constraints_per_type_batch = 4;
	description.capacity.pairs = 64;
	description.capacity.broad_phase_candidates = 64;
	description.capacity.collision_child_pairs = 64;
	description.capacity.pending_pairs_per_worker = 64;
	extensions: entasis_c.Entasis_World_Extensions = entasis_c.abi_world_extensions_default();
	extensions.allocation_scope = 1;
	return entasis_c.abi_world_init_extended(world, &description, &extensions, nil);
}

activation_source_load :: proc (owner: ^entasis_c.Entasis_Destruction_Context, asset: ^entasis_c.Entasis_Destruction_Asset) -> entasis_c.Entasis_Status
{
	description: entasis_c.Entasis_Destruction_Context_Description;
	_ = entasis_c.abi_destruction_context_description_init(&description);
	status: entasis_c.Entasis_Status = entasis_c.abi_destruction_context_create(&description, owner, nil);
	if status != 0
	{
		return status;
	}
	limits: entasis_c.Entasis_Destruction_Decode_Limits = {chunks=256, bonds=512, shape_slots=256,
		record_bytes=1048576, live_span_bytes=16777216, work=20000000, hull_points=1024,
		hull_faces=1024, hull_indices=4096, hull_record_bytes=1048576, hull_live_span_bytes=4194304, hull_work=10000000};
	bytes: string = #load("destruction_fixture.entd");
	consumed: u64;
	return entasis_c.abi_destruction_asset_load(owner, 0, ([^]u8)(raw_data(bytes)), u64(len(bytes)), &limits, asset, &consumed, nil);
}

activation_compare_state :: proc (t: ^testing.T, a, b: physics.Body_State)
{
	av: [9]f32 = {a.pose.position.x, a.pose.position.y, a.pose.position.z,
		a.velocity.linear.x, a.velocity.linear.y, a.velocity.linear.z,
		a.velocity.angular.x, a.velocity.angular.y, a.velocity.angular.z};
	bv: [9]f32 = {b.pose.position.x, b.pose.position.y, b.pose.position.z,
		b.velocity.linear.x, b.velocity.linear.y, b.velocity.linear.z,
		b.velocity.angular.x, b.velocity.angular.y, b.velocity.angular.z};
	for index: int = 0; index < len(av); index += 1
	{
		testing.expect(t, abs(f64(av[index]) - f64(bv[index])) < 1e-5);
	}
	testing.expect_value(t, a.local_inertia.inverse_mass, b.local_inertia.inverse_mass);
	testing.expect_value(t, a.local_inertia.inverse_inertia_tensor.xx, b.local_inertia.inverse_inertia_tensor.xx);
	testing.expect_value(t, a.local_inertia.inverse_inertia_tensor.yx, b.local_inertia.inverse_inertia_tensor.yx);
	testing.expect_value(t, a.local_inertia.inverse_inertia_tensor.yy, b.local_inertia.inverse_inertia_tensor.yy);
	testing.expect_value(t, a.local_inertia.inverse_inertia_tensor.zx, b.local_inertia.inverse_inertia_tensor.zx);
	testing.expect_value(t, a.local_inertia.inverse_inertia_tensor.zy, b.local_inertia.inverse_inertia_tensor.zy);
	testing.expect_value(t, a.local_inertia.inverse_inertia_tensor.zz, b.local_inertia.inverse_inertia_tensor.zz);
}

@(test)
fracture_activation_matches_independent_native_jobs_and_stepping :: proc (t: ^testing.T)
{
	for workers in ([3]u32{1, 2, 4})
	{
		for normal in ([3]physics.Vector3{{1, 0, 0}, {0, 1, 0}, {1, 0.25, -0.5}})
		{
			owner: entasis_c.Entasis_Destruction_Context;
			asset: entasis_c.Entasis_Destruction_Asset;
			testing.expect_value(t, activation_source_load(&owner, &asset), entasis_c.Entasis_Status(0));
			worker: entasis_c.Entasis_Fracture_Worker;
			worker_description: entasis_c.Entasis_Fracture_Worker_Description;
			_ = entasis_c.abi_fracture_worker_description_init(&worker_description);
			testing.expect_value(t, entasis_c.abi_fracture_worker_create(&worker_description, &worker, nil), entasis_c.Entasis_Status(0));
			request: entasis_c.Entasis_Fracture_Request;
			_ = entasis_c.abi_fracture_request_init(&request);
			request.mass = 8;
			request.token = {object=65539, generation=9987, revision=123};
			request.sequence = 1;
			request.normal = {normal.x, normal.y, normal.z};
			request.offset = 0.25;
			job: entasis_c.Entasis_Fracture_Job;
			testing.expect_value(t, entasis_c.abi_fracture_job_submit(&worker, &owner, asset, 0, &request, &job, nil), entasis_c.Entasis_Status(0));
			direct_worker: destruction.Fracture_Worker;
			testing.expect_value(t, destruction.fracture_worker_init(&direct_worker, context.allocator, 1, 16777216, 128), .Ok);
			direct_job: [1]destruction.Fracture_Job;
			token: destruction.Fracture_Token = {object=request.token.object, generation=request.token.generation, revision=request.token.revision};
			limits: destruction.Fracture_Limits = {points=1024, faces=1024, indices=8192, output_bytes=8388608,
				working_bytes=16777216, cut_depth=16, fragments=2};
			native_request: destruction.Fracture_Request = {token=token, sequence=1, mass=8, plane={normal=normal, offset=0.25}};
			source: ^cooking.Cooked_Hull = &entasis_c.abi_destruction_context_get(&owner).assets[0].bundle.hulls[0];
			testing.expect_value(t, destruction.fracture_job_prepare(&direct_worker, &direct_job[0], source, native_request, limits), .Ok);
			testing.expect_value(t, entasis_c.abi_destruction_asset_destroy(&owner, &asset, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_destruction_context_destroy(&owner, nil), entasis_c.Entasis_Status(0));
			operations: u32;
			testing.expect_value(t, entasis_c.abi_fracture_job_advance(&worker, job, 4, &operations, nil), entasis_c.Entasis_Status(0));
			job_status: destruction.Fracture_Job_Status;
			job_status, operations = destruction.fracture_job_advance(&direct_job[0], 4);
			testing.expect_value(t, job_status, .Ok);
			ready: entasis_c.Entasis_Fracture_Completion;
			testing.expect_value(t, entasis_c.abi_fracture_collect_next(&worker, &request.token, &ready, nil), entasis_c.Entasis_Status(0));
			publications: [1]destruction.Fracture_Publication;
			tokens: [1]destruction.Fracture_Token = {token};
			collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(direct_job[:], tokens[:], 0, publications[:], 1);
			testing.expect_value(t, collection.count, 1);
			world, direct: entasis_c.Entasis_World;
			testing.expect_value(t, activation_world_init(&world, workers), entasis_c.Entasis_Status(0));
			testing.expect_value(t, activation_world_init(&direct, workers), entasis_c.Entasis_Status(0));
			cw: ^physics.World = &entasis_c.abi_world_get(&world).world;
			dw: ^physics.World = &entasis_c.abi_world_get(&direct).world;
			shape: entasis_c.Entasis_Shape_Handle;
			inertia: entasis_c.Entasis_Body_Inertia;
			testing.expect_value(t, entasis_c.abi_fracture_job_import_source(&worker, job, &world, &shape, &inertia, nil), entasis_c.Entasis_Status(0));
			direct_shape: physics.Shape_Handle;
			status: physics.Status;
			direct_shape, status = physics.shape_import_convex_hull(dw, &direct_job[0].snapshot);
			testing.expect_value(t, status, .Ok);
			direct_inertia: physics.Body_Inertia;
			direct_inertia, status = simulation.convex_hull_inertia(&direct_job[0].snapshot, 8);
			testing.expect_value(t, status, .Ok);
			body: physics.Body_State = physics.body_dynamic(entasis_c.abi_shape_handle_to_core(shape), entasis_c.abi_inertia_to_core(inertia),
				physics.pose({2, 8, -1}, {0, 0.25881904, 0, 0.9659258}), physics.velocity({1, 0.5, -0.25}, {0.1, 0.2, 0.3}), physics.body_activity(-1, 255));
			parent: entasis_c.Entasis_Body_Handle;
			cbody: entasis_c.Entasis_Body_Description = entasis_c.abi_body_description_from_core(body);
			testing.expect_value(t, entasis_c.abi_body_add(&world, &cbody, &parent, nil), entasis_c.Entasis_Status(0));
			body.collidable.shape = direct_shape;
			body.local_inertia = direct_inertia;
			direct_parent: physics.Body_Handle;
			direct_parent, status = physics.body_add(dw, body);
			testing.expect_value(t, status, .Ok);
			activation: entasis_c.Entasis_Fracture_Activation;
			description: entasis_c.Entasis_Destruction_Physical_Description;
			_ = entasis_c.abi_destruction_physical_description_init(&description);
			testing.expect_value(t, entasis_c.abi_fracture_activation_create(&world, &description, &activation, nil), entasis_c.Entasis_Status(0));
			metadata: cooking.Cooking_Context;
			testing.expect_value(t, cooking.cooking_context_init_with_allocator(&metadata, context.allocator, 128, 4), .Ok);
			cut: destruction.Runtime_Cut;
			events: [1]destruction.Replacement_Event;
			fragments: [2]destruction.Published_Fragment;
			output: destruction.Replacement_Output = {events=events[:], fragments=fragments[:]};
			material: entasis_c.Entasis_Material = entasis_c.abi_material_default();
			testing.expect_value(t, entasis_c.abi_fracture_activation_prepare(&activation, &worker, job, &request.token, parent, &material, nil, 0, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, destruction.runtime_cut_prepare(dw, &metadata, publications[0], token, direct_parent, physics.material_default(), &cut), .Ok);
			result: entasis_c.Entasis_Destruction_Replacement_Result;
			testing.expect_value(t, entasis_c.abi_fracture_activation_commit(&activation, &request.token, 0, &result, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, destruction.runtime_cut_commit(dw, &cut, token, &output), .Ok);
			testing.expect_value(t, entasis_c.abi_fracture_job_release(&worker, &job, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_fracture_worker_destroy(&worker, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, destruction.fracture_job_release(&direct_job[0]), .Ok);
			testing.expect_value(t, destruction.fracture_worker_destroy(&direct_worker), .Ok);
			copied: [2]entasis_c.Entasis_Destruction_Fragment;
			required: u64;
			testing.expect_value(t, entasis_c.abi_fracture_activation_fragments_copy(&activation, result.batch, raw_data(copied[:]), 2, &required, nil), entasis_c.Entasis_Status(0));
			for step: int = 0; step <= 60; step += 1
			{
				for index: int = 0; index < 2; index += 1
				{
					a, b: physics.Body_State;
					a, status = physics.body_get(cw, entasis_c.abi_body_handle_to_core(copied[index].body));
					testing.expect_value(t, status, .Ok);
					b, status = physics.body_get(dw, fragments[index].body);
					testing.expect_value(t, status, .Ok);
					activation_compare_state(t, a, b);
				}
				if step < 60
				{
					testing.expect_value(t, entasis_c.abi_world_step(&world, 1.0 / 60.0, nil), entasis_c.Entasis_Status(0));
					testing.expect_value(t, physics.world_step(dw, 1.0 / 60.0), .Ok);
				}
			}
			testing.expect_value(t, entasis_c.abi_fracture_activation_event_release(&activation, result.batch, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_fracture_activation_remove_body(&activation, 0, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_fracture_activation_remove_body(&activation, 1, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_fracture_activation_destroy(&activation, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, destruction.replacement_output_release(dw, &output), .Ok);
			testing.expect_value(t, destruction.runtime_cut_destroy(dw, &cut), .Ok);
			testing.expect_value(t, cooking.cooking_context_destroy(&metadata), .Ok);
			testing.expect_value(t, physics.shape_remove(cw, entasis_c.abi_shape_handle_to_core(shape)), .Ok);
			testing.expect_value(t, physics.shape_remove(dw, direct_shape), .Ok);
			testing.expect_value(t, entasis_c.abi_world_destroy(&world, nil), entasis_c.Entasis_Status(0));
			testing.expect_value(t, entasis_c.abi_world_destroy(&direct, nil), entasis_c.Entasis_Status(0));
		}
	}
}
