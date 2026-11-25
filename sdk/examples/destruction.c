#include <entasis/entasis.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

enum
{
    SAMPLE_RECORD_LIMIT = 1 << 20,
    SAMPLE_CHUNKS = 8,
    SAMPLE_STEPS = 120
};

/* one application owns these handles at stable addresses until cleanup succeeds */
typedef struct destruction_example_t
{
    const char *operation;
    entasis_diagnostic_t diagnostic;
    entasis_destruction_context_t source;
    entasis_destruction_asset_t asset;
    entasis_fracture_worker_t worker;
    entasis_fracture_job_t job;
    entasis_fracture_request_t request;
    entasis_fracture_completion_t completion;
    entasis_buffer_pool_t pool;
    entasis_world_t world;
    entasis_shape_handle_t original_shape;
    entasis_body_handle_t parent;
    entasis_fracture_activation_t activation;
    entasis_destruction_replacement_result_t replacement;
    entasis_fracture_activation_event_t event;
    entasis_destruction_fragment_t fragments[2];
} destruction_example_t;

/* the application bounds file allocation before handing untrusted bytes to the decoder */
entasis_status_t destruction_read_sample(const char *path, uint8_t **out_bytes, uint64_t *out_count)
{
    FILE *file = fopen(path, "rb");
    if (file == NULL)
    {
        return ENTASIS_STATUS_INVALID_ARGUMENT;
    }
    entasis_status_t status = ENTASIS_STATUS_INVALID_DESCRIPTION;
    uint8_t *bytes = NULL;
    if (fseek(file, 0, SEEK_END) == 0)
    {
        const long count = ftell(file);
        if (count > 0 && count <= SAMPLE_RECORD_LIMIT && fseek(file, 0, SEEK_SET) == 0)
        {
            bytes = malloc((size_t)count);
            if (bytes == NULL)
            {
                status = ENTASIS_STATUS_CAPACITY_MISSING;
            }
            else if (fread(bytes, 1u, (size_t)count, file) == (size_t)count && fgetc(file) == EOF && ferror(file) == 0)
            {
                *out_bytes = bytes;
                *out_count = (uint64_t)count;
                status = ENTASIS_STATUS_OK;
            }
        }
    }
    if (fclose(file) != 0 && status == ENTASIS_STATUS_OK)
    {
        *out_bytes = NULL;
        *out_count = 0u;
        status = ENTASIS_STATUS_INVALID_ARGUMENT;
    }
    if (status != ENTASIS_STATUS_OK)
    {
        free(bytes);
    }
    return status;
}

entasis_status_t destruction_submit_sample(destruction_example_t *example, const char *path)
{
    example->operation = "read prepared sample";
    uint8_t *bytes = NULL;
    uint64_t count = 0u;
    entasis_status_t status = destruction_read_sample(path, &bytes, &count);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "create loaded-asset context";
    entasis_destruction_context_description_t description;
    status = entasis_destruction_context_description_init(&description);
    if (status == ENTASIS_STATUS_OK)
    {
        status = entasis_destruction_context_create(&description, &example->source, &example->diagnostic);
    }
    if (status == ENTASIS_STATUS_OK)
    {
        /* these bounds cover the cooker's eight nodes, at most ten leaf-pair
           bonds and eight hulls, using its declared geometry/storage ceilings */
        const entasis_destruction_decode_limits_t limits = {
            .chunks = SAMPLE_CHUNKS, .bonds = 10u, .shape_slots = SAMPLE_CHUNKS, .record_bytes = SAMPLE_RECORD_LIMIT, .live_span_bytes = 2u << 20, .work = 200000000u, .hull_points = 256u, .hull_faces = 64u, .hull_indices = 1024u, .hull_record_bytes = SAMPLE_RECORD_LIMIT, .hull_live_span_bytes = 2u << 20, .hull_work = 100000000u};
        example->operation = "decode complete prepared sample";
        uint64_t consumed = 0u;
        status = entasis_destruction_asset_load(&example->source, 0u, bytes, count, &limits,
                                                &example->asset, &consumed, &example->diagnostic);
        if (status == ENTASIS_STATUS_OK && consumed != count)
        {
            status = ENTASIS_STATUS_INVALID_DESCRIPTION;
        }
    }
    /* successful decoding owns its copy independently of these input bytes */
    free(bytes);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "read sample chunk count";
    uint64_t required = 0u;
    status = entasis_destruction_asset_copy_chunks(&example->source, example->asset, NULL, 0u,
                                                   &required, &example->diagnostic);
    if (status != ENTASIS_STATUS_CAPACITY_MISSING || required != SAMPLE_CHUNKS)
    {
        return ENTASIS_STATUS_INVALID_DESCRIPTION;
    }
    entasis_destruction_chunk_t chunks[SAMPLE_CHUNKS];
    status = entasis_destruction_asset_copy_chunks(&example->source, example->asset, chunks, SAMPLE_CHUNKS,
                                                   &required, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    /* slot zero is the original eight-unit root, not one of its prefractured leaves */
    if (chunks[0].shape_slot != 0u || chunks[0].mass != 8.0f)
    {
        return ENTASIS_STATUS_INVALID_DESCRIPTION;
    }
    example->operation = "create one-job worker";
    entasis_fracture_worker_description_t worker_description;
    status = entasis_fracture_worker_description_init(&worker_description);
    if (status == ENTASIS_STATUS_OK)
    {
        worker_description.job_capacity = 1u;
        worker_description.working_byte_limit = 2u << 20;
        worker_description.storage_byte_limit = 1u << 20;
        status = entasis_fracture_worker_create(&worker_description, &example->worker, &example->diagnostic);
    }
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "submit copied source snapshot";
    status = entasis_fracture_request_init(&example->request);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->request.token.object = 1u;
    example->request.token.generation = 1u;
    example->request.token.revision = 1u;
    example->request.sequence = 1u;
    example->request.plane_id = 100u;
    example->request.offset = 0.25;
    example->request.mass = 8.0f;
    example->request.limits.points = 256u;
    example->request.limits.faces = 64u;
    example->request.limits.indices = 1024u;
    example->request.limits.output_bytes = 1u << 20;
    example->request.limits.working_bytes = 2u << 20;
    example->request.limits.cut_depth = 1u;
    example->request.limits.fragments = 2u;
    status = entasis_fracture_job_submit(&example->worker, &example->source, example->asset, 0u,
                                         &example->request, &example->job, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "release copied source asset";
    status = entasis_destruction_asset_destroy(&example->source, &example->asset, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    return entasis_destruction_context_destroy(&example->source, &example->diagnostic);
}

entasis_status_t destruction_activate_sample(destruction_example_t *example)
{
    example->operation = "execute four complete cut stages";
    uint32_t operations = 0u;
    entasis_status_t status = entasis_fracture_job_advance(&example->worker, example->job, 4u,
                                                           &operations, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "collect current cut publication";
    status = entasis_fracture_collect_next(&example->worker, &example->request.token,
                                           &example->completion, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    if (example->completion.state != ENTASIS_FRACTURE_STATE_READY)
    {
        return ENTASIS_STATUS_INVALID_DESCRIPTION;
    }
    example->operation = "create fully owned World pool";
    entasis_world_description_t description = entasis_world_description_default();
    description.threading.worker_count = 1u;
    description.solve.velocity_iterations = 1;
    description.solve.substeps = 4;
    /* at commit the intact parent and both children coexist before retirement */
    description.capacity.bodies = 3;
    description.capacity.shapes_per_type = 3;
    description.capacity.statics = 1;
    description.capacity.constraints = 8;
    description.capacity.initial_constraints_per_type_batch = 1;
    description.capacity.minimum_constraints_per_body = 4;
    description.capacity.pairs = 8;
    description.capacity.broad_phase_candidates = 8;
    description.capacity.collision_child_pairs = 16;
    description.capacity.pending_pairs_per_worker = 8;
    status = entasis_buffer_pool_init_extended(&example->pool, 128u, 1u, &description.allocator,
                                               ENTASIS_ALLOCATION_ALL_OWNED, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "create idle one-worker World";
    entasis_world_extensions_t extensions = entasis_world_extensions_default();
    extensions.allocation_scope = ENTASIS_ALLOCATION_ALL_OWNED;
    status = entasis_world_init_with_pool_extended(&example->world, &description, &example->pool,
                                                   &extensions, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    /* import into the World, using the job's centered snapshot and its full inertia */
    example->operation = "import original source registration";
    entasis_body_inertia_t inertia;
    status = entasis_fracture_job_import_source(&example->worker, example->job, &example->world,
                                                &example->original_shape, &inertia, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "add freely rotating source body";
    const entasis_vector3_t position = {0.0f, 8.0f, 0.0f};
    const entasis_quaternion_t orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    const entasis_vector3_t linear = {0.3f, 0.0f, 0.0f};
    const entasis_vector3_t angular = {0.0f, 0.1f, 0.2f};
    const entasis_body_description_t body = entasis_body_dynamic(example->original_shape, inertia,
                                                                 entasis_pose(position, orientation), entasis_velocity(linear, angular), entasis_body_activity(-1.0f, 255u));
    status = entasis_body_add(&example->world, &body, &example->parent, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "reserve two-fragment activation";
    entasis_destruction_physical_description_t physical;
    status = entasis_destruction_physical_description_init(&physical);
    if (status == ENTASIS_STATUS_OK)
    {
        physical.detached_capacity = 0u;
        physical.storage_byte_limit = 1u << 20;
        status = entasis_fracture_activation_create(&example->world, &physical, &example->activation, &example->diagnostic);
    }
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "stage current cut without retiring parent";
    const entasis_material_t material = entasis_material_default();
    status = entasis_fracture_activation_prepare(&example->activation, &example->worker, example->job,
                                                 &example->request.token, example->parent, &material, NULL, 0, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "commit two-piece replacement";
    status = entasis_fracture_activation_commit(&example->activation, &example->request.token,
                                                ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &example->replacement, &example->diagnostic);
    /* a published serial certifies retirement even if later metadata cleanup blocks */
    example->event.batch = example->replacement.batch;
    if (example->replacement.batch != 0u)
    {
        example->parent = entasis_body_handle_invalid();
    }
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "read complete physical event";
    status = entasis_fracture_activation_event_get(&example->activation, &example->event, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    uint64_t required = 0u;
    status = entasis_fracture_activation_fragments_copy(&example->activation, example->event.batch,
                                                        NULL, 0u, &required, &example->diagnostic);
    if (status != ENTASIS_STATUS_CAPACITY_MISSING || required != 2u)
    {
        return ENTASIS_STATUS_INVALID_DESCRIPTION;
    }
    status = entasis_fracture_activation_fragments_copy(&example->activation, example->event.batch,
                                                        example->fragments, 2u, &required, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->operation = "release physical event before stepping";
    status = entasis_fracture_activation_event_release(&example->activation, example->event.batch, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    example->event.batch = 0u;
    example->operation = "release copied job before stepping";
    status = entasis_fracture_job_release(&example->worker, &example->job, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    return entasis_fracture_worker_destroy(&example->worker, &example->diagnostic);
}

entasis_status_t destruction_step_fragments(destruction_example_t *example)
{
    example->operation = "step independent native fragments";
    for (uint32_t step = 0u; step < SAMPLE_STEPS; ++step)
    {
        const entasis_status_t status = entasis_world_step(&example->world, 1.0f / 60.0f, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    example->operation = "observe two finite fragments and conserved mass";
    double mass = 0.0;
    for (uint32_t index = 0u; index < 2u; ++index)
    {
        entasis_body_state_t body;
        const entasis_status_t status = entasis_body_get(&example->world, example->fragments[index].body, &body, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
        const float values[] = {body.pose.position.x, body.pose.position.y, body.pose.position.z,
                                body.pose.orientation.x, body.pose.orientation.y, body.pose.orientation.z, body.pose.orientation.w,
                                body.velocity.linear.x, body.velocity.linear.y, body.velocity.linear.z,
                                body.velocity.angular.x, body.velocity.angular.y, body.velocity.angular.z, body.local_inertia.inverse_mass,
                                body.local_inertia.inverse_inertia_tensor.xx, body.local_inertia.inverse_inertia_tensor.yx,
                                body.local_inertia.inverse_inertia_tensor.yy, body.local_inertia.inverse_inertia_tensor.zx,
                                body.local_inertia.inverse_inertia_tensor.zy, body.local_inertia.inverse_inertia_tensor.zz};
        for (size_t value = 0u; value < sizeof(values) / sizeof(values[0]); ++value)
        {
            if (!isfinite(values[value]))
            {
                return ENTASIS_STATUS_INVALID_DESCRIPTION;
            }
        }
        if (body.local_inertia.inverse_mass <= 0.0f)
        {
            return ENTASIS_STATUS_INVALID_DESCRIPTION;
        }
        mass += 1.0 / (double)body.local_inertia.inverse_mass;
    }
    entasis_world_stats_t stats;
    const entasis_status_t status = entasis_world_stats(&example->world, &stats, &example->diagnostic);
    if (status != ENTASIS_STATUS_OK)
    {
        return status;
    }
    if (stats.active_bodies + stats.sleeping_bodies != 2 || fabs(mass - 8.0) > 0.0001)
    {
        return ENTASIS_STATUS_INVALID_DESCRIPTION;
    }
    printf("DESTRUCTION_SAMPLE fragments=2 steps=%d material_mass=%.6f workers=1 solver=1x4\n", SAMPLE_STEPS, mass);
    return ENTASIS_STATUS_OK;
}

/* stop at a blocked cleanup, retaining its exact owner. Faulted retirement is
   not intact-parent rollback and must never be hidden by destroying the World */
entasis_status_t destruction_sample_destroy(destruction_example_t *example)
{
    entasis_status_t status;
    if (example->activation.opaque != NULL)
    {
        example->operation = "finish or discard retained activation";
        status = example->replacement.batch != 0u
                     ? entasis_fracture_activation_finish(&example->activation, &example->diagnostic)
                     : entasis_fracture_activation_discard(&example->activation, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
        if (example->event.batch != 0u)
        {
            example->operation = "release retained physical event";
            status = entasis_fracture_activation_event_release(&example->activation, example->event.batch, &example->diagnostic);
            if (status != ENTASIS_STATUS_OK)
            {
                return status;
            }
            example->event.batch = 0u;
        }
        if (example->replacement.batch != 0u)
        {
            example->operation = "remove mapped fragments";
            for (int32_t component = 0; component < 2; ++component)
            {
                status = entasis_fracture_activation_remove_body(&example->activation, component, &example->diagnostic);
                if (status != ENTASIS_STATUS_OK)
                {
                    return status;
                }
            }
        }
        example->operation = "destroy empty activation";
        status = entasis_fracture_activation_destroy(&example->activation, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    if (example->job.generation != 0u)
    {
        example->operation = "cancel and release remaining job";
        if (example->completion.job.generation == 0u)
        {
            status = entasis_fracture_job_cancel(&example->worker, example->job, &example->diagnostic);
            if (status != ENTASIS_STATUS_OK)
            {
                return status;
            }
            status = entasis_fracture_collect_next(&example->worker, &example->request.token,
                                                   &example->completion, &example->diagnostic);
            if (status != ENTASIS_STATUS_OK)
            {
                return status;
            }
        }
        status = entasis_fracture_job_release(&example->worker, &example->job, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    if (example->worker.opaque != NULL)
    {
        example->operation = "destroy empty fracture worker";
        status = entasis_fracture_worker_destroy(&example->worker, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    example->operation = "remove original application registrations";
    if (entasis_body_handle_is_valid(example->parent) == ENTASIS_TRUE)
    {
        status = entasis_body_remove(&example->world, example->parent, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
        example->parent = entasis_body_handle_invalid();
    }
    if (entasis_shape_handle_is_valid(example->original_shape) == ENTASIS_TRUE)
    {
        status = entasis_shape_remove(&example->world, example->original_shape, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
        example->original_shape = entasis_shape_handle_invalid();
    }
    if (example->world.opaque != NULL)
    {
        example->operation = "destroy unborrowed World";
        status = entasis_world_destroy(&example->world, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    if (example->pool.opaque != NULL)
    {
        example->operation = "destroy World pool";
        status = entasis_buffer_pool_destroy(&example->pool, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    example->operation = "release any remaining loaded source";
    if (example->asset.generation != 0u)
    {
        status = entasis_destruction_asset_destroy(&example->source, &example->asset, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    if (example->source.opaque != NULL)
    {
        status = entasis_destruction_context_destroy(&example->source, &example->diagnostic);
        if (status != ENTASIS_STATUS_OK)
        {
            return status;
        }
    }
    return ENTASIS_STATUS_OK;
}

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        fputs("usage: entasis_destruction_shared|entasis_destruction_static path.entd\n", stderr);
        return 2;
    }
    destruction_example_t example = {0};
    example.parent = entasis_body_handle_invalid();
    example.original_shape = entasis_shape_handle_invalid();
    entasis_status_t status = destruction_submit_sample(&example, argv[1]);
    if (status == ENTASIS_STATUS_OK)
    {
        status = destruction_activate_sample(&example);
    }
    if (status == ENTASIS_STATUS_OK)
    {
        status = destruction_step_fragments(&example);
    }
    if (status != ENTASIS_STATUS_OK)
    {
        fprintf(stderr, "DESTRUCTION_SAMPLE_FAILED operation=%s status=%u detail=%d\n",
                example.operation, (unsigned)status, (int)example.diagnostic.detail);
    }
    const entasis_status_t cleanup = destruction_sample_destroy(&example);
    if (cleanup != ENTASIS_STATUS_OK)
    {
        fprintf(stderr, "DESTRUCTION_SAMPLE_CLEANUP_BLOCKED operation=%s status=%u detail=%d\n",
                example.operation, (unsigned)cleanup, (int)example.diagnostic.detail);
        return 1;
    }
    if (status != ENTASIS_STATUS_OK)
    {
        return 1;
    }
    puts("DESTRUCTION_SAMPLE_OK");
    return 0;
}
