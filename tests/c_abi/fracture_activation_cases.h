#ifndef ENTASIS_TEST_FRACTURE_ACTIVATION_CASES_H
#define ENTASIS_TEST_FRACTURE_ACTIVATION_CASES_H
#include "entasis.h"
#include "destruction_fixture.h"
#include <math.h>

typedef struct fracture_activation_fixture_t
{
    destruction_allocator_state_t allocator;
    entasis_world_t world;
    entasis_buffer_pool_t pool;
    entasis_fracture_worker_t worker;
    entasis_fracture_job_t job;
    entasis_fracture_request_t request;
    entasis_fracture_completion_t ready;
    entasis_shape_handle_t shape;
    entasis_body_handle_t parent;
    entasis_fracture_activation_t activation;
    entasis_destruction_replacement_result_t result;
    uint32_t committed;
} fracture_activation_fixture_t;

int fracture_activation_open(fracture_activation_fixture_t *f, uint32_t workers)
{
    entasis_destruction_context_t source = DESTRUCTION_ZERO;
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_source_open(&source, &asset) == 0);
    entasis_fracture_worker_description_t worker_description;
    ENTASIS_TEST_CHECK(entasis_fracture_worker_description_init(&worker_description) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_create(&worker_description, &f->worker, NULL) == ENTASIS_STATUS_OK);
    f->request = fracture_request(1u);
    f->request.offset = 0.25;
    ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&f->worker, &source, asset, 0u, &f->request, &f->job, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_source_close(&source, &asset) == 0);
    uint32_t operations = 0u;
    ENTASIS_TEST_CHECK(entasis_fracture_job_advance(&f->worker, f->job, 4u, &operations, NULL) == ENTASIS_STATUS_OK && operations == 4u);
    ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&f->worker, &f->request.token, &f->ready, NULL) == ENTASIS_STATUS_OK);
    entasis_world_description_t description = entasis_world_description_default();
    const entasis_vector3_t gravity = {0.0f, -10.0f, 0.0f};
    description.gravity = gravity;
    description.threading.worker_count = workers;
    description.capacity.bodies = 2;
    description.capacity.shapes_per_type = 1;
    description.capacity.statics = 1;
    description.capacity.constraints = 8;
    description.capacity.initial_constraints_per_type_batch = 1;
    description.capacity.minimum_constraints_per_body = 1024;
    description.capacity.pairs = 32;
    description.capacity.broad_phase_candidates = 32;
    description.capacity.collision_child_pairs = 64;
    description.capacity.pending_pairs_per_worker = 32;
    if (workers == 1u)
    {
        const entasis_destruction_context_description_t tracked = destruction_description(&f->allocator);
        description.allocator = tracked.allocator;
    }
    entasis_world_extensions_t extensions = entasis_world_extensions_default();
    extensions.allocation_scope = ENTASIS_ALLOCATION_ALL_OWNED;
    ENTASIS_TEST_CHECK(entasis_buffer_pool_init_extended(&f->pool, 128, 1, &description.allocator, ENTASIS_ALLOCATION_ALL_OWNED, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_world_init_with_pool_extended(&f->world, &description, &f->pool, &extensions, NULL) == ENTASIS_STATUS_OK);
    entasis_body_inertia_t inertia;
    ENTASIS_TEST_CHECK(entasis_fracture_job_import_source(&f->worker, f->job, &f->world, &f->shape, &inertia, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(inertia.inverse_mass == 0.125f);
    const entasis_vector3_t position = {2.0f, 8.0f, -1.0f};
    const entasis_quaternion_t orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    const entasis_vector3_t linear = {1.0f, 0.5f, -0.25f};
    const entasis_vector3_t angular = {0.1f, 0.2f, 0.3f};
    const entasis_body_description_t body = entasis_body_dynamic(f->shape, inertia, entasis_pose(position, orientation),
                                                                 entasis_velocity(linear, angular), entasis_body_activity(-1.0f, 255u));
    ENTASIS_TEST_CHECK(entasis_body_add(&f->world, &body, &f->parent, NULL) == ENTASIS_STATUS_OK);
    return 0;
}

int fracture_activation_bind(fracture_activation_fixture_t *f)
{
    entasis_destruction_physical_description_t description;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_description_init(&description) == ENTASIS_STATUS_OK);
    description.detached_capacity = 4u;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_create(&f->world, &description, &f->activation, NULL) == ENTASIS_STATUS_OK);
    return 0;
}

entasis_status_t fracture_activation_prepare_fixture(fracture_activation_fixture_t *f)
{
    const entasis_material_t material = entasis_material_default();
    return entasis_fracture_activation_prepare(&f->activation, &f->worker, f->job,
                                               &f->request.token, f->parent, &material, NULL, 0, NULL);
}

entasis_status_t fracture_activation_commit_fixture(fracture_activation_fixture_t *f)
{
    const entasis_status_t status = entasis_fracture_activation_commit(&f->activation, &f->request.token,
                                                                       ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &f->result, NULL);
    if (f->result.batch != 0u)
    {
        f->committed = 1u;
    }
    return status;
}

int fracture_activation_close(fracture_activation_fixture_t *f)
{
    f->allocator.fail_at = 0u;
    if (f->activation.opaque != NULL)
    {
        if (f->committed != 0u)
        {
            entasis_fracture_activation_event_t event;
            if (entasis_fracture_activation_event_get(&f->activation, &event, NULL) == ENTASIS_STATUS_OK)
            {
                ENTASIS_TEST_CHECK(entasis_fracture_activation_event_release(&f->activation, event.batch, NULL) == ENTASIS_STATUS_OK);
            }
            ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&f->activation, 0, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&f->activation, 1, NULL) == ENTASIS_STATUS_OK);
        }
        else
        {
            ENTASIS_TEST_CHECK(entasis_fracture_activation_discard(&f->activation, NULL) == ENTASIS_STATUS_OK);
        }
        ENTASIS_TEST_CHECK(entasis_fracture_activation_destroy(&f->activation, NULL) == ENTASIS_STATUS_OK);
    }
    if (f->committed == 0u)
    {
        ENTASIS_TEST_CHECK(entasis_body_remove(&f->world, f->parent, NULL) == ENTASIS_STATUS_OK);
    }
    if (f->worker.opaque != NULL)
    {
        ENTASIS_TEST_CHECK(entasis_fracture_job_release(&f->worker, &f->job, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&f->worker, NULL) == ENTASIS_STATUS_OK);
    }
    ENTASIS_TEST_CHECK(entasis_shape_remove(&f->world, f->shape, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_world_destroy(&f->world, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_buffer_pool_destroy(&f->pool, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(f->allocator.live == 0u && f->allocator.errors == 0u);
    return 0;
}

int fracture_activation_motion_and_event_lifetime(uint32_t workers)
{
    fracture_activation_fixture_t f = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_activation_open(&f, workers) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_bind(&f) == 0);
    ENTASIS_TEST_CHECK(entasis_world_clear(&f.world, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_world_destroy(&f.world, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_job_release(&f.worker, &f.job, NULL) == ENTASIS_STATUS_SHAPE_IN_USE);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&f.worker, NULL) == ENTASIS_STATUS_SHAPE_IN_USE);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_destroy(&f.activation, NULL) != ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_world_step(&f.world, 1.0f / 60.0f, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_commit_fixture(&f) == ENTASIS_STATUS_NOT_FOUND && f.result.batch == 0u);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_discard(&f.activation, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
    entasis_body_state_t parent;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, f.parent, &parent, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_commit_fixture(&f) == ENTASIS_STATUS_OK && f.result.added == 2u && f.result.batch == 1u);
    entasis_body_state_t removed_parent;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, f.parent, &removed_parent, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_discard(&f.activation, NULL) != ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_finish(&f.activation, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_job_release(&f.worker, &f.job, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&f.worker, NULL) == ENTASIS_STATUS_OK);
    entasis_fracture_activation_event_t event;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_get(&f.activation, &event, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(event.batch == 1u && event.sequence == 1u && event.plane_id == 991u && event.fragment_count == 2u);
    ENTASIS_TEST_CHECK(event.parent_token.object == f.request.token.object && event.parent.value == f.parent.value);
    uint64_t required = 0u;
    entasis_destruction_fragment_t fragments[2];
    uint8_t unchanged[sizeof(fragments)];
    memset(fragments, 0xa5, sizeof(fragments));
    memcpy(unchanged, fragments, sizeof(unchanged));
    ENTASIS_TEST_CHECK(entasis_fracture_activation_fragments_copy(&f.activation, 1u, fragments, 1u, &required, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(required == 2u && memcmp(fragments, unchanged, sizeof(unchanged)) == 0);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_fragments_copy(&f.activation, 2u, fragments, 2u, &required, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_fragments_copy(&f.activation, 1u, fragments, 2u, &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_detached_copy(&f.activation, 1u, NULL, 0u, &required, NULL) == ENTASIS_STATUS_OK && required == 0u);
    double total_mass = 0.0;
    double center[3] = {0.0, 0.0, 0.0};
    double momentum[3] = {0.0, 0.0, 0.0};
    for (uint32_t index = 0u; index < 2u; index += 1u)
    {
        entasis_body_state_t body;
        ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[index].body, &body, NULL) == ENTASIS_STATUS_OK);
        const double mass = 1.0 / (double)body.local_inertia.inverse_mass;
        const double position[3] = {body.pose.position.x, body.pose.position.y, body.pose.position.z};
        const double origin[3] = {parent.pose.position.x, parent.pose.position.y, parent.pose.position.z};
        const double omega[3] = {parent.velocity.angular.x, parent.velocity.angular.y, parent.velocity.angular.z};
        const double velocity[3] = {body.velocity.linear.x, body.velocity.linear.y, body.velocity.linear.z};
        const double linear[3] = {parent.velocity.linear.x, parent.velocity.linear.y, parent.velocity.linear.z};
        const double r[3] = {position[0] - origin[0], position[1] - origin[1], position[2] - origin[2]};
        const double cross[3] = {omega[1] * r[2] - omega[2] * r[1], omega[2] * r[0] - omega[0] * r[2], omega[0] * r[1] - omega[1] * r[0]};
        ENTASIS_TEST_CHECK(fabs(mass - (index == 0u ? 3.0 : 5.0)) < 2e-5);
        for (uint32_t axis = 0u; axis < 3u; axis += 1u)
        {
            ENTASIS_TEST_CHECK(fabs(velocity[axis] - (linear[axis] + cross[axis])) < 2e-5);
            center[axis] += position[axis] * mass;
            momentum[axis] += velocity[axis] * mass;
        }
        total_mass += mass;
    }
    ENTASIS_TEST_CHECK(fabs(total_mass - 8.0) < 2e-5);
    ENTASIS_TEST_CHECK(fabs(center[0] / total_mass - parent.pose.position.x) < 2e-5);
    ENTASIS_TEST_CHECK(fabs(center[1] / total_mass - parent.pose.position.y) < 2e-5);
    ENTASIS_TEST_CHECK(fabs(momentum[0] / total_mass - parent.velocity.linear.x) < 2e-5);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&f.activation, 0, NULL) != ENTASIS_STATUS_OK);
    for (uint32_t step = 0u; step < 120u; step += 1u)
    {
        ENTASIS_TEST_CHECK(entasis_world_step(&f.world, 1.0f / 60.0f, NULL) == ENTASIS_STATUS_OK);
    }
    entasis_body_state_t moved;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[0].body, &moved, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(isfinite(moved.pose.position.y) && moved.pose.position.y < parent.pose.position.y - 10.0f);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_release(&f.activation, 2u, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_release(&f.activation, 1u, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_get(&f.activation, &event, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(fracture_activation_close(&f) == 0);
    return 0;
}

int fracture_activation_cancel_and_stale_token(void)
{
    for (uint32_t mode = 0u; mode < 2u; mode += 1u)
    {
        fracture_activation_fixture_t f = DESTRUCTION_ZERO;
        ENTASIS_TEST_CHECK(fracture_activation_open(&f, 1u) == 0);
        ENTASIS_TEST_CHECK(fracture_activation_bind(&f) == 0);
        ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
        if (mode == 0u)
        {
            ENTASIS_TEST_CHECK(entasis_fracture_job_cancel(&f.worker, f.job, NULL) == ENTASIS_STATUS_OK);
        }
        else
        {
            f.request.token.revision += 1u;
        }
        ENTASIS_TEST_CHECK(fracture_activation_commit_fixture(&f) != ENTASIS_STATUS_OK && f.result.batch == 0u);
        entasis_body_state_t parent;
        ENTASIS_TEST_CHECK(entasis_body_get(&f.world, f.parent, &parent, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(fracture_activation_close(&f) == 0);
    }
    return 0;
}

int fracture_activation_cleanup_recycled_body(void)
{
    fracture_activation_fixture_t f = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_activation_open(&f, 1u) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_bind(&f) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_commit_fixture(&f) == ENTASIS_STATUS_OK);
    entasis_destruction_fragment_t fragments[2];
    uint64_t required = 0u;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_fragments_copy(&f.activation, 1u, fragments, 2u, &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_release(&f.activation, 1u, NULL) == ENTASIS_STATUS_OK);
    entasis_body_state_t body;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[0].body, &body, NULL) == ENTASIS_STATUS_OK);
    entasis_body_handle_t reference;
    ENTASIS_TEST_CHECK(entasis_body_add(&f.world, &body, &reference, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&f.activation, 0, NULL) != ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[0].body, &body, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, reference, &body, NULL) == ENTASIS_STATUS_OK);
    body.collidable.shape = f.shape;
    entasis_body_handle_t reused;
    ENTASIS_TEST_CHECK(entasis_body_add(&f.world, &body, &reused, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(reused.value == fragments[0].body.value);
    ENTASIS_TEST_CHECK(entasis_body_remove(&f.world, reference, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&f.activation, 0, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, reused, &body, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_body_remove(&f.world, reused, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_close(&f) == 0);
    return 0;
}

int fracture_activation_allocation_failures(void)
{
    uint64_t observed[3] = {0u, 0u, 0u};
    uint64_t after_add = 0u;
    for (uint32_t phase = 0u; phase < 3u; phase += 1u)
    {
        for (uint64_t failure = 0u; failure <= observed[phase]; failure += 1u)
        {
            fracture_activation_fixture_t f = DESTRUCTION_ZERO;
            ENTASIS_TEST_CHECK(fracture_activation_open(&f, 1u) == 0);
            if (phase > 0u)
            {
                ENTASIS_TEST_CHECK(fracture_activation_bind(&f) == 0);
            }
            if (phase > 1u)
            {
                ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
            }
            const uint64_t before = f.allocator.requests;
            f.allocator.fail_at = before + failure;
            if (failure == 0u)
            {
                f.allocator.fail_at = 0u;
            }
            entasis_status_t status;
            if (phase == 0u)
            {
                entasis_destruction_physical_description_t description;
                (void)entasis_destruction_physical_description_init(&description);
                status = entasis_fracture_activation_create(&f.world, &description, &f.activation, NULL);
            }
            else if (phase == 1u)
            {
                status = fracture_activation_prepare_fixture(&f);
            }
            else
            {
                status = fracture_activation_commit_fixture(&f);
            }
            if (failure == 0u)
            {
                ENTASIS_TEST_CHECK(status == ENTASIS_STATUS_OK);
                observed[phase] = f.allocator.requests - before;
                ENTASIS_TEST_CHECK(observed[phase] < 200u);
            }
            else
            {
                ENTASIS_TEST_CHECK(status != ENTASIS_STATUS_OK);
                ENTASIS_TEST_CHECK(f.result.batch == 0u && f.committed == 0u);
                entasis_body_state_t parent;
                ENTASIS_TEST_CHECK(entasis_body_get(&f.world, f.parent, &parent, NULL) == ENTASIS_STATUS_OK);
                if (f.result.added != 0u)
                {
                    after_add += 1u;
                    f.allocator.fail_at = 0u;
                    entasis_fracture_token_t stale = f.request.token;
                    stale.revision += 1u;
                    entasis_destruction_replacement_result_t rejected = DESTRUCTION_ZERO;
                    ENTASIS_TEST_CHECK(entasis_fracture_activation_commit(&f.activation, &stale,
                                                                          ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &rejected, NULL) == ENTASIS_STATUS_NOT_FOUND);
                    ENTASIS_TEST_CHECK(rejected.batch == 0u && rejected.added == 0u && rejected.cause == ENTASIS_STATUS_OK);
                }
            }
            ENTASIS_TEST_CHECK(fracture_activation_close(&f) == 0);
        }
    }
    printf("FRACTURE_ACTIVATION_FAILURES create=%llu prepare=%llu commit=%llu after_add=%llu\n",
           (unsigned long long)observed[0], (unsigned long long)observed[1],
           (unsigned long long)observed[2], (unsigned long long)after_add);
    ENTASIS_TEST_CHECK(after_add != 0u);
    return 0;
}

int fracture_activation_mapped_recut(void)
{
    fracture_activation_fixture_t f = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_activation_open(&f, 1u) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_bind(&f) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_commit_fixture(&f) == ENTASIS_STATUS_OK);
    entasis_destruction_fragment_t first[2];
    uint64_t required = 0u;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_fragments_copy(&f.activation, 1u, first, 2u, &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_release(&f.activation, 1u, NULL) == ENTASIS_STATUS_OK);
    entasis_body_state_t sibling;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, first[1].body, &sibling, NULL) == ENTASIS_STATUS_OK);
    entasis_fracture_worker_t worker = DESTRUCTION_ZERO;
    entasis_fracture_worker_description_t worker_description;
    (void)entasis_fracture_worker_description_init(&worker_description);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_create(&worker_description, &worker, NULL) == ENTASIS_STATUS_OK);
    entasis_fracture_request_t request = fracture_request(2u);
    const entasis_vector3_t normal = {0.0f, 1.0f, 0.0f};
    request.normal = normal;
    request.mass = f.ready.front_mass;
    request.source_depth = 1u;
    request.token.object = 99u;
    request.token.revision += 1u;
    entasis_fracture_job_t job = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(entasis_fracture_job_submit_half(&worker, &f.worker, f.job, 0u, &request, &job, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_job_release(&f.worker, &f.job, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&f.worker, NULL) == ENTASIS_STATUS_OK);
    uint32_t operations = 0u;
    ENTASIS_TEST_CHECK(entasis_fracture_job_advance(&worker, job, 4u, &operations, NULL) == ENTASIS_STATUS_OK);
    entasis_fracture_completion_t ready;
    ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &ready, NULL) == ENTASIS_STATUS_OK);
    entasis_fracture_activation_t next = DESTRUCTION_ZERO;
    entasis_destruction_physical_description_t description;
    (void)entasis_destruction_physical_description_init(&description);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_create(&f.world, &description, &next, NULL) == ENTASIS_STATUS_OK);
    entasis_body_state_t original;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, first[0].body, &original, NULL) == ENTASIS_STATUS_OK);
    entasis_body_handle_t external;
    ENTASIS_TEST_CHECK(entasis_body_add(&f.world, &original, &external, NULL) == ENTASIS_STATUS_OK);
    const entasis_material_t material = entasis_material_default();
    ENTASIS_TEST_CHECK(entasis_fracture_activation_prepare(&next, &worker, job, &request.token, first[0].body,
                                                           &material, &f.activation, 0, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&f.activation, 1, NULL) != ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_destroy(&f.activation, NULL) != ENTASIS_STATUS_OK);
    entasis_destruction_replacement_result_t result;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_commit(&next, &request.token,
                                                          ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &result, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &job, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&worker, NULL) == ENTASIS_STATUS_OK);
    entasis_body_state_t preserved;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, first[1].body, &preserved, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(preserved.pose.position.x == sibling.pose.position.x && preserved.pose.position.y == sibling.pose.position.y);
    ENTASIS_TEST_CHECK(preserved.velocity.linear.x == sibling.velocity.linear.x && preserved.collidable.shape.packed == sibling.collidable.shape.packed);
    entasis_fracture_activation_event_t event;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_get(&next, &event, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(event.source_depth == 1u && event.parent_token.object == 99u && event.parent.value == first[0].body.value);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_release(&next, event.batch, NULL) != ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_get(&next, &event, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_body_remove(&f.world, external, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_release(&next, event.batch, NULL) == ENTASIS_STATUS_OK);
    for (uint32_t step = 0u; step < 60u; step += 1u)
    {
        ENTASIS_TEST_CHECK(entasis_world_step(&f.world, 1.0f / 60.0f, NULL) == ENTASIS_STATUS_OK);
    }
    ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&next, 0, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_remove_body(&next, 1, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_destroy(&next, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_close(&f) == 0);
    return 0;
}

int fracture_activation_warm_and_admission(void)
{
    fracture_activation_fixture_t f = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_activation_open(&f, 1u) == 0);
    entasis_destruction_physical_description_t description;
    (void)entasis_destruction_physical_description_init(&description);
    description.storage_byte_limit = 1u;
    const uint64_t before = f.allocator.requests;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_create(&f.world, &description, &f.activation, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    description.storage_byte_limit = UINT64_MAX;
    description.detached_capacity = UINT64_MAX;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_create(&f.world, &description, &f.activation, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(f.allocator.requests == before);
    ENTASIS_TEST_CHECK(fracture_activation_bind(&f) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_discard(&f.activation, NULL) == ENTASIS_STATUS_OK);
    const uint64_t warm = f.allocator.requests;
    f.allocator.fail_at = warm + 1u;
    for (uint32_t iteration = 0u; iteration < 64u; iteration += 1u)
    {
        ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_fracture_activation_discard(&f.activation, NULL) == ENTASIS_STATUS_OK);
    }
    ENTASIS_TEST_CHECK(f.allocator.requests == warm);
    f.allocator.fail_at = 0u;
    ENTASIS_TEST_CHECK(fracture_activation_close(&f) == 0);
    return 0;
}

int fracture_activation_external_report(void)
{
    fracture_activation_fixture_t f = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_activation_open(&f, 1u) == 0);
    entasis_one_body_linear_motor_t motor = DESTRUCTION_ZERO;
    motor.target_velocity.x = 1.0f;
    motor.settings.maximum_force = 10.0f;
    motor.settings.damping = 1.0f;
    entasis_constraint_handle_t joint;
    ENTASIS_TEST_CHECK(entasis_constraint_add(&f.world, ENTASIS_CONSTRAINT_TYPE_ONE_BODY_LINEAR_MOTOR,
                                              &f.parent, 1u, &motor, (uint32_t)sizeof(motor), &joint, NULL) == ENTASIS_STATUS_OK);
    entasis_destruction_physical_description_t description;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_description_init(&description) == ENTASIS_STATUS_OK);
    description.detached_capacity = 0u;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_create(&f.world, &description, &f.activation, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_commit_fixture(&f) == ENTASIS_STATUS_INVALID_ARGUMENT && f.result.added == 0u);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_commit(&f.activation, &f.request.token,
                                                          ENTASIS_DESTRUCTION_EXTERNAL_POLICY_DETACH_AND_REPORT, &f.result, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(f.result.batch == 0u && f.result.added == 0u);
    entasis_one_body_linear_motor_t live_motor;
    ENTASIS_TEST_CHECK(entasis_constraint_get(&f.world, joint, ENTASIS_CONSTRAINT_TYPE_ONE_BODY_LINEAR_MOTOR,
                                              &live_motor, (uint32_t)sizeof(live_motor), NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_discard(&f.activation, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_destroy(&f.activation, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_activation_bind(&f) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_prepare_fixture(&f) == ENTASIS_STATUS_OK);
    entasis_fracture_activation_t second = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_create(&f.world, &description, &second, NULL) == ENTASIS_STATUS_OK);
    const entasis_material_t material = entasis_material_default();
    ENTASIS_TEST_CHECK(entasis_fracture_activation_prepare(&second, &f.worker, f.job, &f.request.token,
                                                           f.parent, &material, NULL, 0, NULL) != ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_destroy(&second, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_commit(&f.activation, &f.request.token,
                                                          ENTASIS_DESTRUCTION_EXTERNAL_POLICY_DETACH_AND_REPORT, &f.result, NULL) == ENTASIS_STATUS_OK);
    f.committed = 1u;
    entasis_fracture_activation_event_t event;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_event_get(&f.activation, &event, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(event.detached_count == 1u && event.fragment_count == 2u);
    entasis_constraint_info_t record;
    memset(&record, 0xa5, sizeof(record));
    uint8_t before[sizeof(record)];
    memcpy(before, &record, sizeof(record));
    uint64_t required = 0u;
    ENTASIS_TEST_CHECK(entasis_fracture_activation_detached_copy(&f.activation, event.batch, &record, 0u,
                                                                 &required, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(required == 1u && memcmp(&record, before, sizeof(record)) == 0);
    ENTASIS_TEST_CHECK(entasis_fracture_activation_detached_copy(&f.activation, event.batch, &record, 1u,
                                                                 &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(record.handle.value == joint.value && record.body_count == 1u &&
                       record.bodies[0].value == f.parent.value && record.type_id == ENTASIS_CONSTRAINT_TYPE_ONE_BODY_LINEAR_MOTOR);
    ENTASIS_TEST_CHECK(entasis_constraint_get(&f.world, joint, ENTASIS_CONSTRAINT_TYPE_ONE_BODY_LINEAR_MOTOR,
                                              &live_motor, (uint32_t)sizeof(live_motor), NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(fracture_activation_close(&f) == 0);
    return 0;
}

int fracture_activation_run(void)
{
    ENTASIS_TEST_CHECK(fracture_activation_motion_and_event_lifetime(1u) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_motion_and_event_lifetime(2u) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_motion_and_event_lifetime(4u) == 0);
    ENTASIS_TEST_CHECK(fracture_activation_cancel_and_stale_token() == 0);
    ENTASIS_TEST_CHECK(fracture_activation_cleanup_recycled_body() == 0);
    ENTASIS_TEST_CHECK(fracture_activation_allocation_failures() == 0);
    ENTASIS_TEST_CHECK(fracture_activation_mapped_recut() == 0);
    ENTASIS_TEST_CHECK(fracture_activation_external_report() == 0);
    ENTASIS_TEST_CHECK(fracture_activation_warm_and_admission() == 0);
    puts("FRACTURE_ACTIVATION_OK");
    return 0;
}
#endif
