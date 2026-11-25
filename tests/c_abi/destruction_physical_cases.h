#ifndef ENTASIS_TEST_DESTRUCTION_PHYSICAL_CASES_H
#define ENTASIS_TEST_DESTRUCTION_PHYSICAL_CASES_H
#include "entasis.h"
#include "destruction_fixture.h"
#include <math.h>

typedef struct destruction_physical_fixture_t
{
    destruction_update_fixture_t logical;
    destruction_allocator_state_t world_allocator;
    entasis_world_t world;
    entasis_buffer_pool_t pool;
    entasis_shape_handle_t box;
    entasis_shape_handle_t compound;
    entasis_body_handle_t parent;
    entasis_destruction_physical_t physical;
} destruction_physical_fixture_t;

entasis_rigid_pose_t destruction_physical_pose(float x, float y, float z)
{
    const entasis_vector3_t position = {x, y, z};
    const entasis_quaternion_t orientation = {0.0f, 0.0f, 0.0f, 1.0f};
    return entasis_pose(position, orientation);
}

int destruction_physical_fixture_init(destruction_physical_fixture_t *f, uint32_t workers)
{
    ENTASIS_TEST_CHECK(destruction_update_fixture_create(&f->logical, 1u, 0u, 4u, 3u) == 0);
    entasis_world_description_t description = entasis_world_description_default();
    const entasis_vector3_t gravity = {0.0f, -10.0f, 0.0f};
    description.gravity = gravity;
    description.threading.worker_count = workers;
    description.capacity.bodies = 2;
    description.capacity.shapes_per_type = 1;
    description.capacity.constraints = 8;
    description.capacity.initial_constraints_per_type_batch = 1;
    /* small pool plus separate 4-KiB body lists exposes failures after an added prefix */
    description.capacity.minimum_constraints_per_body = 1024;
    description.capacity.statics = 1;
    description.capacity.pairs = 32;
    description.capacity.broad_phase_candidates = 32;
    description.capacity.collision_child_pairs = 64;
    description.capacity.pending_pairs_per_worker = 32;
    if (workers == 1u)
    {
        const entasis_destruction_context_description_t tracked = destruction_description(&f->world_allocator);
        description.allocator = tracked.allocator;
    }
    entasis_world_extensions_t extensions = entasis_world_extensions_default();
    extensions.allocation_scope = ENTASIS_ALLOCATION_ALL_OWNED;
    ENTASIS_TEST_CHECK(entasis_buffer_pool_init_extended(&f->pool, 128, 1, &description.allocator,
                                                         ENTASIS_ALLOCATION_ALL_OWNED, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_world_init_with_pool_extended(&f->world, &description, &f->pool, &extensions, NULL) == ENTASIS_STATUS_OK);
    const entasis_box_t box = entasis_box_half_extents(1.0f, 1.0f, 1.0f);
    ENTASIS_TEST_CHECK(entasis_shape_add(&f->world, ENTASIS_SHAPE_TYPE_BOX, &box, &f->box, NULL) == ENTASIS_STATUS_OK);
    entasis_compound_child_t children[2];
    children[0] = entasis_compound_child(f->box, destruction_physical_pose(-1.5f, 0.0f, 0.0f));
    children[1] = entasis_compound_child(f->box, destruction_physical_pose(0.75f, 0.0f, 0.0f));
    ENTASIS_TEST_CHECK(entasis_shape_import_compound(&f->world, children, 2u, &f->compound, NULL) == ENTASIS_STATUS_OK);
    const entasis_vector3_t zero = {0.0f, 0.0f, 0.0f};
    const entasis_body_description_t body = entasis_body_kinematic(f->compound,
                                                                   destruction_physical_pose(1.5f, 10.0f, 0.0f), entasis_velocity(zero, zero), entasis_body_activity(-1.0f, 255u));
    ENTASIS_TEST_CHECK(entasis_body_add(&f->world, &body, &f->parent, NULL) == ENTASIS_STATUS_OK);
    return 0;
}

int destruction_physical_bind(destruction_physical_fixture_t *f, uint64_t detached)
{
    entasis_destruction_physical_description_t description;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_description_init(&description) == ENTASIS_STATUS_OK);
    description.detached_capacity = detached;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_create(&f->logical.workspace, &f->world,
                                                           &description, &f->physical, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_attach(&f->physical, 0, f->parent, NULL) == ENTASIS_STATUS_OK);
    return 0;
}

int destruction_physical_break(destruction_physical_fixture_t *f, uint64_t *batch)
{
    const entasis_destruction_damage_command_t command = {41u, 0, 5.0f};
    entasis_destruction_damage_result_t damage;
    entasis_destruction_connectivity_result_t graph;
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(&f->logical.workspace, &command, 1u, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(&f->logical.workspace, 1u, &damage, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(damage.broken == 1u);
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(&f->logical.workspace, 100u, &graph, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(graph.published == 2u);
    *batch = graph.batch;
    return 0;
}

int destruction_physical_fixture_finish(destruction_physical_fixture_t *f)
{
    if (f->physical.opaque != NULL)
    {
        ENTASIS_TEST_CHECK(entasis_destruction_physical_discard(&f->physical, NULL) == ENTASIS_STATUS_OK);
        for (int32_t component = 0; component < 3; component += 1)
        {
            ENTASIS_TEST_CHECK(entasis_destruction_physical_remove_body(&f->physical, component, NULL) == ENTASIS_STATUS_OK);
        }
        ENTASIS_TEST_CHECK(entasis_destruction_physical_destroy(&f->physical, NULL) == ENTASIS_STATUS_OK);
    }
    else
    {
        ENTASIS_TEST_CHECK(entasis_body_remove(&f->world, f->parent, NULL) == ENTASIS_STATUS_OK);
    }
    entasis_destruction_workspace_counts_t counts;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_get_counts(&f->logical.workspace, &counts, NULL) == ENTASIS_STATUS_OK);
    if (counts.component_events != 0u)
    {
        ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(&f->logical.workspace, counts.batch, NULL) == ENTASIS_STATUS_OK);
    }
    ENTASIS_TEST_CHECK(entasis_shape_remove(&f->world, f->compound, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_shape_remove(&f->world, f->box, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_world_destroy(&f->world, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_buffer_pool_destroy(&f->pool, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(f->world_allocator.live == 0u && f->world_allocator.errors == 0u);
    ENTASIS_TEST_CHECK(destruction_update_fixture_destroy(&f->logical) == 0);
    return 0;
}

int destruction_damage_split_and_event_lifetime(uint32_t workers, uint32_t print_observation)
{
    destruction_physical_fixture_t f = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(destruction_physical_fixture_init(&f, workers) == 0);
    ENTASIS_TEST_CHECK(destruction_physical_bind(&f, 0u) == 0);
    ENTASIS_TEST_CHECK(entasis_world_clear(&f.world, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_world_destroy(&f.world, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_destroy(&f.logical.workspace, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_destroy(&f.physical, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    uint64_t logical_batch = 0u;
    ENTASIS_TEST_CHECK(destruction_physical_break(&f, &logical_batch) == 0);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(&f.logical.workspace, logical_batch, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    uint64_t pieces = 99u;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, logical_batch + 1u, 0,
                                                            ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_NOT_FOUND &&
                       pieces == 99u);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, logical_batch, 0,
                                                            ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_OK &&
                       pieces == 2u);
    // epoch changes after preparation cannot be committed, even if only another step occurs
    ENTASIS_TEST_CHECK(entasis_world_step(&f.world, 1.0f / 60.0f, NULL) == ENTASIS_STATUS_OK);
    entasis_destruction_replacement_result_t result;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_commit(&f.physical,
                                                           ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &result, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(result.batch == 0u && result.added == 0u);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_discard(&f.physical, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, logical_batch, 0,
                                                            ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_commit(&f.physical,
                                                           ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &result, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(result.batch == 1u && result.added == 2u && result.native_status == 0u);
    entasis_body_state_t old_state;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, f.parent, &old_state, NULL) == ENTASIS_STATUS_NOT_FOUND);
    entasis_destruction_replacement_event_t event;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_event_get(&f.physical, &event, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(event.fragment_count == 2u && event.detached_count == 0u && event.logical_batch == logical_batch);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, logical_batch, 0,
                                                            ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    entasis_destruction_fragment_t fragments[2];
    (void)memset(fragments, 0xa5, sizeof(fragments));
    uint8_t before[sizeof(fragments)];
    (void)memcpy(before, fragments, sizeof(before));
    uint64_t required = 0u;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_fragments_copy(&f.physical, event.batch, fragments, 1u,
                                                                   &required, NULL) == ENTASIS_STATUS_CAPACITY_MISSING &&
                       required == 2u);
    ENTASIS_TEST_CHECK(memcmp(fragments, before, sizeof(before)) == 0);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_fragments_copy(&f.physical, event.batch, fragments, 2u,
                                                                   &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fragments[0].component == 0 && fragments[1].component == 2);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(&f.logical.workspace, logical_batch, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_event_release(&f.physical, event.batch + 1u, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_event_release(&f.physical, event.batch, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_event_release(&f.physical, event.batch, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(&f.logical.workspace, logical_batch, NULL) == ENTASIS_STATUS_OK);
    entasis_body_state_t anchored;
    entasis_body_state_t freed;
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[0].body, &anchored, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[1].body, &freed, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fabsf(anchored.pose.position.x) < 1.0e-5f && fabsf(freed.pose.position.x - 2.25f) < 1.0e-5f);
    ENTASIS_TEST_CHECK(anchored.local_inertia.inverse_mass == 0.0f && fabsf(freed.local_inertia.inverse_mass - 0.5f) < 1.0e-5f);
    ENTASIS_TEST_CHECK(freed.velocity.linear.y == 0.0f);
    for (uint32_t step = 0u; step < 120u; step += 1u)
    {
        ENTASIS_TEST_CHECK(entasis_world_step(&f.world, 1.0f / 60.0f, NULL) == ENTASIS_STATUS_OK);
    }
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[0].body, &anchored, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_body_get(&f.world, fragments[1].body, &freed, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(anchored.pose.position.y == 10.0f && freed.pose.position.y < 0.0f);
    if (print_observation != 0u)
    {
        (void)printf("DESTRUCTION_PHYSICAL fragments=2 source=0 components=0,2 masses=0,2 anchored_y=%.3f free_y=%.3f free_vy=%.3f steps=120\n",
                     (double)anchored.pose.position.y, (double)freed.pose.position.y, (double)freed.velocity.linear.y);
    }
    ENTASIS_TEST_CHECK(destruction_physical_fixture_finish(&f) == 0);
    return 0;
}

int destruction_physical_allocation_and_retry(void)
{
    // the stable C header/backing allocations acquire no leases until complete
    for (uint64_t fail = 1u; fail <= 2u; fail += 1u)
    {
        destruction_physical_fixture_t f = DESTRUCTION_ZERO;
        ENTASIS_TEST_CHECK(destruction_physical_fixture_init(&f, 1u) == 0);
        entasis_destruction_physical_description_t description;
        ENTASIS_TEST_CHECK(entasis_destruction_physical_description_init(&description) == ENTASIS_STATUS_OK);
        const uint64_t live = f.logical.allocator.live;
        f.logical.allocator.fail_at = f.logical.allocator.requests + fail;
        ENTASIS_TEST_CHECK(entasis_destruction_physical_create(&f.logical.workspace, &f.world, &description,
                                                               &f.physical, NULL) == ENTASIS_STATUS_CAPACITY_MISSING &&
                           f.physical.opaque == NULL);
        ENTASIS_TEST_CHECK(f.logical.allocator.live == live);
        f.logical.allocator.fail_at = 0u;
        ENTASIS_TEST_CHECK(destruction_physical_fixture_finish(&f) == 0);
    }
    uint64_t prepare_sites = 0u;
    uint64_t commit_sites = 0u;
    uint64_t failed_after_add = 0u;
    for (uint32_t phase = 0u; phase < 2u; phase += 1u)
    {
        uint64_t sites = 0u;
        for (uint64_t fail = 0u; fail <= sites; fail += 1u)
        {
            destruction_physical_fixture_t f = DESTRUCTION_ZERO;
            ENTASIS_TEST_CHECK(destruction_physical_fixture_init(&f, 1u) == 0);
            ENTASIS_TEST_CHECK(destruction_physical_bind(&f, 0u) == 0);
            uint64_t batch = 0u;
            ENTASIS_TEST_CHECK(destruction_physical_break(&f, &batch) == 0);
            uint64_t pieces = 0u;
            if (phase == 1u)
            {
                ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, batch, 0,
                                                                        ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_OK);
            }
            const uint64_t requests = f.world_allocator.requests;
            f.world_allocator.fail_at = fail == 0u ? 0u : requests + fail;
            entasis_destruction_replacement_result_t result = DESTRUCTION_ZERO;
            entasis_status_t status = ENTASIS_STATUS_OK;
            if (phase == 0u)
            {
                status = entasis_destruction_physical_prepare(&f.physical, batch, 0,
                                                              ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL);
            }
            else
            {
                status = entasis_destruction_physical_commit(&f.physical,
                                                             ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &result, NULL);
            }
            if (fail == 0u)
            {
                sites = f.world_allocator.requests - requests;
                ENTASIS_TEST_CHECK(status == ENTASIS_STATUS_OK);
            }
            else
            {
                ENTASIS_TEST_CHECK(status != ENTASIS_STATUS_OK);
                if (result.added != 0u)
                {
                    failed_after_add += 1u;
                }
                entasis_body_state_t source;
                ENTASIS_TEST_CHECK(entasis_body_get(&f.world, f.parent, &source, NULL) == ENTASIS_STATUS_OK);
                ENTASIS_TEST_CHECK(source.pose.position.y == 10.0f);
                entasis_destruction_replacement_event_t output;
                ENTASIS_TEST_CHECK(entasis_destruction_physical_event_get(&f.physical, &output, NULL) == ENTASIS_STATUS_NOT_FOUND);
            }
            f.world_allocator.fail_at = 0u;
            if (phase == 1u && fail == 0u)
            {
                ENTASIS_TEST_CHECK(entasis_destruction_physical_event_release(&f.physical, result.batch, NULL) == ENTASIS_STATUS_OK);
            }
            ENTASIS_TEST_CHECK(entasis_destruction_physical_discard(&f.physical, NULL) == ENTASIS_STATUS_OK);
            if (fail != 0u)
            {
                ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, batch, 0,
                                                                        ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_OK);
                ENTASIS_TEST_CHECK(entasis_destruction_physical_commit(&f.physical,
                                                                       ENTASIS_DESTRUCTION_EXTERNAL_POLICY_REJECT_CONNECTED, &result, NULL) == ENTASIS_STATUS_OK);
                ENTASIS_TEST_CHECK(entasis_destruction_physical_event_release(&f.physical, result.batch, NULL) == ENTASIS_STATUS_OK);
            }
            ENTASIS_TEST_CHECK(destruction_physical_fixture_finish(&f) == 0);
        }
        if (phase == 0u)
        {
            prepare_sites = sites;
        }
        else
        {
            commit_sites = sites;
        }
    }
    ENTASIS_TEST_CHECK(prepare_sites > 0u && commit_sites > 0u && failed_after_add > 0u);
    (void)printf("PHYSICAL_FAILURE_SITES prepare=%llu commit=%llu after_add=%llu\n",
                 (unsigned long long)prepare_sites, (unsigned long long)commit_sites, (unsigned long long)failed_after_add);
    return 0;
}

int destruction_physical_warm_staging_and_limits(void)
{
    destruction_physical_fixture_t f = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(destruction_physical_fixture_init(&f, 1u) == 0);
    entasis_destruction_physical_description_t description;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_description_init(&description) == ENTASIS_STATUS_OK);
    description.storage_byte_limit = 1u;
    const uint64_t before = f.logical.allocator.requests;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_create(&f.logical.workspace, &f.world, &description,
                                                           &f.physical, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    description.storage_byte_limit = UINT64_MAX;
    description.detached_capacity = UINT64_MAX;
    ENTASIS_TEST_CHECK(entasis_destruction_physical_create(&f.logical.workspace, &f.world, &description,
                                                           &f.physical, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(f.logical.allocator.requests == before && f.physical.opaque == NULL);
    ENTASIS_TEST_CHECK(destruction_physical_bind(&f, 0u) == 0);
    uint64_t batch = 0u;
    uint64_t pieces = 0u;
    ENTASIS_TEST_CHECK(destruction_physical_break(&f, &batch) == 0);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, batch, 0,
                                                            ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_physical_discard(&f.physical, NULL) == ENTASIS_STATUS_OK);
    const uint64_t world_requests = f.world_allocator.requests;
    const uint64_t owner_requests = f.logical.allocator.requests;
    f.world_allocator.fail_at = world_requests + 1u;
    f.logical.allocator.fail_at = owner_requests + 1u;
    for (uint32_t iteration = 0u; iteration < 64u; iteration += 1u)
    {
        ENTASIS_TEST_CHECK(entasis_destruction_physical_prepare(&f.physical, batch, 0,
                                                                ENTASIS_DESTRUCTION_ANCHOR_POLICY_FIXED, &pieces, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_physical_discard(&f.physical, NULL) == ENTASIS_STATUS_OK);
    }
    ENTASIS_TEST_CHECK(f.world_allocator.requests == world_requests && f.logical.allocator.requests == owner_requests);
    f.world_allocator.fail_at = 0u;
    f.logical.allocator.fail_at = 0u;
    ENTASIS_TEST_CHECK(destruction_physical_fixture_finish(&f) == 0);
    return 0;
}

int destruction_physical_cases(void)
{
    for (uint32_t workers = 1u; workers <= 4u; workers *= 2u)
    {
        ENTASIS_TEST_CHECK(destruction_damage_split_and_event_lifetime(workers, 0u) == 0);
    }
    ENTASIS_TEST_CHECK(destruction_physical_allocation_and_retry() == 0);
    ENTASIS_TEST_CHECK(destruction_physical_warm_staging_and_limits() == 0);
    return 0;
}
#endif
