#ifndef ENTASIS_TEST_DESTRUCTION_UPDATES_CASES_H
#define ENTASIS_TEST_DESTRUCTION_UPDATES_CASES_H

#include "destruction_fixture.h"
#if defined(_WIN32)
#include <windows.h>
#else
#include <pthread.h>
#endif
#include <math.h>

int destruction_update_order_and_event_lifetime(void)
{
    destruction_update_fixture_t fixture = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(destruction_update_fixture_create(&fixture, 2u, 1u, 3u, 2u) == 0);
    entasis_destruction_workspace_t *workspace = &fixture.workspace;
    entasis_diagnostic_t diagnostic;
    const entasis_destruction_damage_command_t commands[3] = {{UINT64_MAX, 0, 1.0f}, {3u, 0, 4.0f}, {3u, 0, 2.0f}};
    entasis_destruction_damage_result_t result = DESTRUCTION_ZERO;
    entasis_destruction_connectivity_result_t graph = DESTRUCTION_ZERO;
    entasis_destruction_workspace_counts_t counts;
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, NULL, 0u, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, 3u, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, 1u, &diagnostic) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_DAMAGE_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_destroy(workspace, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_WORKSPACE_BUSY && workspace->opaque != NULL);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&fixture.context, &fixture.instance, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_INSTANCE_IN_USE);
    graph.batch = 777u;
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(workspace, 100u, &graph, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(graph.batch == 777u && diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_WORKSPACE_BUSY);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(workspace, 0u, &result, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(result.processed == 0u && result.remaining == 3u && result.status == ENTASIS_DESTRUCTION_DAMAGE_WORK_REMAINING);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(workspace, 1u, &result, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(result.processed == 1u && result.broken == 0u && result.remaining == 2u);
    float health[1];
    uint64_t required = 0u;
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_bond_health(&fixture.context, fixture.instance,
                                                                     health, 1u, &required, NULL) == ENTASIS_STATUS_OK &&
                       health[0] == 4.0f);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(workspace, 1u, &result, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(result.processed == 1u && result.broken == 1u && result.remaining == 1u);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(workspace, 1u, &result, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(result.processed == 1u && result.broken == 0u && result.remaining == 0u);
    // nine credits stage the tiny source but cannot publish its full partition
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(workspace, 9u, &graph, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(graph.processed == 0u && graph.published == 0u && graph.batch == 0u && graph.remaining_dirty == 1u);
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(workspace, 10u, &graph, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(graph.processed == 1u && graph.published == 2u && graph.batch == 1u && graph.work == 10u);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_get_counts(workspace, &counts, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(counts.component_events == 2u && counts.event_members == 2u && counts.batch == graph.batch);
    entasis_destruction_component_event_t events[2];
    uint8_t reference[sizeof(events)];
    (void)memset(events, 0xa5, sizeof(events));
    (void)memcpy(reference, events, sizeof(events));
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_copy(workspace, graph.batch, events, 1u, &required, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(required == 2u && memcmp(reference, events, sizeof(events)) == 0);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_copy(workspace, graph.batch, events, 2u, &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(events[0].source == 0 && events[0].component == 0 && events[0].member_start == 0u && events[0].member_count == 1u && events[0].anchor == 1u);
    ENTASIS_TEST_CHECK(events[1].source == 0 && events[1].component == 2 && events[1].member_start == 1u && events[1].member_count == 1u && events[1].anchor == 0u);
    int32_t members[2] = {77, 88};
    ENTASIS_TEST_CHECK(entasis_destruction_component_event_members_copy(workspace, graph.batch, members, 1u, &required, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(required == 2u && members[0] == 77 && members[1] == 88);
    ENTASIS_TEST_CHECK(entasis_destruction_component_event_members_copy(workspace, graph.batch, members, 2u, &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(members[0] == 0 && members[1] == 1);
    // future damage may be queued, but it must not invalidate held members
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, 1u, NULL) == ENTASIS_STATUS_OK);
    result.processed = 991u;
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(workspace, 1u, &result, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(result.processed == 991u && diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_WORKSPACE_BUSY);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(workspace, graph.batch + 1u, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(workspace, graph.batch, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(workspace, graph.batch, NULL) == ENTASIS_STATUS_NOT_FOUND);
    required = 999u;
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_copy(workspace, graph.batch, events, 2u, &required, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(required == 999u);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_discard(workspace, 2u, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_discard(workspace, 1u, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(workspace, 0u, &graph, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(graph.published == 0u && graph.batch == 0u);
    int32_t components[3];
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_components(&fixture.context, fixture.instance,
                                                                    components, 3u, &required, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(components[0] == 0 && components[1] == 2 && components[2] == 1);
    ENTASIS_TEST_CHECK(destruction_update_fixture_destroy(&fixture) == 0);
    return 0;
}

int destruction_update_admission_and_rebind(void)
{
    destruction_update_fixture_t fixture = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(destruction_update_fixture_create(&fixture, 1u, 0u, 2u, 1u) == 0);
    entasis_destruction_workspace_t *workspace = &fixture.workspace;
    entasis_destruction_damage_command_t commands[2] = {{0u, 0, 1.0f}, {0u, 0, 1.0f}};
    const float invalid_amounts[5] = {0.0f, -1.0f, INFINITY, -INFINITY, NAN};
    const uint64_t before = fixture.allocator.requests;
    fixture.allocator.fail_at = before + 1u;
    entasis_destruction_workspace_counts_t counts;
    for (uint32_t i = 0u; i < 5u; i += 1u)
    {
        commands[1].amount = invalid_amounts[i];
        ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, 2u, NULL) == ENTASIS_STATUS_INVALID_DESCRIPTION);
        ENTASIS_TEST_CHECK(entasis_destruction_workspace_get_counts(workspace, &counts, NULL) == ENTASIS_STATUS_OK && counts.queued_commands == 0u);
    }
    commands[1].amount = 1.0f;
    commands[1].bond = 1;
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, 2u, NULL) == ENTASIS_STATUS_INVALID_DESCRIPTION);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, NULL, 1u, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, UINT64_MAX, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    commands[0].amount = 5.0f;
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, 1u, NULL) == ENTASIS_STATUS_OK);
    entasis_destruction_damage_result_t damage;
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(workspace, 1u, &damage, NULL) == ENTASIS_STATUS_OK && damage.broken == 1u);
    entasis_destruction_connectivity_result_t graph;
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(workspace, 100u, &graph, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(graph.status == ENTASIS_DESTRUCTION_CONNECTIVITY_CAPACITY_MISSING && graph.published == 0u && graph.remaining_dirty == 1u);
    ENTASIS_TEST_CHECK(fixture.allocator.requests == before);
    fixture.allocator.fail_at = 0u;
    // empty queue and no retained events may release scratch even while the
    // instance's persistent dirty component awaits larger event capacity
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_destroy(workspace, NULL) == ENTASIS_STATUS_OK);
    entasis_destruction_workspace_description_t description;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_description_init(&description) == ENTASIS_STATUS_OK);
    description.command_capacity = 0u;
    description.change_capacity = 2u;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, workspace, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(workspace, commands, 1u, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(workspace, 10u, &graph, NULL) == ENTASIS_STATUS_OK && graph.published == 2u);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(workspace, graph.batch, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(destruction_update_fixture_destroy(&fixture) == 0);
    return 0;
}

int destruction_update_reservation_failure_and_identity(void)
{
    destruction_update_fixture_t fixture = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(destruction_update_fixture_create(&fixture, 65540u, 65539u, 2u, 2u) == 0);
    entasis_destruction_workspace_counts_t counts;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_get_counts(&fixture.workspace, &counts, NULL) == ENTASIS_STATUS_OK);
    const uint64_t storage_bytes = counts.storage_bytes;
    ENTASIS_TEST_CHECK(storage_bytes < 1024u);
    entasis_destruction_workspace_description_t description;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_description_init(&description) == ENTASIS_STATUS_OK);
    description.command_capacity = 2u;
    description.change_capacity = 2u;
    description.storage_byte_limit = storage_bytes;
    entasis_destruction_workspace_t extra = DESTRUCTION_ZERO;
    entasis_diagnostic_t diagnostic;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &extra, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(extra.opaque == NULL && diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_INSTANCE_IN_USE);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_destroy(&fixture.workspace, NULL) == ENTASIS_STATUS_OK);
    const uint64_t initial_requests = fixture.allocator.requests;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_OK);
    const uint64_t sites = fixture.allocator.requests - initial_requests;
    ENTASIS_TEST_CHECK(sites == 2u);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_destroy(&fixture.workspace, NULL) == ENTASIS_STATUS_OK);
    for (uint64_t site = 1u; site <= sites; site += 1u)
    {
        const uint64_t live = fixture.allocator.live;
        const uint64_t bytes = fixture.allocator.bytes;
        fixture.allocator.fail_at = fixture.allocator.requests + site;
        ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
        ENTASIS_TEST_CHECK(fixture.workspace.opaque == NULL && fixture.allocator.live == live && fixture.allocator.bytes == bytes);
        fixture.allocator.fail_at = 0u;
        ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_workspace_destroy(&fixture.workspace, NULL) == ENTASIS_STATUS_OK);
    }
    const uint64_t requests = fixture.allocator.requests;
    description.storage_byte_limit = storage_bytes - 1u;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(fixture.allocator.requests == requests && fixture.workspace.opaque == NULL);
    description.storage_byte_limit = storage_bytes;
    description.command_capacity = UINT64_MAX;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(fixture.allocator.requests == requests);
    description.command_capacity = 2u;
    description.change_capacity = UINT64_MAX;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    description.change_capacity = 2u;
    entasis_destruction_instance_t stale = fixture.instance;
    ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&fixture.context, &fixture.instance, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&fixture.context, 65539u, fixture.asset, &fixture.instance, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, stale, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&fixture.context, fixture.instance, &description, &fixture.workspace, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(destruction_update_fixture_destroy(&fixture) == 0);
    return 0;
}

typedef struct destruction_update_worker_t
{
    entasis_destruction_workspace_t *workspace;
    uint32_t cycles;
    int result;
} destruction_update_worker_t;

int destruction_update_worker_run(destruction_update_worker_t *worker)
{
    const entasis_destruction_damage_command_t commands[2] = {{1u, 0, 2.0f}, {1u, 0, 3.0f}};
    for (uint32_t cycle = 0u; cycle < worker->cycles; cycle += 1u)
    {
        entasis_destruction_damage_result_t damage;
        entasis_destruction_connectivity_result_t graph;
        ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(worker->workspace, commands, 2u, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(worker->workspace, 1u, &damage, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
        ENTASIS_TEST_CHECK(damage.processed == 1u && damage.remaining == 1u);
        ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(worker->workspace, 1u, &damage, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(damage.broken == (cycle == 0u ? 1u : 0u));
        ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(worker->workspace, 10u, &graph, NULL) == ENTASIS_STATUS_OK);
        if (cycle == 0u)
        {
            entasis_destruction_component_event_t events[2];
            int32_t members[2];
            uint64_t required = 0u;
            ENTASIS_TEST_CHECK(graph.published == 2u && graph.batch == 1u);
            ENTASIS_TEST_CHECK(entasis_destruction_component_events_copy(worker->workspace, graph.batch, events, 2u, &required, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(entasis_destruction_component_event_members_copy(worker->workspace, graph.batch, members, 2u, &required, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(members[0] == 0 && members[1] == 1);
            ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(worker->workspace, graph.batch, NULL) == ENTASIS_STATUS_OK);
        }
        else
        {
            ENTASIS_TEST_CHECK(graph.published == 0u && graph.batch == 0u);
        }
    }
    return 0;
}

#if defined(_WIN32)
DWORD WINAPI destruction_update_thread(void *pointer)
#else
void *destruction_update_thread(void *pointer)
#endif
{
    destruction_update_worker_t *worker = (destruction_update_worker_t *)pointer;
    worker->result = destruction_update_worker_run(worker);
#if defined(_WIN32)
    return 0u;
#else
    return NULL;
#endif
}

int destruction_update_parallel_instances(void)
{
    destruction_update_fixture_t fixture = DESTRUCTION_ZERO;
    entasis_destruction_instance_t instances[3] = DESTRUCTION_ZERO;
    entasis_destruction_workspace_t workspaces[3] = DESTRUCTION_ZERO;
    entasis_destruction_workspace_description_t description;
    destruction_update_worker_t workers[4] = {{&fixture.workspace, 256u, 1}, {&workspaces[0], 256u, 1}, {&workspaces[1], 256u, 1}, {&workspaces[2], 256u, 1}};
    uint64_t requests = 0u;
    int started = 0;
    int result = 0;
#if defined(_WIN32)
    HANDLE threads[4];
#else
    pthread_t threads[4];
#endif
    if (destruction_update_fixture_create(&fixture, 4u, 0u, 3u, 2u) != 0 ||
        entasis_destruction_workspace_description_init(&description) != ENTASIS_STATUS_OK)
    {
        result = 1;
        goto cleanup;
    }
    description.command_capacity = 3u;
    description.change_capacity = 2u;
    for (uint64_t index = 0u; index < 3u; index += 1u)
    {
        if (entasis_destruction_instance_create(&fixture.context, index + 1u, fixture.asset, &instances[index], NULL) != ENTASIS_STATUS_OK ||
            entasis_destruction_workspace_create(&fixture.context, instances[index], &description, &workspaces[index], NULL) != ENTASIS_STATUS_OK)
        {
            result = 1;
            goto cleanup;
        }
    }
    requests = fixture.allocator.requests;
    fixture.allocator.fail_at = requests + 1u;
    for (int index = 0; index < 4; index += 1)
    {
#if defined(_WIN32)
        threads[index] = CreateThread(NULL, 0u, destruction_update_thread, &workers[index], 0u, NULL);
        if (threads[index] == NULL)
#else
        if (pthread_create(&threads[index], NULL, destruction_update_thread, &workers[index]) != 0)
#endif
        {
            result = 1;
            break;
        }
        started += 1;
    }
cleanup:
    for (int index = 0; index < started; index += 1)
    {
#if defined(_WIN32)
        result |= WaitForSingleObject(threads[index], INFINITE) != WAIT_OBJECT_0;
        result |= CloseHandle(threads[index]) == 0;
#else
        result |= pthread_join(threads[index], NULL) != 0;
#endif
    }
    for (int index = 0; index < started; index += 1)
    {
        result |= workers[index].result != 0;
    }
    result |= requests != 0u && fixture.allocator.requests != requests;
    fixture.allocator.fail_at = 0u;
    for (int index = 0; index < 3; index += 1)
    {
        if (workspaces[index].opaque != NULL)
        {
            entasis_destruction_workspace_counts_t counts = DESTRUCTION_ZERO;
            result |= entasis_destruction_workspace_get_counts(&workspaces[index], &counts, NULL) != ENTASIS_STATUS_OK;
            result |= counts.component_events != 0u || counts.queued_commands != 0u;
            if (counts.component_events != 0u)
            {
                result |= entasis_destruction_component_events_release(&workspaces[index], counts.batch, NULL) != ENTASIS_STATUS_OK;
            }
            if (counts.queued_commands != 0u)
            {
                result |= entasis_destruction_damage_discard(&workspaces[index], counts.queued_commands, NULL) != ENTASIS_STATUS_OK;
            }
            result |= entasis_destruction_workspace_destroy(&workspaces[index], NULL) != ENTASIS_STATUS_OK;
        }
        if (instances[index].generation != 0u)
        {
            result |= entasis_destruction_instance_destroy(&fixture.context, &instances[index], NULL) != ENTASIS_STATUS_OK;
        }
    }
    result |= destruction_update_fixture_destroy(&fixture) != 0;
    ENTASIS_TEST_CHECK(result == 0);
    return 0;
}

int destruction_updates_run(void)
{
    ENTASIS_TEST_CHECK(destruction_update_order_and_event_lifetime() == 0);
    ENTASIS_TEST_CHECK(destruction_update_admission_and_rebind() == 0);
    ENTASIS_TEST_CHECK(destruction_update_reservation_failure_and_identity() == 0);
    ENTASIS_TEST_CHECK(destruction_update_parallel_instances() == 0);
    return 0;
}
#endif
