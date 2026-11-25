#include "destruction_physical_cases.h"
#include "test_support.h"
#include <stdio.h>
#include <string.h>

int main(void)
{
    entasis_destruction_context_description_t description;
    entasis_destruction_context_t context = DESTRUCTION_ZERO;
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    entasis_destruction_instance_t instance = DESTRUCTION_ZERO;
    entasis_destruction_decode_limits_t limits = destruction_fixture_limits();
    entasis_destruction_asset_counts_t counts;
    entasis_destruction_instance_counts_t state;
    entasis_destruction_chunk_t chunks[3];
    int32_t components[3];
    float health[1];
    uint64_t count = 0u;
    ENTASIS_TEST_CHECK(entasis_destruction_context_description_init(&description) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_context_create(&description, &context, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 0u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes), &limits, &asset, &count, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&context, 0u, asset, &instance, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_get_counts(&context, asset, &counts, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_get_counts(&context, instance, &state, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_chunks(&context, asset, chunks, 3u, &count, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_bond_health(&context, instance, health, 1u, &count, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_components(&context, instance, components, 3u, &count, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(ENTASIS_TEST_PREPARE_STDOUT() == 0);
    (void)printf("DESTRUCTION_SEMANTIC chunks=%llu bonds=%llu slots=%llu supports=%llu components=%llu dirty=%llu health=%.0f membership=%d,%d,%d masses=%.0f,%.0f,%.0f anchor=%d\n",
                 (unsigned long long)counts.chunks, (unsigned long long)counts.bonds, (unsigned long long)counts.shape_slots,
                 (unsigned long long)counts.support_chunks, (unsigned long long)state.components, (unsigned long long)state.dirty_components,
                 (double)health[0], components[0], components[1], components[2],
                 (double)chunks[0].mass, (double)chunks[1].mass, (double)chunks[2].mass, (int)chunks[0].anchor);
    entasis_destruction_workspace_t workspace = DESTRUCTION_ZERO;
    entasis_destruction_workspace_description_t work;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_description_init(&work) == ENTASIS_STATUS_OK);
    work.command_capacity = 2u;
    work.change_capacity = 2u;
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_create(&context, instance, &work, &workspace, NULL) == ENTASIS_STATUS_OK);
    const entasis_destruction_damage_command_t commands[2] = {{9u, 0, 2.0f}, {9u, 0, 3.0f}};
    entasis_destruction_damage_result_t damage;
    entasis_destruction_connectivity_result_t graph;
    ENTASIS_TEST_CHECK(entasis_destruction_damage_enqueue(&workspace, commands, 2u, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(&workspace, 1u, &damage, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(entasis_destruction_damage_apply(&workspace, 1u, &damage, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_connectivity_update(&workspace, 10u, &graph, NULL) == ENTASIS_STATUS_OK);
    entasis_destruction_component_event_t events[2];
    int32_t members[2];
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_copy(&workspace, graph.batch, events, 2u, &count, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_component_event_members_copy(&workspace, graph.batch, members, 2u, &count, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_get_counts(&context, instance, &state, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_bond_health(&context, instance, health, 1u, &count, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_components(&context, instance, components, 3u, &count, NULL) == ENTASIS_STATUS_OK);
    (void)printf("DESTRUCTION_UPDATES components=%llu dirty=%llu health=%.0f membership=%d,%d,%d broken=%llu processed=%llu published=%llu work=%llu events=%d:%d:%llu:%llu:%u,%d:%d:%llu:%llu:%u members=%d,%d\n",
                 (unsigned long long)state.components, (unsigned long long)state.dirty_components, (double)health[0],
                 components[0], components[1], components[2], (unsigned long long)damage.broken,
                 (unsigned long long)graph.processed, (unsigned long long)graph.published, (unsigned long long)graph.work,
                 events[0].source, events[0].component, (unsigned long long)events[0].member_start, (unsigned long long)events[0].member_count, events[0].anchor,
                 events[1].source, events[1].component, (unsigned long long)events[1].member_start, (unsigned long long)events[1].member_count, events[1].anchor,
                 members[0], members[1]);
    ENTASIS_TEST_CHECK(entasis_destruction_component_events_release(&workspace, graph.batch, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_workspace_destroy(&workspace, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &instance, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &asset, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_context_destroy(&context, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(destruction_damage_split_and_event_lifetime(1u, 1u) == 0);
    return 0;
}
