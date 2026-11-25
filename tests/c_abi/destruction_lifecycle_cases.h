#ifndef ENTASIS_TEST_DESTRUCTION_LIFECYCLE_CASES_H
#define ENTASIS_TEST_DESTRUCTION_LIFECYCLE_CASES_H

#include "destruction_fixture.h"
#include "test_support.h"
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#if defined(_WIN32)
#include <windows.h>
#else
#include <pthread.h>
#endif

int destruction_verify_state(entasis_destruction_context_t *context,
                             entasis_destruction_asset_t asset, entasis_destruction_instance_t instance)
{
    entasis_destruction_asset_counts_t counts;
    entasis_destruction_instance_counts_t state;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_get_counts(context, asset, &counts, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(counts.chunks == 3u && counts.bonds == 1u && counts.shape_slots == 1u && counts.support_chunks == 3u);
    ENTASIS_TEST_CHECK(counts.render_references == 3u && counts.instance_storage_bytes != 0u);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_get_counts(context, instance, &state, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(state.chunks == 3u && state.bonds == 1u && state.components == 2u && state.dirty_components == 0u);
    ENTASIS_TEST_CHECK(state.storage_bytes == counts.instance_storage_bytes);
    entasis_destruction_chunk_t chunks[3];
    entasis_destruction_bond_t bonds[1];
    entasis_destruction_render_reference_t render[3];
    int32_t components[3];
    float health[1];
    uint64_t required = 0u;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_chunks(context, asset, chunks, 3u, &required, NULL) == ENTASIS_STATUS_OK && required == 3u);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_bonds(context, asset, bonds, 1u, &required, NULL) == ENTASIS_STATUS_OK && required == 1u);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_render_references(context, asset, render, 3u, &required, NULL) == ENTASIS_STATUS_OK && required == 3u);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_components(context, instance, components, 3u, &required, NULL) == ENTASIS_STATUS_OK && required == 3u);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_copy_bond_health(context, instance, health, 1u, &required, NULL) == ENTASIS_STATUS_OK && required == 1u);
    ENTASIS_TEST_CHECK(components[0] == 0 && components[1] == 0 && components[2] == 1 && health[0] == 5.0f);
    ENTASIS_TEST_CHECK(chunks[0].mass == 1.0f && chunks[1].mass == 2.0f && chunks[2].mass == 3.0f);
    ENTASIS_TEST_CHECK(chunks[0].anchor == ENTASIS_DESTRUCTION_ANCHOR_WORLD && chunks[0].support == ENTASIS_DESTRUCTION_SUPPORT_CHUNK);
    ENTASIS_TEST_CHECK(chunks[2].local_pose.position.x == 4.5f && chunks[1].parent == -1 && chunks[2].shape_slot == 0);
    ENTASIS_TEST_CHECK(chunks[0].reserved == 0u && chunks[0].local_pose.reserved == 0.0f);
    ENTASIS_TEST_CHECK(bonds[0].a == 0 && bonds[0].b == 1 && bonds[0].area == 4.0f && bonds[0].strength == 5.0f);
    ENTASIS_TEST_CHECK(bonds[0].centroid.x == 1.125f && bonds[0].normal.x == 1.0f);
    ENTASIS_TEST_CHECK(render[0].mesh == 0u && render[1].mesh == UINT64_MAX && render[2].material == 9u);
    return 0;
}

int destruction_lifetimes_and_capacity(void)
{
    destruction_allocator_state_t allocator = DESTRUCTION_ZERO;
    entasis_destruction_context_description_t description = destruction_description(&allocator);
    entasis_destruction_context_t context = DESTRUCTION_ZERO;
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    entasis_destruction_instance_t instance = DESTRUCTION_ZERO;
    entasis_destruction_decode_limits_t limits = destruction_fixture_limits();
    entasis_diagnostic_t diagnostic;
    uint64_t consumed = UINT64_MAX;
    ENTASIS_TEST_CHECK(entasis_destruction_context_create(&description, &context, &diagnostic) == ENTASIS_STATUS_OK);
    uint8_t *bytes = (uint8_t *)malloc(sizeof(destruction_fixture_bytes) + 13u);
    ENTASIS_TEST_CHECK(bytes != NULL);
    (void)memcpy(bytes, destruction_fixture_bytes, sizeof(destruction_fixture_bytes));
    (void)memset(bytes + sizeof(destruction_fixture_bytes), 0xa5, 13u);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 0u, bytes, sizeof(destruction_fixture_bytes) + 13u,
                                                      &limits, &asset, &consumed, &diagnostic) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(consumed == sizeof(destruction_fixture_bytes) && asset.generation == 1u && asset.slot == 0);
    (void)memset(bytes, 0, sizeof(destruction_fixture_bytes) + 13u);
    free(bytes);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&context, 0u, asset, &instance, &diagnostic) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(destruction_verify_state(&context, asset, instance) == 0);
    const entasis_destruction_asset_t saved_asset = asset;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &asset, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_ASSET_IN_USE && asset.generation == saved_asset.generation);
    ENTASIS_TEST_CHECK(entasis_destruction_context_destroy(&context, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_CONTEXT_IN_USE && context.opaque != NULL);
    entasis_destruction_instance_t occupied = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&context, 0u, asset, &occupied, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(occupied.generation == 0u && diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_INSTANCE_SLOT_IN_USE);
    uint64_t required = UINT64_MAX;
    entasis_destruction_chunk_t chunks[3];
    uint8_t reference[sizeof(chunks)];
    (void)memset(chunks, 0xa5, sizeof(chunks));
    (void)memcpy(reference, chunks, sizeof(chunks));
    for (uint64_t capacity = 0u; capacity < 3u; capacity += 1u)
    {
        ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_chunks(&context, asset, chunks, capacity, &required, &diagnostic) == ENTASIS_STATUS_CAPACITY_MISSING);
        ENTASIS_TEST_CHECK(required == 3u && memcmp(reference, chunks, sizeof(chunks)) == 0);
    }
    ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_chunks(&context, asset, NULL, 0u, &required, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(required == 3u);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_chunks(&context, asset, NULL, UINT64_MAX, &required, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_copy_chunks(&context, asset, chunks, 3u, NULL, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    entasis_destruction_asset_t occupied_asset = DESTRUCTION_ZERO;
    consumed = 77u;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 0u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes),
                                                      &limits, &occupied_asset, &consumed, &diagnostic) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(occupied_asset.generation == 0u && consumed == 77u && diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_ASSET_SLOT_IN_USE);
    entasis_destruction_instance_t stale_instance = instance;
    ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &instance, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(instance.generation == 0u);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&context, 0u, asset, &instance, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(instance.generation == stale_instance.generation + 1u);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &stale_instance, &diagnostic) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_INSTANCE_STALE_INSTANCE);
    ENTASIS_TEST_CHECK(destruction_verify_state(&context, asset, instance) == 0);
    const uint64_t requests = allocator.requests;
    for (int repeat = 0; repeat < 64; repeat += 1)
    {
        ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &instance, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&context, 0u, asset, &instance, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(destruction_verify_state(&context, asset, instance) == 0);
    }
    ENTASIS_TEST_CHECK(allocator.requests == requests);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &instance, NULL) == ENTASIS_STATUS_OK);
    entasis_destruction_asset_t stale_asset = asset;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &asset, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 0u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes),
                                                      &limits, &asset, &consumed, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(asset.generation == stale_asset.generation + 1u);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &stale_asset, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &asset, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_context_destroy(&context, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(context.opaque == NULL && allocator.live == 0u && allocator.bytes == 0u && allocator.errors == 0u);
    ENTASIS_TEST_CHECK(entasis_destruction_context_destroy(&context, NULL) == ENTASIS_STATUS_DISPOSED);
    return 0;
}

int destruction_malformed_and_high_slots(void)
{
    entasis_destruction_context_description_t description = destruction_description(NULL);
    entasis_destruction_context_t context = DESTRUCTION_ZERO;
    entasis_destruction_decode_limits_t limits = destruction_fixture_limits();
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    entasis_destruction_instance_t instance = DESTRUCTION_ZERO;
    entasis_diagnostic_t diagnostic;
    uint64_t consumed = 77u;
    description.asset_capacity = UINT64_MAX;
    ENTASIS_TEST_CHECK(entasis_destruction_context_create(&description, &context, NULL) == ENTASIS_STATUS_CAPACITY_MISSING && context.opaque == NULL);
    description.asset_capacity = 65540u;
    description.instance_capacity = 65540u;
    ENTASIS_TEST_CHECK(entasis_destruction_context_create(&description, &context, NULL) == ENTASIS_STATUS_OK);
    for (uint64_t length = 0u; length < sizeof(destruction_fixture_bytes); length += 1u)
    {
        ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, destruction_fixture_bytes, length, &limits,
                                                          &asset, &consumed, NULL) != ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(asset.generation == 0u && consumed == 77u);
    }
    uint8_t bytes[sizeof(destruction_fixture_bytes)];
    (void)memcpy(bytes, destruction_fixture_bytes, sizeof(bytes));
    bytes[0] ^= 1u;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, bytes, sizeof(bytes), &limits, &asset, &consumed, &diagnostic) == ENTASIS_STATUS_INVALID_DESCRIPTION);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_BUNDLE_BAD_MAGIC);
    bytes[0] ^= 1u;
    bytes[8] = 0xff;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, bytes, sizeof(bytes), &limits, &asset, &consumed, &diagnostic) == ENTASIS_STATUS_INVALID_DESCRIPTION);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_BUNDLE_UNSUPPORTED_VERSION);
    limits.work = 1u;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, destruction_fixture_bytes, sizeof(bytes), &limits, &asset, &consumed, &diagnostic) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(diagnostic.detail == ENTASIS_DESTRUCTION_DETAIL_BUNDLE_BUDGET_EXCEEDED);
    limits = destruction_fixture_limits();
    limits.hull_points = UINT64_MAX;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, destruction_fixture_bytes, sizeof(bytes), &limits, &asset, &consumed, &diagnostic) == ENTASIS_STATUS_CAPACITY_MISSING);
    limits = destruction_fixture_limits();
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, destruction_fixture_bytes, UINT64_MAX, &limits, &asset, &consumed, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, NULL, 12u, &limits, &asset, &consumed, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 65539u, destruction_fixture_bytes, sizeof(bytes), &limits, &asset, &consumed, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(asset.slot == 65539);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&context, 65539u, asset, &instance, NULL) == ENTASIS_STATUS_OK && instance.slot == 65539);
    ENTASIS_TEST_CHECK(destruction_verify_state(&context, asset, instance) == 0);
    entasis_destruction_asset_t corrupted = asset;
    corrupted.reserved = 1u;
    ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &corrupted, NULL) == ENTASIS_STATUS_NOT_FOUND);
    ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &instance, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &asset, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_destruction_context_destroy(&context, NULL) == ENTASIS_STATUS_OK);
    return 0;
}

int destruction_allocation_failures(void)
{
    entasis_destruction_decode_limits_t limits = destruction_fixture_limits();
    uint64_t cold_requests = 0u;
    uint64_t second_requests = 0u;
    uint64_t exercised = 0u;
    // first establish the full cold allocation sequence, then fail each request
    for (uint64_t failure = 0u; failure <= cold_requests; failure += 1u)
    {
        destruction_allocator_state_t state = DESTRUCTION_ZERO;
        state.fail_at = failure;
        entasis_destruction_context_description_t description = destruction_description(&state);
        entasis_destruction_context_t context = DESTRUCTION_ZERO;
        entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
        entasis_destruction_instance_t instance = DESTRUCTION_ZERO;
        uint64_t consumed = 77u;
        entasis_status_t status = entasis_destruction_context_create(&description, &context, NULL);
        if (status == ENTASIS_STATUS_OK)
        {
            status = entasis_destruction_asset_load(&context, 0u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes), &limits, &asset, &consumed, NULL);
        }
        if (status == ENTASIS_STATUS_OK)
        {
            status = entasis_destruction_instance_create(&context, 0u, asset, &instance, NULL);
        }
        if (failure == 0u)
        {
            ENTASIS_TEST_CHECK(status == ENTASIS_STATUS_OK);
            cold_requests = state.requests;
        }
        else
        {
            ENTASIS_TEST_CHECK(status != ENTASIS_STATUS_OK && state.requests >= failure);
            exercised += 1u;
        }
        state.fail_at = 0u;
        if (instance.generation != 0u)
        {
            ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &instance, NULL) == ENTASIS_STATUS_OK);
        }
        if (asset.generation != 0u)
        {
            ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &asset, NULL) == ENTASIS_STATUS_OK);
        }
        if (context.opaque != NULL)
        {
            // retry a fresh load into the same live pool after partial failure
            ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 0u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes), &limits, &asset, &consumed, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &asset, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(entasis_destruction_context_destroy(&context, NULL) == ENTASIS_STATUS_OK);
        }
        ENTASIS_TEST_CHECK(state.live == 0u && state.bytes == 0u && state.errors == 0u);
    }
    // preserve an earlier loaded asset and instance throughout failed later loads
    for (uint64_t failure = 0u; failure <= second_requests; failure += 1u)
    {
        destruction_allocator_state_t state = DESTRUCTION_ZERO;
        entasis_destruction_context_description_t description = destruction_description(&state);
        entasis_destruction_context_t context = DESTRUCTION_ZERO;
        entasis_destruction_asset_t first = DESTRUCTION_ZERO;
        entasis_destruction_asset_t second = DESTRUCTION_ZERO;
        entasis_destruction_instance_t instance = DESTRUCTION_ZERO;
        uint64_t consumed = 0u;
        ENTASIS_TEST_CHECK(entasis_destruction_context_create(&description, &context, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 0u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes), &limits, &first, &consumed, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_instance_create(&context, 0u, first, &instance, NULL) == ENTASIS_STATUS_OK);
        const uint64_t start = state.requests;
        state.fail_at = failure == 0u ? 0u : start + failure;
        consumed = 77u;
        entasis_status_t status = entasis_destruction_asset_load(&context, 1u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes), &limits, &second, &consumed, NULL);
        if (failure == 0u)
        {
            ENTASIS_TEST_CHECK(status == ENTASIS_STATUS_OK);
            second_requests = state.requests - start;
        }
        else
        {
            ENTASIS_TEST_CHECK(status != ENTASIS_STATUS_OK && second.generation == 0u && consumed == 77u);
            exercised += 1u;
        }
        state.fail_at = 0u;
        ENTASIS_TEST_CHECK(destruction_verify_state(&context, first, instance) == 0);
        if (second.generation == 0u)
        {
            ENTASIS_TEST_CHECK(entasis_destruction_asset_load(&context, 1u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes), &limits, &second, &consumed, NULL) == ENTASIS_STATUS_OK);
        }
        ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &second, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_instance_destroy(&context, &instance, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_asset_destroy(&context, &first, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_destruction_context_destroy(&context, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(state.live == 0u && state.bytes == 0u && state.errors == 0u);
    }
    (void)printf("DESTRUCTION_C_ALLOCATION_FAILURES cold=%llu later_load=%llu exercised=%llu\n",
                 (unsigned long long)cold_requests, (unsigned long long)second_requests, (unsigned long long)exercised);
    return 0;
}

typedef struct destruction_reader_t
{
    entasis_destruction_context_t *context;
    entasis_destruction_asset_t asset;
    entasis_destruction_instance_t instance;
    int result;
} destruction_reader_t;

#if defined(_WIN32)
DWORD WINAPI destruction_read_thread(LPVOID argument)
#else
void *destruction_read_thread(void *argument)
#endif
{
    destruction_reader_t *reader = (destruction_reader_t *)argument;
    for (int iteration = 0; iteration < 256; iteration += 1)
    {
        if (destruction_verify_state(reader->context, reader->asset, reader->instance) != 0)
        {
            reader->result = 1;
            break;
        }
    }
#if defined(_WIN32)
    return 0u;
#else
    return NULL;
#endif
}

int destruction_parallel_readers(void)
{
    destruction_allocator_state_t state = DESTRUCTION_ZERO;
    entasis_destruction_context_description_t description = destruction_description(&state);
    entasis_destruction_context_t context = DESTRUCTION_ZERO;
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    entasis_destruction_instance_t instance = DESTRUCTION_ZERO;
    entasis_destruction_decode_limits_t limits = destruction_fixture_limits();
    uint64_t consumed = 0u;
    uint64_t requests = 0u;
    int started = 0;
    int result = 0;
    destruction_reader_t readers[4] = DESTRUCTION_ZERO;
#if defined(_WIN32)
    HANDLE threads[4];
#else
    pthread_t threads[4];
#endif
    if (entasis_destruction_context_create(&description, &context, NULL) != ENTASIS_STATUS_OK ||
        entasis_destruction_asset_load(&context, 0u, destruction_fixture_bytes, sizeof(destruction_fixture_bytes),
                                       &limits, &asset, &consumed, NULL) != ENTASIS_STATUS_OK ||
        entasis_destruction_instance_create(&context, 0u, asset, &instance, NULL) != ENTASIS_STATUS_OK)
    {
        result = 1;
        goto cleanup;
    }
    requests = state.requests;
    for (int index = 0; index < 4; index += 1)
    {
        readers[index].context = &context;
        readers[index].asset = asset;
        readers[index].instance = instance;
        readers[index].result = 0;
#if defined(_WIN32)
        threads[index] = CreateThread(NULL, 0u, destruction_read_thread, &readers[index], 0u, NULL);
        if (threads[index] == NULL)
#else
        if (pthread_create(&threads[index], NULL, destruction_read_thread, &readers[index]) != 0)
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
        result |= readers[index].result != 0;
    }
    result |= requests != 0u && state.requests != requests;
    if (instance.generation != 0u)
    {
        result |= entasis_destruction_instance_destroy(&context, &instance, NULL) != ENTASIS_STATUS_OK;
    }
    if (asset.generation != 0u)
    {
        result |= entasis_destruction_asset_destroy(&context, &asset, NULL) != ENTASIS_STATUS_OK;
    }
    if (context.opaque != NULL)
    {
        result |= entasis_destruction_context_destroy(&context, NULL) != ENTASIS_STATUS_OK;
    }
    ENTASIS_TEST_CHECK(state.live == 0u && state.errors == 0u);
    ENTASIS_TEST_CHECK(result == 0);
    return 0;
}

int destruction_lifecycle_run(void)
{
    ENTASIS_TEST_CHECK(destruction_lifetimes_and_capacity() == 0);
    ENTASIS_TEST_CHECK(destruction_malformed_and_high_slots() == 0);
    ENTASIS_TEST_CHECK(destruction_allocation_failures() == 0);
    ENTASIS_TEST_CHECK(destruction_parallel_readers() == 0);
    return 0;
}
#endif
