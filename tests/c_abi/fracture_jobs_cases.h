#ifndef ENTASIS_TEST_FRACTURE_JOBS_CASES_H
#define ENTASIS_TEST_FRACTURE_JOBS_CASES_H
#include "destruction_fixture.h"
#include <math.h>

int fracture_order_and_owned_bytes(void)
{
    entasis_destruction_context_t source = DESTRUCTION_ZERO;
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_source_open(&source, &asset) == 0);
    entasis_fracture_worker_description_t description;
    ENTASIS_TEST_CHECK(entasis_fracture_worker_description_init(&description) == ENTASIS_STATUS_OK);
    description.job_capacity = 2u;
    entasis_fracture_worker_t worker = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(entasis_fracture_worker_create(&description, &worker, NULL) == ENTASIS_STATUS_OK);
    entasis_fracture_request_t request = fracture_request(10u);
    entasis_fracture_job_t jobs[2] = {DESTRUCTION_ZERO, DESTRUCTION_ZERO};
    ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &jobs[0], NULL) == ENTASIS_STATUS_OK);
    entasis_fracture_job_t rejected = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &rejected, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    request.sequence = 11u;
    ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &jobs[1], NULL) == ENTASIS_STATUS_OK);
    entasis_cut_outcome_t outcome = 99u;
    entasis_cooked_cut_rejection_reason_t reason = 77u;
    ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, jobs[1], &outcome, &reason, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(outcome == 99u && reason == 77u);
    request.sequence = 12u;
    ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &rejected, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
    ENTASIS_TEST_CHECK(rejected.generation == 0u);
    ENTASIS_TEST_CHECK(fracture_source_close(&source, &asset) == 0);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&worker, NULL) == ENTASIS_STATUS_SHAPE_IN_USE);
    uint32_t operations = 99u;
    ENTASIS_TEST_CHECK(entasis_fracture_job_advance(&worker, jobs[1], 0u, &operations, NULL) == ENTASIS_STATUS_CAPACITY_MISSING && operations == 0u);
    for (uint32_t i = 0u; i < 4u; ++i)
    {
        const entasis_status_t expected = (entasis_status_t)(i == 3u ? ENTASIS_STATUS_OK : ENTASIS_STATUS_CAPACITY_MISSING);
        ENTASIS_TEST_CHECK(entasis_fracture_job_advance(&worker, jobs[1], 1u, &operations, NULL) == expected && operations == 1u);
    }
    entasis_fracture_completion_t event = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(sizeof(event) == 120u && offsetof(entasis_fracture_completion_t, back_center) == 108u);
    event.sequence = 555u;
    ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &event, NULL) == ENTASIS_STATUS_CAPACITY_MISSING && event.sequence == 555u);
    ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &jobs[1], NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(entasis_fracture_job_cancel(&worker, jobs[0], NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &event, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(event.sequence == 10u && event.state == ENTASIS_FRACTURE_STATE_CANCELLED);
    ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, jobs[0], &outcome, &reason, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(outcome == ENTASIS_CUT_OUTCOME_FAILED && reason == ENTASIS_COOKED_CUT_REJECTION_NONE);
    ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &jobs[0], NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &event, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(event.sequence == 11u && event.state == ENTASIS_FRACTURE_STATE_READY);
    ENTASIS_TEST_CHECK(fabs((double)event.front_mass + (double)event.back_mass - 8.0) < 1e-6);
    ENTASIS_TEST_CHECK(fabs(event.front_volume + event.back_volume - 8.0) < 1e-6);
    ENTASIS_TEST_CHECK(fabs((double)event.front_center.x - 0.5) < 1e-6 && fabs((double)event.back_center.x + 0.5) < 1e-6);
    ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, jobs[1], &outcome, &reason, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(outcome == ENTASIS_CUT_OUTCOME_COMPLETE && reason == ENTASIS_COOKED_CUT_REJECTION_NONE);
    uint8_t encoded[2][2048];
    uint64_t sizes[2] = {0u, 0u};
    for (uint32_t side = 0u; side < 2u; ++side)
    {
        ENTASIS_TEST_CHECK(entasis_fracture_job_encode_half(&worker, jobs[1], side, NULL, 0u, &sizes[side], NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
        ENTASIS_TEST_CHECK(sizes[side] <= sizeof(encoded[side]));
        for (uint64_t capacity = 0u; capacity < sizes[side]; ++capacity)
        {
            uint64_t required = 0u;
            (void)memset(encoded[side], 0xa5, sizeof(encoded[side]));
            ENTASIS_TEST_CHECK(entasis_fracture_job_encode_half(&worker, jobs[1], side, encoded[side], capacity, &required, NULL) == ENTASIS_STATUS_CAPACITY_MISSING);
            ENTASIS_TEST_CHECK(required == sizes[side]);
            for (size_t i = 0u; i < sizeof(encoded[side]); ++i)
            {
                ENTASIS_TEST_CHECK(encoded[side][i] == 0xa5u);
            }
        }
        ENTASIS_TEST_CHECK(entasis_fracture_job_encode_half(&worker, jobs[1], side, encoded[side], sizeof(encoded[side]), &sizes[side], NULL) == ENTASIS_STATUS_OK);
    }
    const entasis_fracture_job_t old = jobs[1];
    ENTASIS_TEST_CHECK(entasis_fracture_job_cancel(&worker, old, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, old, &outcome, &reason, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(outcome == ENTASIS_CUT_OUTCOME_COMPLETE && reason == ENTASIS_COOKED_CUT_REJECTION_NONE);
    ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &jobs[1], NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_job_cancel(&worker, old, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    outcome = 99u;
    reason = 77u;
    ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, old, &outcome, &reason, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
    ENTASIS_TEST_CHECK(outcome == 99u && reason == 77u);
    ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&worker, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, old, &outcome, &reason, NULL) == ENTASIS_STATUS_DISPOSED);
    ENTASIS_TEST_CHECK(outcome == 99u && reason == 77u);
    ENTASIS_TEST_CHECK(memcmp(encoded[0], "ENTHULL", 7u) == 0 && memcmp(encoded[1], "ENTHULL", 7u) == 0);
    (void)printf("FRACTURE_ORDER_OK front=%llu back=%llu volume=%.9f\n", (unsigned long long)sizes[0], (unsigned long long)sizes[1], event.front_volume + event.back_volume);
    return 0;
}

int fracture_numerical_and_unclassified_outcomes(void)
{
    entasis_destruction_context_t source = DESTRUCTION_ZERO;
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_source_open(&source, &asset) == 0);
    entasis_fracture_worker_description_t description;
    ENTASIS_TEST_CHECK(entasis_fracture_worker_description_init(&description) == ENTASIS_STATUS_OK);
    entasis_fracture_worker_t worker = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(entasis_fracture_worker_create(&description, &worker, NULL) == ENTASIS_STATUS_OK);
    const double offsets[] = {1.0 - 1.0 / 256.0 + 1.0 / 16777216.0, 0.0, 3.0, 0.0};
    const float masses[] = {8.0f, 1.0e-40f, 8.0f, 8.0f};
    const entasis_cut_outcome_t expected_outcomes[] = {ENTASIS_CUT_OUTCOME_NUMERICAL_REFUSAL, ENTASIS_CUT_OUTCOME_FAILED, ENTASIS_CUT_OUTCOME_NO_CUT, ENTASIS_CUT_OUTCOME_COMPLETE};
    const entasis_fracture_state_t expected_states[] = {ENTASIS_FRACTURE_STATE_FAILED, ENTASIS_FRACTURE_STATE_FAILED, ENTASIS_FRACTURE_STATE_NO_CUT, ENTASIS_FRACTURE_STATE_READY};
    entasis_fracture_job_t previous = DESTRUCTION_ZERO;
    for (size_t index = 0u; index < sizeof(offsets) / sizeof(offsets[0]); ++index)
    {
        entasis_fracture_request_t request = fracture_request((uint64_t)index + 1u);
        request.offset = offsets[index];
        request.mass = masses[index];
        entasis_fracture_job_t job = DESTRUCTION_ZERO;
        ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &job, NULL) == ENTASIS_STATUS_OK);
        entasis_cut_outcome_t outcome = 99u;
        entasis_cooked_cut_rejection_reason_t reason = 77u;
        if (index > 0u)
        {
            ENTASIS_TEST_CHECK(job.slot == previous.slot && job.generation != previous.generation);
            ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, previous, &outcome, &reason, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
            ENTASIS_TEST_CHECK(outcome == 99u && reason == 77u);
        }
        uint32_t operations;
        const entasis_status_t expected = (entasis_status_t)(index < 2u ? ENTASIS_STATUS_INVALID_DESCRIPTION : ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_fracture_job_advance(&worker, job, 4u, &operations, NULL) == expected);
        entasis_fracture_completion_t event;
        ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &event, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(event.state == expected_states[index] && event.cook_status == (uint32_t)expected);
        ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, job, NULL, &reason, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
        ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, job, &outcome, NULL, NULL) == ENTASIS_STATUS_INVALID_ARGUMENT);
        ENTASIS_TEST_CHECK(outcome == 99u && reason == 77u);
        ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, job, &outcome, &reason, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(outcome == expected_outcomes[index]);
        const entasis_cooked_cut_rejection_reason_t expected_reason = (entasis_cooked_cut_rejection_reason_t)(index == 0u ? ENTASIS_COOKED_CUT_REJECTION_CENTER_NOT_REPRESENTABLE : ENTASIS_COOKED_CUT_REJECTION_NONE);
        ENTASIS_TEST_CHECK(reason == expected_reason);
        previous = job;
        ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &job, NULL) == ENTASIS_STATUS_OK);
    }
    ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&worker, NULL) == ENTASIS_STATUS_OK);
    ENTASIS_TEST_CHECK(fracture_source_close(&source, &asset) == 0);
    return 0;
}

int fracture_failure_sites_and_reuse(void)
{
    entasis_destruction_context_t source = DESTRUCTION_ZERO;
    entasis_destruction_asset_t asset = DESTRUCTION_ZERO;
    ENTASIS_TEST_CHECK(fracture_source_open(&source, &asset) == 0);
    uint64_t initialization_sites = 0u;
    for (uint64_t failure = 0u; failure <= initialization_sites; ++failure)
    {
        destruction_allocator_state_t state = DESTRUCTION_ZERO;
        state.fail_at = failure;
        entasis_fracture_worker_description_t description;
        (void)entasis_fracture_worker_description_init(&description);
        description.allocator = destruction_description(&state).allocator;
        entasis_fracture_worker_t worker = DESTRUCTION_ZERO;
        const entasis_status_t status = entasis_fracture_worker_create(&description, &worker, NULL);
        if (failure == 0u)
        {
            ENTASIS_TEST_CHECK(status == ENTASIS_STATUS_OK);
            initialization_sites = state.requests;
            ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&worker, NULL) == ENTASIS_STATUS_OK);
        }
        else
        {
            ENTASIS_TEST_CHECK(status != ENTASIS_STATUS_OK && worker.opaque == NULL);
        }
        ENTASIS_TEST_CHECK(state.live == 0u && state.bytes == 0u && state.errors == 0u);
    }
    uint64_t cooking_sites = 0u;
    for (uint64_t failure = 0u; failure <= cooking_sites; ++failure)
    {
        destruction_allocator_state_t state = DESTRUCTION_ZERO;
        entasis_fracture_worker_description_t description;
        (void)entasis_fracture_worker_description_init(&description);
        description.allocator = destruction_description(&state).allocator;
        entasis_fracture_worker_t worker = DESTRUCTION_ZERO;
        ENTASIS_TEST_CHECK(entasis_fracture_worker_create(&description, &worker, NULL) == ENTASIS_STATUS_OK);
        const uint64_t start = state.requests;
        state.fail_at = failure == 0u ? 0u : start + failure;
        entasis_fracture_job_t job = DESTRUCTION_ZERO;
        entasis_fracture_request_t request = fracture_request(1u);
        const entasis_status_t submitted = entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &job, NULL);
        uint32_t operations = 0u;
        entasis_status_t advanced = submitted;
        if (submitted == ENTASIS_STATUS_OK)
        {
            advanced = entasis_fracture_job_advance(&worker, job, 4u, &operations, NULL);
            entasis_fracture_completion_t event;
            ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &event, NULL) == ENTASIS_STATUS_OK);
            entasis_cut_outcome_t outcome = 99u;
            entasis_cooked_cut_rejection_reason_t reason = 77u;
            ENTASIS_TEST_CHECK(entasis_fracture_job_get_outcome(&worker, job, &outcome, &reason, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(reason == ENTASIS_COOKED_CUT_REJECTION_NONE);
            if (failure != 0u)
            {
                ENTASIS_TEST_CHECK(event.state == ENTASIS_FRACTURE_STATE_FAILED);
                ENTASIS_TEST_CHECK(event.cook_status == ENTASIS_STATUS_CAPACITY_MISSING && outcome == ENTASIS_CUT_OUTCOME_FAILED);
            }
            else
            {
                ENTASIS_TEST_CHECK(outcome == ENTASIS_CUT_OUTCOME_COMPLETE);
            }
            ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &job, NULL) == ENTASIS_STATUS_OK);
        }
        if (failure == 0u)
        {
            ENTASIS_TEST_CHECK(advanced == ENTASIS_STATUS_OK);
            cooking_sites = state.requests - start;
        }
        else
        {
            ENTASIS_TEST_CHECK(advanced != ENTASIS_STATUS_OK);
        }
        state.fail_at = 0u;
        request.sequence = 2u;
        ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &job, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_fracture_job_advance(&worker, job, 4u, &operations, NULL) == ENTASIS_STATUS_OK);
        entasis_fracture_completion_t event;
        ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &event, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &job, NULL) == ENTASIS_STATUS_OK);
        const uint64_t warm = state.requests;
        state.fail_at = warm + 1u;
        for (uint64_t repeat = 0u; repeat < 8u; ++repeat)
        {
            request.sequence = 3u + repeat;
            ENTASIS_TEST_CHECK(entasis_fracture_job_submit(&worker, &source, asset, 0u, &request, &job, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(entasis_fracture_job_advance(&worker, job, 4u, &operations, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(entasis_fracture_collect_next(&worker, &request.token, &event, NULL) == ENTASIS_STATUS_OK);
            ENTASIS_TEST_CHECK(entasis_fracture_job_release(&worker, &job, NULL) == ENTASIS_STATUS_OK);
        }
        ENTASIS_TEST_CHECK(state.requests == warm);
        ENTASIS_TEST_CHECK(entasis_fracture_worker_destroy(&worker, NULL) == ENTASIS_STATUS_OK);
        ENTASIS_TEST_CHECK(state.live == 0u && state.bytes == 0u && state.errors == 0u);
    }
    ENTASIS_TEST_CHECK(fracture_source_close(&source, &asset) == 0);
    (void)printf("FRACTURE_FAILURE_OK initialization_sites=%llu job_sites=%llu\n", (unsigned long long)initialization_sites, (unsigned long long)cooking_sites);
    return 0;
}

int fracture_jobs_run(void)
{
    ENTASIS_TEST_CHECK(fracture_order_and_owned_bytes() == 0);
    ENTASIS_TEST_CHECK(fracture_numerical_and_unclassified_outcomes() == 0);
    ENTASIS_TEST_CHECK(fracture_failure_sites_and_reuse() == 0);
    (void)puts("FRACTURE_JOBS_OK");
    return 0;
}
#endif
