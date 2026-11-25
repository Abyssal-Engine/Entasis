package convex_shards

import memory "entasis:memory"

import "core:fmt"
import "core:mem"
import "core:testing"
import simulation "entasis:internal/simulation"

@(test)
box_hull_cells_preserve_complete_outputs_and_storage_across_workers :: proc(t: ^testing.T)
{
    pool: memory.Buffer_Pool;
    testing.expect_value(t, memory.buffer_pool_initialize_with_allocator(&pool, context.allocator, 65536), memory.Memory_Status.Ok);
    defer memory.buffer_pool_dispose(&pool);
    prototypes: [2]simulation.Convex_Hull;
    for sides, index in PRIMITIVE_SIDES
    {
        testing.expect_value(t, primitive_prototype_create(&pool, sides, &prototypes[index]), simulation.Physics_Status.Ok);
    }
    defer
    {
        for &hull in prototypes
        {
            testing.expect_value(t, simulation.convex_hull_dispose(&hull, &pool), simulation.Physics_Status.Ok);
        }
    }
    baseline, output: []Primitive_Group_Output;
    allocation_error: mem.Allocator_Error;
    baseline, allocation_error = make([]Primitive_Group_Output, GROUP_COUNT, context.allocator);
    testing.expect_value(t, allocation_error, mem.Allocator_Error.None);
    defer delete(baseline, context.allocator);
    output, allocation_error = make([]Primitive_Group_Output, GROUP_COUNT, context.allocator);
    testing.expect_value(t, allocation_error, mem.Allocator_Error.None);
    defer delete(output, context.allocator);
    worker_counts: [4]int = {1, 2, 4, 8};
    cells: [PRIMITIVE_CELL_COUNT]Primitive_Cell = primitive_cells();
    for cell in cells
    {
        prototype_index: int = 0 if cell.sides == PRIMITIVE_SIDES[0] else 1;
        for workers in worker_counts
        {
            work: Primitive_Work;
            defer primitive_work_dispose(&work);
            status: simulation.Physics_Status = primitive_work_create(&work, &prototypes[prototype_index], cell, workers);
            if status != .Ok
            {
                testing.fail_now(t, fmt.tprintf("cell=%v workers=%d prepare=%v", cell, workers, status));
            }
            before: Primitive_Pool_Observation = primitive_pool_observe(&work);
            dispatcher_before: u64 = work.dispatcher.general_allocator_call_count;
            status = primitive_dispatch(&work, output);
            if status == .Ok
            {
                status = primitive_outputs_validate(&work, output);
            }
            if status != .Ok
            {
                testing.fail_now(t, fmt.tprintf("cell=%v workers=%d complete outputs=%v", cell, workers, status));
            }
            if before != primitive_pool_observe(&work) || dispatcher_before != work.dispatcher.general_allocator_call_count
            {
                testing.fail_now(t, "production add/flush grew preadmitted worker storage");
            }
            if workers == 1
            {
                for result, index in output
                {
                    baseline[index] = result;
                }
            }
            if primitive_outputs_compare(baseline, output) != .Ok
            {
                testing.fail_now(t, fmt.tprintf("cell=%v workers=%d changed complete parent manifolds or order", cell, workers));
            }
        }
    }
}
