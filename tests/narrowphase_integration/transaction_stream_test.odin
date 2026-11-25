package narrowphase_integration_tests

import memory "entasis:memory"
import "core:testing"
import "core:mem"
import sim "entasis:internal/simulation"

transaction_stream_write_reservation :: proc(
	t: ^testing.T, narrow: ^sim.Narrow_Phase,
	reservation: sim.Narrow_Phase_Transaction_Reservation,
	write_count: int, sequence: ^int, expected: ^[128]i32,
	expected_count: ^int,
)
{
	for offset in 0 ..< write_count
	{
		transaction_index, index_status :=
			sim.narrow_phase_transaction_reservation_index(
			reservation, offset,
		);
		if !testing.expect_value(t, index_status, sim.Physics_Status.Ok)
		{
			return;
		}
		if !testing.expect(t, transaction_index >= 0 && transaction_index < int(narrow.transaction_headers.length))
		{
			return;
		}
		pair_a := sim.Collidable_Reference{packed=u32(4096 - sequence^)};
		pair_b := sim.Collidable_Reference{packed=u32(8192 + sequence^)};
		narrow.transaction_headers.memory[transaction_index] = {
			pair={a=pair_a, b=pair_b},
			payload_index=i32(transaction_index),
			kind=.Pending,
		};
		expected[expected_count^] = i32(transaction_index);
		expected_count^ += 1;
		sequence^ += 1;
	}
}

@(test)
worker_local_transaction_streams_preserve_mode_order_and_reuse_overflow_tail :: proc(
	t: ^testing.T,
)
{
	pool: memory.Buffer_Pool;
	test_pool_prepare(t, &pool);
	defer memory.buffer_pool_dispose(&pool);
	callbacks := sim.narrow_phase_default_callbacks();
	description := test_simulation_description(&pool, callbacks);
	description.use_default_narrow = .Present;
	description.allocation_sizes.workers = 3;
	description.allocation_sizes.collision_child_pairs = 3;
	memory_value, allocation_error := mem.alloc(
		size_of(sim.Simulation), align_of(sim.Simulation),
	);
	if !testing.expect(t, allocation_error == nil && memory_value != nil)
	{
		return;
	}
	defer testing.expect_value(t, mem.free(memory_value), mem.Allocator_Error.None);
	simulation_value := (^sim.Simulation)(memory_value);
	simulation_value^ = {};
	create_result := sim.simulation_create(simulation_value, &description);
	if !testing.expect_value(t, create_result.status, sim.Physics_Status.Ok)
	{
		return;
	}
	defer sim.simulation_destroy(simulation_value);
	narrow := &simulation_value.narrow_phase;
	testing.expect_value(
		t, size_of(sim.Narrow_Phase_Fused_Deferred_Record), 8,
	);
	worker_slice_end := narrow.pending_capacity_per_worker;
	testing.expect(t, worker_slice_end < int(narrow.results.length));
	narrow.results.memory[worker_slice_end].state = .Accepted;
	deferred_records := ([^]sim.Narrow_Phase_Fused_Deferred_Record)(
		rawptr(&narrow.results.memory[0])
	);
	for record_index in 0 ..< narrow.pending_capacity_per_worker
	{
		deferred_records[record_index] = {
			pair_slot=i32(record_index), mapping_index=i32(record_index - 1),
		};
	}
	for record_index in 0 ..< narrow.pending_capacity_per_worker
	{
		testing.expect_value(
			t, deferred_records[record_index].pair_slot, i32(record_index),
		);
		testing.expect_value(
			t, deferred_records[record_index].mapping_index, i32(record_index - 1),
		);
	}
	testing.expect_value(
		t, narrow.results.memory[worker_slice_end].state,
		sim.Narrow_Phase_Result_State.Accepted,
	);
	deferred_records[0] = {pair_slot=7, mapping_index=-1};
	testing.expect_value(t, deferred_records[0].pair_slot, i32(7));
	testing.expect_value(t, deferred_records[0].mapping_index, i32(-1));
	pending_prepared_header := sim.Narrow_Phase_Transaction_Header{
		kind=.Pending_Prepared,
	};
	testing.expect_value(t, int(sim.Narrow_Phase_Transaction_Kind.None), 0);
	testing.expect_value(t, int(sim.Narrow_Phase_Transaction_Kind.Pending), 1);
	testing.expect_value(t, int(sim.Narrow_Phase_Transaction_Kind.Update), 2);
	testing.expect_value(t, int(sim.Narrow_Phase_Transaction_Kind.Add), 3);
	testing.expect_value(t, int(sim.Narrow_Phase_Transaction_Kind.Replace), 4);
	testing.expect_value(t, int(sim.Narrow_Phase_Transaction_Kind.Remove), 5);
	testing.expect_value(
		t, int(sim.Narrow_Phase_Transaction_Kind.Pending_Prepared), 6,
	);
	pending_prepared_counts: sim.Narrow_Phase_Preflight_Worker_Counts;
	testing.expect_value(
		t, sim.narrow_phase_count_prepared_transaction(
		&pending_prepared_header, &pending_prepared_counts,
	),
		sim.Physics_Status.Invalid_Argument,
	);
	testing.expect_value(
		t, narrow.transaction_stream_primary_capacity,
		sim.NARROW_PHASE_TRANSACTION_STREAM_MIN_PAGE_CAPACITY,
	);
	testing.expect_value(
		t, sim.narrow_phase_reset_transaction_streams(narrow, 3),
		sim.Physics_Status.Ok,
	);
	expected: [128]i32;
	expected_count := 0;
	sequence := 0;
	reservation_a, status_a := sim.narrow_phase_transaction_stream_reserve(
		narrow, 0, 20,
	);
	testing.expect_value(t, status_a, sim.Physics_Status.Ok);
	transaction_stream_write_reservation(
		t, narrow, reservation_a, 20, &sequence, &expected, &expected_count,
	);
	testing.expect_value(t, narrow.transaction_overflow_page_cursor, i32(1));
	reservation_b, status_b := sim.narrow_phase_transaction_stream_reserve(
		narrow, 0, 5,
	);
	testing.expect_value(t, status_b, sim.Physics_Status.Ok);
	transaction_stream_write_reservation(
		t, narrow, reservation_b, 5, &sequence, &expected, &expected_count,
	);
	testing.expect_value(t, narrow.transaction_overflow_page_cursor, i32(1));
	reservation_c, status_c := sim.narrow_phase_transaction_stream_reserve(
		narrow, 0, 10,
	);
	testing.expect_value(t, status_c, sim.Physics_Status.Ok);
	transaction_stream_write_reservation(
		t, narrow, reservation_c, 10, &sequence, &expected, &expected_count,
	);
	testing.expect_value(t, narrow.transaction_overflow_page_cursor, i32(2));
	reservation_d, status_d := sim.narrow_phase_transaction_stream_reserve(
		narrow, 1, 18,
	);
	testing.expect_value(t, status_d, sim.Physics_Status.Ok);
	transaction_stream_write_reservation(
		t, narrow, reservation_d, 18, &sequence, &expected, &expected_count,
	);
	testing.expect_value(t, narrow.transaction_overflow_page_cursor, i32(3));
	reservation_e, status_e := sim.narrow_phase_transaction_stream_reserve(
		narrow, 2, 7,
	);
	testing.expect_value(t, status_e, sim.Physics_Status.Ok);
	transaction_stream_write_reservation(
		t, narrow, reservation_e, 7, &sequence, &expected, &expected_count,
	);
	transaction_count, order_status := sim.narrow_phase_prepare_transaction_order(
		narrow, 3,
	);
	testing.expect_value(t, order_status, sim.Physics_Status.Ok);
	testing.expect_value(t, transaction_count, expected_count);
	for index in 0 ..< expected_count
	{
		testing.expect_value(
			t, narrow.transaction_order.memory[index], expected[index],
		);
	}
}
