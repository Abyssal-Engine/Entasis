package simulation

import collections "entasis:collections"
import math "entasis:math"
import memory "entasis:memory"
import wide "entasis:internal/wide"

NARROW_PHASE_REGION_OPERATION :: i32(-2);
NARROW_PHASE_REGION_PAIR_ADD :: i32(-3);

Narrow_Phase_Region_Staging :: struct
{
	order_count, next_transaction, next_remove: int,
}

Narrow_Phase_Region_Retirement :: struct
{
	pair:        Collidable_Pair,
	retain_root: Reference_State,
}

Contact_Region_Impulses :: [MAXIMUM_MANIFOLD_CONTACT_COUNT * 3 + 1]f32;
CONTACT_REGION_IMPULSES_OFFSET :: CONSTRAINT_DESCRIPTION_STORAGE_BYTES - size_of(Contact_Region_Impulses);
#assert(CONTACT_REGION_IMPULSES_OFFSET >= size_of(Contact_4_Nonconvex));
#assert((offset_of(Narrow_Phase_Contact_Transaction, description) + CONTACT_REGION_IMPULSES_OFFSET) % align_of(Contact_Region_Impulses) == 0);

narrow_phase_region_claims_pair :: #force_inline proc "contextless" (header: ^Narrow_Phase_Transaction_Header) -> bool
{
	return header.pair_mapping_index >= -1 || header.pair_mapping_index == NARROW_PHASE_REGION_PAIR_ADD;
}

narrow_phase_has_region_preparation :: #force_inline proc "contextless" (ordered: []i32, mapping_index: i32) -> bool
{
	start, end := 0, len(ordered);
	for start < end
	{
		middle := start + (end - start) / 2;
		if ordered[middle] == mapping_index
		{
			return true;
		}
		if ordered[middle] < mapping_index
		{
			start = middle + 1;
		}
		else
		{
			end = middle;
		}
	}
	return false;
}

narrow_phase_record_region_preparation :: proc "contextless" (narrow: ^Narrow_Phase, mapping_index: int)
{
	narrow.region_prepared_mapping.memory[narrow.region_prepared_mapping_count] = i32(mapping_index);
	narrow.region_prepared_mapping_count += 1;
}

narrow_phase_order_region_preparation :: proc (narrow: ^Narrow_Phase)
{
	if narrow.region_prepared_mapping_count > 1
	{
		_ = collections.quick_sort_keys(narrow.region_prepared_mapping.memory, 0,
			narrow.region_prepared_mapping_count - 1, collections.primitive_i32_comparer());
	}
}

contact_region_matching_point :: proc "contextless" (
	current, previous: []Contact_Region_Point_Key, index: int,
) -> int
{
	key := &current[index];
	if key.ambiguous == .Present
	{
		return -1;
	}
	match := -1;
	for &old, old_index in previous
	{
		if old == key^
		{
			if match >= 0
			{
				return -1;
			}
			match = old_index;
		}
	}
	if match >= 0
	{
		for &other, other_index in current
		{
			if other_index != index && other == key^
			{
				return -1;
			}
		}
	}
	return match;
}

narrow_phase_region_warm_start :: proc "contextless" (
	old: ^Cached_Contact_Region, view: ^Contact_Constraint_Data_View,
	current: ^Contact_Region_Manifold, friction: f32,
) -> Contact_Region_Impulses
{
	old_count := int(view.contact_count);
	count := int(current.manifold.count);
	old_tokens, new_tokens: [MAXIMUM_MANIFOLD_CONTACT_COUNT]i32;
	old_normal_impulses: [MAXIMUM_MANIFOLD_CONTACT_COUNT]f32;
	for index in 0 ..< old_count
	{
		old_tokens[index] = i32(index);
		old_normal_impulses[index] = view.impulses[2 + index * 3];
	}
	for index in 0 ..< count
	{
		match := contact_region_matching_point(current.provenance.points[:count], old.provenance.points[:old_count], index);
		new_tokens[index] = i32(match) if match >= 0 else i32(old_count + index);
	}
	normal_impulses := contact_constraint_redistribute_impulses(new_tokens, old_tokens, old_normal_impulses, count, old_count);
	result: Contact_Region_Impulses;
	for index in 0 ..< count
	{
		result[index * 3 + 2] = normal_impulses[index];
		match := int(new_tokens[index]);
		if match >= old_count
		{
			continue;
		}
		previous_normal: math.Vector3;
		if view.kind == .Convex
		{
			fields := ([^]math.Vector3)(&view.prestep[size_of(Constraint_Contact_Data)]);
			previous_normal = fields[view.body_count - 1];
		}
		else
		{
			offset := size_of(Nonconvex_One_Body_Properties);
			if view.body_count == 2
			{
				offset = size_of(Nonconvex_Two_Body_Properties);
			}
			previous_normal = ([^]Nonconvex_Constraint_Contact_Data)(&view.prestep[offset])[match].normal;
		}
		old_x, old_y := collision_build_orthonormal_basis(previous_normal);
		world_tangent := math.vector3_add(math.vector3_scale(old_x, view.impulses[match * 3]),
			math.vector3_scale(old_y, view.impulses[match * 3 + 1]));
		normal := current.manifold.contacts[index].normal;
		basis_x, basis_y := collision_build_orthonormal_basis(normal);
		tangent := math.Vector2{math.vector3_dot(basis_x, world_tangent), math.vector3_dot(basis_y, world_tangent)};
		length := math.vector2_length(tangent);
		limit := friction * normal_impulses[index];
		if length > limit && length > 0
		{
			tangent = math.vector2_scale(tangent, limit / length);
		}
		result[index * 3], result[index * 3 + 1] = tangent.x, tangent.y;
		if count == 1 && old_count == 1
		{
			result[3] = view.impulses[3] * math.vector3_dot(previous_normal, normal);
		}
	}
	return result;
}

narrow_phase_scatter_region_impulses :: proc "contextless" (
	type_batch: ^Type_Batch, record_index: int, transaction: ^Narrow_Phase_Contact_Transaction,
)
{
	lane := record_index % wide.PRODUCTION_LANE_COUNT;
	impulses := ([^]f32)(type_batch_impulse_bundle(type_batch, record_index));
	warm := (^Contact_Region_Impulses)(&transaction.description[CONTACT_REGION_IMPULSES_OFFSET]);
	count := int(transaction.accessor.contact_count);
	field_count := 4 if count == 1 else 3 * count;
	for field in 0 ..< field_count
	{
		impulses[field * wide.PRODUCTION_LANE_COUNT + lane] = warm[field];
	}
}

narrow_phase_scatter_transaction_impulses :: #force_inline proc "contextless" (
	header: ^Narrow_Phase_Transaction_Header, transaction: ^Narrow_Phase_Contact_Transaction,
	type_batch: ^Type_Batch, record_index: int,
)
{
	if header.pair_mapping_index < -1
	{
		narrow_phase_scatter_region_impulses(type_batch, record_index, transaction);
		return;
	}
	contact_constraint_scatter_impulses_trusted(type_batch, transaction.accessor, record_index,
		transaction.feature_ids, transaction.old_cache.feature_ids, transaction.old_impulses,
		int(transaction.old_contact_count));
}

narrow_phase_prepare_region_constraint :: proc "contextless" (
	narrow: ^Narrow_Phase, root: ^Narrow_Phase_Region_Input, current: ^Contact_Region_Manifold,
	old: ^Cached_Contact_Region, index: int, claim_root: Reference_State,
) -> Physics_Status
{
	header := &narrow.transaction_headers.memory[index];
	transaction := &narrow.contact_transactions.memory[index];
	result := Narrow_Phase_Pair_Result{
		state=.Accepted, material=root.material,
		manifold={kind=.Nonconvex, nonconvex=current.manifold},
	};
	prepared, status := narrow_phase_build_pair_description(narrow, root.pair, &result, &transaction.description[0]);
	if status != .Ok
	{
		return status;
	}
	header^ = {pair=root.pair, payload_index=i32(index), pair_mapping_index=NARROW_PHASE_REGION_OPERATION,
		type_id=i16(prepared.type_id), body_count=u8(prepared.body_count), kind=.Add};
	transaction.body_handles = prepared.body_handles;
	transaction.old_cache = {};
	transaction.feature_ids = prepared.feature_ids;
	transaction.accessor = prepared.accessor;
	transaction.prepared.add.solver_add.type_record = prepared.type_record;
	current.transaction_index = index;
	warm := (^Contact_Region_Impulses)(&transaction.description[CONTACT_REGION_IMPULSES_OFFSET]);
	warm^ = {};
	if old == nil
	{
		if claim_root == .Present
		{
			header.pair_mapping_index = NARROW_PHASE_REGION_PAIR_ADD;
			root.root_claim_index = index;
		}
		return .Ok;
	}
	location, location_status := solver_resolve(narrow.solver, old.cache.constraint_handle);
	if location_status != .Ok
	{
		return location_status;
	}
	view: Contact_Constraint_Data_View;
	status = contact_constraint_extract_active_data(narrow.solver, &narrow.accessors, old.cache.constraint_handle, &view);
	if status != .Ok
	{
		return status;
	}
	warm^ = narrow_phase_region_warm_start(old, &view, current, root.material.friction_coefficient);
	transaction.old_cache = old.cache;
	if location.type_id == prepared.type_id
	{
		batch := &narrow.solver.active_set.batches.memory[location.batch_index];
		type_batch := &batch.type_batches.memory[batch.type_id_to_batch_index[location.type_id]];
		transaction.prepared.update = {prepared.type_record, type_batch, location.batch_index, location.index_in_type_batch};
		header.kind = .Update;
	}
	else
	{
		transaction.prepared.replace.solver_add.type_record = prepared.type_record;
		header.kind = .Replace;
	}
	return .Ok;
}

narrow_phase_append_region_operation :: proc "contextless" (
	narrow: ^Narrow_Phase, staging: ^Narrow_Phase_Region_Staging,
) -> int
{
	index := staging.next_transaction;
	staging.next_transaction += 1;
	narrow.transaction_order.memory[staging.order_count] = i32(index);
	staging.order_count += 1;
	return index;
}

narrow_phase_prepare_region_removal :: proc "contextless" (
	narrow: ^Narrow_Phase, staging: ^Narrow_Phase_Region_Staging,
	pair: Collidable_Pair, handle: Constraint_Handle,
) -> Physics_Status
{
	payload := staging.next_remove;
	txn := &narrow.remove_transactions.memory[payload];
	txn.constraint_handle = handle;
	status := narrow_phase_prepare_remove_transaction(narrow, handle, &txn.solver_remove);
	if status != .Ok
	{
		return status;
	}
	staging.next_remove += 1;
	index := narrow_phase_append_region_operation(narrow, staging);
	narrow.transaction_headers.memory[index] = {pair=pair, payload_index=i32(payload),
		pair_mapping_index=NARROW_PHASE_REGION_OPERATION, kind=.Remove};
	return .Ok;
}

narrow_phase_prepare_region_root :: proc (
	narrow: ^Narrow_Phase, input: ^Narrow_Phase_Region_Input, staging: ^Narrow_Phase_Region_Staging,
) -> Physics_Status
{
	cache := &narrow.pair_cache;
	mapping := pair_cache_index_of(cache, input.pair);
	previous := pair_cache_region_supplement(cache, input.pair);
	old_primary: Cached_Contact_Region;
	old_primary_pending := Reference_State.Missing;
	old_extras: []Cached_Contact_Region;
	anchor_region := input.representative;
	if previous != nil
	{
		if mapping < 0
		{
			return .Not_Found;
		}
		old_primary = {previous.primary, cache.mapping.values.memory[mapping]};
		old_primary_pending = .Present;
		old_extras = previous.extra.memory[:previous.extra_count];
		input.extra = previous.extra;
		input.representative = -1;
		anchor_region = 0;
	}
	if int(input.extra.length) < input.count - 1
	{
		span, status := memory.buffer_pool_take_at_least(narrow.pool, Cached_Contact_Region, input.count - 1);
		if status != .Ok
		{
			return physics_memory_status(status);
		}
		input.extra = span;
		input.new_extra = .Present;
	}
	// the primary participates in the same merge as the ordered supplemental span
	current_index, old_index: int;
	for current_index < input.count || old_primary_pending == .Present || old_index < len(old_extras)
	{
		old: ^Cached_Contact_Region;
		if old_index < len(old_extras)
		{
			old = &old_extras[old_index];
		}
		if old_primary_pending == .Present && (old == nil || collision_region_key_compare(old_primary.provenance.key, old.provenance.key) < 0)
		{
			old = &old_primary;
		}
		current: ^Contact_Region_Manifold;
		if current_index < input.count
		{
			current = &input.regions.memory[current_index];
		}
		order := -1;
		if current == nil
		{
			order = 1;
		}
		else if old != nil
		{
			order = collision_region_key_compare(current.provenance.key, old.provenance.key);
		}
		if order <= 0
		{
			index := input.transaction_index;
			if current_index != anchor_region
			{
				index = narrow_phase_append_region_operation(narrow, staging);
			}
			claim: Reference_State = .Present if current_index == anchor_region && mapping < 0 else .Missing;
			status := narrow_phase_prepare_region_constraint(narrow, input, current, old if order == 0 else nil, index, claim);
			if status != .Ok
			{
				return status;
			}
			if order == 0 && (input.representative < 0 || old == &old_primary)
			{
				input.representative = current_index;
			}
			current_index += 1;
		}
		if order > 0
		{
			status := narrow_phase_prepare_region_removal(narrow, staging, input.pair, old.cache.constraint_handle);
			if status != .Ok
			{
				return status;
			}
		}
		if order >= 0
		{
			if old == &old_primary
			{
				old_primary_pending = .Missing;
			}
			else
			{
				old_index += 1;
			}
		}
	}
	if input.representative < 0
	{
		input.representative = 0;
	}
	if mapping >= 0
	{
		if previous == nil
		{
			handle := cache.mapping.values.memory[mapping].constraint_handle;
			status := narrow_phase_prepare_region_removal(narrow, staging, input.pair, handle);
			if status != .Ok
			{
				return status;
			}
		}
		narrow_phase_record_region_preparation(narrow, mapping);
	}
	return .Ok;
}

narrow_phase_ensure_region_transaction_capacity :: proc (
	narrow: ^Narrow_Phase, transaction_count, append_index, extra_count: int,
) -> Physics_Status
{
	root_count := narrow.pair_cache.mapping.count;
	if root_count > int(max(i32)) - extra_count ||
		append_index > int(max(i32)) - extra_count - root_count
	{
		return .Capacity_Missing;
	}
	status := physics_ensure_buffer_capacity(narrow.pool, &narrow.transaction_headers,
		append_index + extra_count + root_count, append_index);
	if status != .Ok
	{
		return status;
	}
	status = physics_ensure_buffer_capacity(narrow.pool, &narrow.contact_transactions,
		append_index + extra_count, append_index);
	if status != .Ok
	{
		return status;
	}
	status = physics_ensure_buffer_capacity(narrow.pool, &narrow.remove_transactions, root_count + extra_count, 0);
	if status != .Ok
	{
		return status;
	}
	order_count := transaction_count + extra_count + root_count;
	status = physics_ensure_buffer_capacity(narrow.pool, &narrow.transaction_order, order_count, transaction_count);
	if status != .Ok
	{
		return status;
	}
	status = physics_ensure_buffer_capacity(narrow.pool, &narrow.remove_order, order_count, 0);
	if status != .Ok
	{
		return status;
	}
	return physics_ensure_buffer_capacity(narrow.pool, &narrow.remove_sort_scratch, order_count, 0);
}

narrow_phase_prepare_region_transactions :: proc (
	narrow: ^Narrow_Phase, transaction_count, append_index, worker_count: int,
) -> (int, int, Physics_Status)
{
	cache := &narrow.pair_cache;
	extra_count, new_count: int;
	for &worker in narrow.region_inputs[:worker_count]
	{
		for &input in worker.values.memory[:worker.count]
		{
			if input.transaction_index < 0
			{
				continue;
			}
			if input.count > max(int) - extra_count
			{
				return 0, 0, .Capacity_Missing;
			}
			extra_count += input.count;
			if pair_cache_region_supplement(cache, input.pair) == nil
			{
				new_count += 1;
			}
		}
	}
	for index in 0 ..< cache.regions.count
	{
		if pair_cache_index_of(cache, cache.regions.keys.memory[index]) < 0
		{
			continue;
		}
		old_count := 1 + cache.regions.values.memory[index].extra_count;
		if old_count > max(int) - extra_count
		{
			return 0, 0, .Capacity_Missing;
		}
		extra_count += old_count;
	}
	if extra_count == 0
	{
		return transaction_count, append_index, .Ok;
	}
	status := narrow_phase_ensure_region_transaction_capacity(narrow, transaction_count, append_index, extra_count);
	if status != .Ok
	{
		return 0, 0, status;
	}
	status = physics_ensure_buffer_capacity(narrow.pool, &narrow.region_prepared_mapping,
		cache.regions.count + new_count, 0);
	if status != .Ok
	{
		return 0, 0, status;
	}
	if cache.regions.count > 0
	{
		status = physics_ensure_buffer_capacity(narrow.pool, &narrow.region_retirements, cache.regions.count, 0);
		if status != .Ok
		{
			return 0, 0, status;
		}
	}
	if new_count > 0
	{
		collection_status: collections.Collection_Status;
		if cache.regions.table.memory == nil
		{
			collection_status = collections.quick_dictionary_initialize(&cache.regions, new_count, narrow.pool,
				{hash=collidable_pair_hash, equal=collidable_pair_equal}, table_power_offset=1);
		}
		else
		{
			collection_status = collections.quick_dictionary_ensure_capacity(&cache.regions, cache.regions.count + new_count, narrow.pool);
		}
		if collection_status != .Ok
		{
			return 0, 0, physics_collection_status(collection_status);
		}
	}
	staging := Narrow_Phase_Region_Staging{transaction_count, append_index, cache.mapping.count};
	for &worker in narrow.region_inputs[:worker_count]
	{
		for &input in worker.values.memory[:worker.count]
		{
			if input.transaction_index >= 0
			{
				status = narrow_phase_prepare_region_root(narrow, &input, &staging);
				if status != .Ok
				{
					return 0, 0, status;
				}
			}
		}
	}
	narrow_phase_order_region_preparation(narrow);
	prepared_mapping := narrow.region_prepared_mapping.memory[:narrow.region_prepared_mapping_count];
	for index in 0 ..< cache.regions.count
	{
		pair := cache.regions.keys.memory[index];
		mapping := pair_cache_index_of(cache, pair);
		if mapping < 0 || narrow_phase_has_region_preparation(prepared_mapping, i32(mapping))
		{
			continue;
		}
		freshness := cache.pair_freshness.memory[mapping];
		retain: Reference_State = .Present if freshness == cache.freshness_generation else .Missing;
		primary := cache.mapping.values.memory[mapping];
		for ordinal in (1 if retain == .Present else 0) ..< pair_cache_constraint_count(cache, pair)
		{
			old, _ := pair_cache_constraint_at(cache, pair, primary, ordinal);
			status = narrow_phase_prepare_region_removal(narrow, &staging, pair, old.constraint_handle);
			if status != .Ok
			{
				return 0, 0, status;
			}
		}
		narrow.region_retirements.memory[narrow.region_retirement_count] = {pair, retain};
		narrow.region_retirement_count += 1;
		narrow_phase_record_region_preparation(narrow, mapping);
	}
	narrow_phase_order_region_preparation(narrow);
	return staging.order_count, staging.next_transaction, .Ok;
}

// a change in contact count can move the persistent region into another type batch.
// the ordinary replace operation provides the new lane. transfer its temporary
// handle back to the pool after the previous lane has been retired
narrow_phase_restore_region_handle :: proc "contextless" (
	solver: ^Solver, add: ^Solver_Constraint_Add_Transaction, handle: Constraint_Handle,
	returned_start: int,
)
{
	temporary := add.reference.handle;
	location := solver.handle_to_constraint.memory[temporary.value];
	add.type_batch.index_to_handle.memory[location.index_in_type_batch] = handle.value;
	for body_index in 0 ..< int(add.reference.body_count)
	{
		list := add.body_lists[body_index];
		for &reference in list.span.memory[:list.count]
		{
			if reference.connecting_constraint_handle.value == temporary.value
			{
				reference.connecting_constraint_handle = handle;
				break;
			}
		}
	}
	for index in returned_start ..< solver.handle_pool.available_id_count
	{
		if solver.handle_pool.available_ids.memory[index] == handle.value
		{
			solver.handle_pool.available_ids.memory[index] = temporary.value;
			break;
		}
	}
	solver.handle_to_constraint.memory[handle.value] = location;
	solver.handle_to_constraint.memory[temporary.value] = constraint_location_missing();
}

narrow_phase_publish_region_root :: proc (narrow: ^Narrow_Phase, input: ^Narrow_Phase_Region_Input)
{
	cache := &narrow.pair_cache;
	previous := pair_cache_region_supplement(cache, input.pair);
	mapping := pair_cache_index_of(cache, input.pair);
	if mapping >= 0
	{
		pair_cache_unbind_constraint(cache, cache.mapping.values.memory[mapping].constraint_handle);
	}
	if previous != nil
	{
		for index in 0 ..< previous.extra_count
		{
			pair_cache_unbind_constraint(cache, previous.extra.memory[index].cache.constraint_handle);
		}
		if input.new_extra == .Present
		{
			physics_return_buffer(narrow.pool, &previous.extra);
		}
	}
	extra_count := 0;
	primary: Cached_Contact_Region;
	returned_start := narrow.solver.handle_pool.available_id_count - narrow.remove_count;
	for index in 0 ..< input.count
	{
		region := &input.regions.memory[index];
		header := &narrow.transaction_headers.memory[region.transaction_index];
		transaction := &narrow.contact_transactions.memory[header.payload_index];
		handle := transaction.old_cache.constraint_handle;
		switch header.kind
		{
			case .Add:
				handle = transaction.prepared.add.solver_add.reference.handle;
			case .Replace:
				narrow_phase_restore_region_handle(narrow.solver, &transaction.prepared.replace.solver_add, handle, returned_start);
			case .None, .Pending, .Pending_Prepared, .Update, .Remove:
		}
		value := Cached_Contact_Region{region.provenance, {handle, transaction.feature_ids}};
		if index == input.representative
		{
			primary = value;
		}
		else
		{
			input.extra.memory[extra_count] = value;
			extra_count += 1;
		}
	}
	value := Contact_Region_Supplement{primary.provenance, input.extra, extra_count};
	if previous == nil
	{
		_ = collections.quick_dictionary_add_unsafely(&cache.regions, input.pair, value);
	}
	else
	{
		previous^ = value;
	}
	if input.root_claim_index >= 0
	{
		claim := narrow.contact_transactions.memory[input.root_claim_index].prepared.add.pair_add;
		pair_cache_write_add_reserved(cache, claim, input.pair, primary.cache);
	}
	else
	{
		cache.mapping.values.memory[mapping] = primary.cache;
		cache.pair_freshness.memory[mapping] = cache.freshness_generation;
	}
	pair_cache_bind_root(cache, input.pair, primary.cache, -1, -1);
	input.new_extra = .Missing;
}

narrow_phase_publish_region_transactions :: proc (narrow: ^Narrow_Phase, worker_count: int)
{
	for &worker in narrow.region_inputs[:worker_count]
	{
		for &input in worker.values.memory[:worker.count]
		{
			if input.transaction_index >= 0
			{
				narrow_phase_publish_region_root(narrow, &input);
			}
		}
	}
	for retirement in narrow.region_retirements.memory[:narrow.region_retirement_count]
	{
		if retirement.retain_root == .Present
		{
			pair_cache_forget_region_supplement(&narrow.pair_cache, retirement.pair);
		}
		else
		{
			pair_cache_commit_remove(&narrow.pair_cache, retirement.pair);
		}
	}
	narrow.region_retirement_count = 0;
}
