package physics

import "base:intrinsics"
import simulation "entasis:internal/simulation"

// Contact_Event_Kind describes the pair transition observed after one completed
// world step. pair identity, rather than individual manifold feature IDs, defines
// the lifetime
Contact_Event_Kind :: enum u8
{
	Begin,
	Persist,
	End,
}

// Contact_Event_Flag describes which optional event fields are available
Contact_Event_Flag :: enum u8
{
	Normal_Available,
	User_A_Available,
	User_B_Available,
	Solver_Data_Available,
}

// Contact_Event_Flags is a compact availability bitset for optional event fields
Contact_Event_Flags :: distinct bit_set[Contact_Event_Flag; u8];

// Contact_Event is one owner-thread pair transition. within each event, a and b
// preserve the canonical low-level pair orientation. this does not define array
// order. drain emits events for ended lifetimes first, then current events in
// pair-cache discovery order. End events retain the last known normal and caller IDs
// each event's solver snapshot belongs to its representative constraint. a root
// can persist with a new representative after a region retires
Contact_Event :: struct
{
	kind:          Contact_Event_Kind,
	contact_count: u8,
	flags:         Contact_Event_Flags,
	a:             Collidable_Reference,
	b:             Collidable_Reference,
	normal:        Vector3,
	user_a:        u64,
	user_b:        u64,
	constraint:    Constraint_Handle,
	contact_data:  Solver_Contact_Data,
}

// Contact_User_Table is the generation-aware property table used
// to translate collidable references into caller-selected stable IDs
Contact_User_Table :: Collidable_Property_Table(u64);

// contact_user_table_init initializes caller-owned body and static ID spaces
contact_user_table_init :: #force_inline proc (
	table: ^Contact_User_Table,
	body_capacity: int = 0,
	static_capacity: int = 0,
	allocator: Allocator = {},
) -> Status
{
	return collidable_property_init(table, body_capacity, static_capacity, allocator);
}

// contact_user_table_ensure_capacity grows body and static user-ID capacities
contact_user_table_ensure_capacity :: #force_inline proc (
	table: ^Contact_User_Table,
	body_capacity, static_capacity: int,
) -> Status
{
	return collidable_property_ensure_capacity(table, body_capacity, static_capacity);
}

// contact_user_set_body sets one generation-aware body user ID
contact_user_set_body :: #force_inline proc (
	table: ^Contact_User_Table,
	handle: Body_Handle,
	user_id: u64,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return body_property_set(&table.bodies, handle, user_id);
}

// contact_user_set_static sets one generation-aware static user ID
contact_user_set_static :: #force_inline proc (
	table: ^Contact_User_Table,
	handle: Static_Handle,
	user_id: u64,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return static_property_set(&table.statics, handle, user_id);
}

// contact_user_remove_body ends one body user-ID property lifetime
contact_user_remove_body :: #force_inline proc (
	table: ^Contact_User_Table,
	handle: Body_Handle,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return body_property_remove(&table.bodies, handle);
}

// contact_user_remove_static ends one static user-ID property lifetime
contact_user_remove_static :: #force_inline proc (
	table: ^Contact_User_Table,
	handle: Static_Handle,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	return static_property_remove(&table.statics, handle);
}

// contact_user_table_clear clears user-ID properties while retaining capacity
contact_user_table_clear :: #force_inline proc (table: ^Contact_User_Table) -> Status
{
	return collidable_property_clear(table);
}

// contact_user_table_destroy releases user-ID property storage
contact_user_table_destroy :: #force_inline proc (table: ^Contact_User_Table) -> Status
{
	return collidable_property_destroy(table);
}

@(private)
contact_tracker_user_identity :: #force_inline proc "contextless" (
	tracker: ^Contact_Tracker,
	collidable: Collidable_Reference,
) -> contact_user_identity
{
	if tracker.users == nil
	{
		return {};
	}
	key, key_status := collidable_property_key(tracker.users, collidable);
	if key_status != .Ok
	{
		return {};
	}
	value, value_status := collidable_property_get_key(tracker.users, key);
	if value_status != .Ok
	{
		return {};
	}
	return {
		value=value^,
		generation=key.generation,
		epoch=key.epoch,
		presence=.Present,
	};
}

@(private)
contact_user_identity_equal :: #force_inline proc "contextless" (
	a, b: contact_user_identity,
) -> bool
{
	if a.presence != b.presence
	{
		return false;
	}
	if a.presence == .Missing
	{
		return true;
	}
	return a.generation == b.generation && a.epoch == b.epoch;
}

@(private)
contact_pair_lifetime_equal :: #force_inline proc "contextless" (
	a, b: contact_pair_state,
) -> bool
{
	return contact_user_identity_equal(a.user_a, b.user_a) &&
		contact_user_identity_equal(a.user_b, b.user_b);
}

@(private)
contact_description_copy :: #force_inline proc "contextless" (
	view: ^simulation.Contact_Constraint_Data_View,
	target: ^$T,
) -> bool
{
	if view == nil || target == nil || int(view.prestep_size) < size_of(T)
	{
		return false;
	}
	intrinsics.mem_copy(target, &view.prestep[0], size_of(T));
	return true;
}

@(private)
contact_summary_from_view :: proc "contextless" (
	view: ^simulation.Contact_Constraint_Data_View,
) -> (Vector3, u8)
{
	if view == nil || view.contact_count <= 0
	{
		return {}, 0;
	}
	count := u8(min(int(view.contact_count), simulation.MAXIMUM_MANIFOLD_CONTACT_COUNT));
	switch view.type_id
	{
		case simulation.CONTACT_1_ONE_BODY_TYPE_ID:
			value: simulation.Contact_1_One_Body;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_2_ONE_BODY_TYPE_ID:
			value: simulation.Contact_2_One_Body;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_3_ONE_BODY_TYPE_ID:
			value: simulation.Contact_3_One_Body;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_4_ONE_BODY_TYPE_ID:
			value: simulation.Contact_4_One_Body;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_1_TYPE_ID:
			value: simulation.Contact_1;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_2_TYPE_ID:
			value: simulation.Contact_2;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_3_TYPE_ID:
			value: simulation.Contact_3;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_4_TYPE_ID:
			value: simulation.Contact_4;
			if contact_description_copy(view, &value)
			{
				return value.normal, count;
			}
		case simulation.CONTACT_2_NONCONVEX_ONE_BODY_TYPE_ID:
			value: simulation.Contact_2_Nonconvex_One_Body;
			if contact_description_copy(view, &value)
			{
				return value.contact_0.normal, count;
			}
		case simulation.CONTACT_3_NONCONVEX_ONE_BODY_TYPE_ID:
			value: simulation.Contact_3_Nonconvex_One_Body;
			if contact_description_copy(view, &value)
			{
				return value.contact_0.normal, count;
			}
		case simulation.CONTACT_4_NONCONVEX_ONE_BODY_TYPE_ID:
			value: simulation.Contact_4_Nonconvex_One_Body;
			if contact_description_copy(view, &value)
			{
				return value.contact_0.normal, count;
			}
		case simulation.CONTACT_2_NONCONVEX_TYPE_ID:
			value: simulation.Contact_2_Nonconvex;
			if contact_description_copy(view, &value)
			{
				return value.contact_0.normal, count;
			}
		case simulation.CONTACT_3_NONCONVEX_TYPE_ID:
			value: simulation.Contact_3_Nonconvex;
			if contact_description_copy(view, &value)
			{
				return value.contact_0.normal, count;
			}
		case simulation.CONTACT_4_NONCONVEX_TYPE_ID:
			value: simulation.Contact_4_Nonconvex;
			if contact_description_copy(view, &value)
			{
				return value.contact_0.normal, count;
			}
	}
	return {}, count;
}

@(private)
contact_summary_capture :: struct
{
	normal:        Vector3,
	contact_count: u8,
}

@(private)
contact_summary_visitor :: proc "contextless" (
	user_context: rawptr,
	view: ^simulation.Contact_Constraint_Data_View,
)
{
	if user_context == nil
	{
		return;
	}
	capture := (^contact_summary_capture)(user_context);
	capture.normal, capture.contact_count = contact_summary_from_view(view);
}

@(private)
contact_pair_state_from_cache :: proc "contextless" (
	tracker: ^Contact_Tracker,
	pair: simulation.Collidable_Pair,
	handle: Constraint_Handle,
) -> (contact_pair_state, Status)
{
	result := contact_pair_state{
		pair=pair,
		user_a=contact_tracker_user_identity(tracker, pair.a),
		user_b=contact_tracker_user_identity(tracker, pair.b),
	};
	data, status := solver_contact_data_from_simulation(tracker.simulation, handle);
	if status == .Ok
	{
		result.solver_data = data;
		result.solver_data_presence = .Present;
		result.contact_count = data.contact_count;
		if data.contact_count > 0
		{
			result.normal = data.normal;
			if data.kind == .Nonconvex
			{
				result.normal = data.contacts[0].normal;
			}
			result.normal_presence = .Present;
		}
		return result, .Ok;
	}
	// a custom selected contact constraint may not expose a built-in accessor.
	// pair lifetime remains valid. detailed fields remain zero
	if status == .Not_Found
	{
		return result, .Ok;
	}
	return {}, status;
}

@(private)
contact_tracker_build_current :: proc "contextless" (
	tracker: ^Contact_Tracker,
	current: ^contact_pair_table,
) -> Status
{
	contact_pair_table_clear(current);
	cache := &tracker.simulation.narrow_phase.pair_cache;
	required := cache.mapping.count + cache.inactive_count;
	if required > current.capacity
	{
		return .Capacity_Missing;
	}
	for index in 0 ..< cache.mapping.count
	{
		state, state_status := contact_pair_state_from_cache(
			tracker,
			cache.mapping.keys.memory[index],
			cache.mapping.values.memory[index].constraint_handle,
		);
		if state_status != .Ok
		{
			return state_status;
		}
		set_status := contact_pair_table_set(current, state);
		if set_status != .Ok
		{
			return set_status;
		}
	}
	for index in 0 ..< cache.inactive_count
	{
		entry := cache.inactive_entries.memory[index];
		state, state_status := contact_pair_state_from_cache(
			tracker, entry.pair, entry.cache.constraint_handle,
		);
		if state_status != .Ok
		{
			return state_status;
		}
		set_status := contact_pair_table_set(current, state);
		if set_status != .Ok
		{
			return set_status;
		}
	}
	return .Ok;
}

@(private)
contact_event_from_state :: #force_inline proc "contextless" (
	kind: Contact_Event_Kind,
	state: contact_pair_state,
) -> Contact_Event
{
	flags: Contact_Event_Flags;
	if state.normal_presence == .Present
	{
		flags += {.Normal_Available};
	}
	if state.user_a.presence == .Present
	{
		flags += {.User_A_Available};
	}
	if state.user_b.presence == .Present
	{
		flags += {.User_B_Available};
	}
	if state.solver_data_presence == .Present
	{
		flags += {.Solver_Data_Available};
	}
	contact_count := state.contact_count;
	if kind == .End
	{
		contact_count = 0;
	}
	return {
		kind=kind,
		contact_count=contact_count,
		flags=flags,
		a=state.pair.a,
		b=state.pair.b,
		normal=state.normal,
		user_a=state.user_a.value,
		user_b=state.user_b.value,
		constraint=state.solver_data.constraint,
		contact_data=state.solver_data,
	};
}

// contact_events_drain snapshots the pair cache after exactly one successful
// world_step and writes Begin, Persist, and End events into caller-owned storage.
// it performs no global ordering pass. on Capacity_Missing no history is
// committed and the call may be retried with a larger output slice or after
// contact_tracker_ensure_capacity
contact_events_drain :: proc "contextless" (
	tracker: ^Contact_Tracker,
	events: []Contact_Event,
) -> (written, required: int, status: Status)
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return 0, 0, .Disposed;
	}
	if tracker.simulation == nil || tracker.simulation.state != .Ready
	{
		return 0, 0, .Disposed;
	}
	expected_step := tracker.last_step_index + 1;
	if tracker.simulation.step_index != expected_step
	{
		return 0, 0, .Invalid_Argument;
	}
	previous_index := int(tracker.previous_table_index);
	current_index := 1 - previous_index;
	previous := &tracker.tables[previous_index];
	current := &tracker.tables[current_index];
	build_status := contact_tracker_build_current(tracker, current);
	if build_status != .Ok
	{
		pair_count := tracker.simulation.narrow_phase.pair_cache.mapping.count +
			tracker.simulation.narrow_phase.pair_cache.inactive_count;
		return 0, pair_count, build_status;
	}
	end_count := 0;
	for index in 0 ..< previous.count
	{
		old_state := previous.entries[index];
		current_lookup := contact_pair_table_index_of(current, old_state.pair);
		if current_lookup < 0 ||
			!contact_pair_lifetime_equal(old_state, current.entries[current_lookup])
		{
			end_count += 1;
		}
	}
	required = current.count + end_count;
	if len(events) < required
	{
		return 0, required, .Capacity_Missing;
	}
	written = 0;
	// end old lifetimes before beginning replacement lifetimes. preserve this
	// two-phase discovery order without a global ordering pass
	for index in 0 ..< previous.count
	{
		old_state := previous.entries[index];
		current_lookup := contact_pair_table_index_of(current, old_state.pair);
		if current_lookup >= 0 &&
			contact_pair_lifetime_equal(old_state, current.entries[current_lookup])
		{
			continue;
		}
		events[written] = contact_event_from_state(.End, old_state);
		written += 1;
	}
	for index in 0 ..< current.count
	{
		state := current.entries[index];
		previous_lookup := contact_pair_table_index_of(previous, state.pair);
		kind := Contact_Event_Kind.Begin;
		if previous_lookup >= 0 &&
			contact_pair_lifetime_equal(previous.entries[previous_lookup], state)
		{
			kind = .Persist;
		}
		events[written] = contact_event_from_state(kind, state);
		written += 1;
	}
	tracker.previous_table_index = u8(current_index);
	tracker.last_step_index = tracker.simulation.step_index;
	return written, required, .Ok;
}

// contact_events_discard advances pair history after exactly one completed step
// without producing events. it is useful when a frame intentionally ignores
// contact notifications. on Capacity_Missing history is not committed
contact_events_discard :: proc "contextless" (
	tracker: ^Contact_Tracker,
) -> (required: int, status: Status)
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return 0, .Disposed;
	}
	if tracker.simulation == nil || tracker.simulation.state != .Ready
	{
		return 0, .Disposed;
	}
	if tracker.simulation.step_index != tracker.last_step_index + 1
	{
		return 0, .Invalid_Argument;
	}
	current_index := 1 - int(tracker.previous_table_index);
	current := &tracker.tables[current_index];
	status = contact_tracker_build_current(tracker, current);
	if status != .Ok
	{
		required = tracker.simulation.narrow_phase.pair_cache.mapping.count +
			tracker.simulation.narrow_phase.pair_cache.inactive_count;
		return required, status;
	}
	tracker.previous_table_index = u8(current_index);
	tracker.last_step_index = tracker.simulation.step_index;
	return current.count, .Ok;
}
