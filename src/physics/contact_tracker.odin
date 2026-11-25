package physics

import "base:intrinsics"
import "base:runtime"
import "core:mem"
import collections "entasis:collections"
import sim "entasis:internal/simulation"

@(private)
contact_tracker_lifecycle :: enum u8
{
	Uninitialized,
	Ready,
	Disposed,
}

@(private)
contact_user_identity :: struct
{
	value:      u64,
	generation: u64,
	epoch:      u64,
	presence:   collections.Presence_Status,
}

@(private)
contact_pair_state :: struct
{
	pair:                 sim.Collidable_Pair,
	normal:               Vector3,
	user_a:               contact_user_identity,
	user_b:               contact_user_identity,
	contact_count:        u8,
	normal_presence:      collections.Presence_Status,
	solver_data_presence: collections.Presence_Status,
	solver_data:          Solver_Contact_Data,
}

@(private)
contact_pair_table :: struct
{
	entries:       [^]contact_pair_state,
	slots:         [^]i32,
	count:         int,
	capacity:      int,
	slot_capacity: int,
	slot_mask:     int,
}

// Contact_Tracker is caller-owned event state. keep a ready tracker at a stable
// address, bind it to one ready World, then drain or discard exactly once after
// every successful world_step. unbind or destroy it before destroying or
// reinitializing the bound world
Contact_Tracker :: struct
{
	tables:               [2]contact_pair_table,
	allocator:            Allocator,
	simulation:           ^sim.Simulation,
	users:                ^Contact_User_Table,
	last_step_index:      u64,
	previous_table_index: u8,
	lifecycle:            contact_tracker_lifecycle,
}

@(private)
contact_tracker_allocator :: #force_inline proc (allocator: Allocator) -> Allocator
{
	if allocator.procedure == nil
	{
		return runtime.heap_allocator();
	}
	return allocator;
}

@(private)
contact_pair_slot_capacity :: proc "contextless" (pair_capacity: int) -> (int, Status)
{
	if pair_capacity < 0
	{
		return 0, .Invalid_Argument;
	}
	if pair_capacity == 0
	{
		return 0, .Ok;
	}
	if pair_capacity > max(int) / 2
	{
		return 0, .Capacity_Missing;
	}
	required := max(pair_capacity * 2, 16);
	capacity := 16;
	for capacity < required
	{
		if capacity > max(int) / 2
		{
			return 0, .Capacity_Missing;
		}
		capacity *= 2;
	}
	return capacity, .Ok;
}

@(private)
contact_pair_table_allocate :: proc (
	table: ^contact_pair_table,
	pair_capacity: int,
	allocator: Allocator,
) -> Status
{
	if table == nil || pair_capacity < 0 || table.entries != nil || table.slots != nil
	{
		return .Invalid_Argument;
	}
	slot_capacity, slot_status := contact_pair_slot_capacity(pair_capacity);
	if slot_status != .Ok
	{
		return slot_status;
	}
	if pair_capacity == 0
	{
		table^ = {};
		return .Ok;
	}
	if pair_capacity > max(int) / size_of(contact_pair_state) ||
		slot_capacity > max(int) / size_of(i32)
	{
		return .Capacity_Missing;
	}
	entry_bytes := pair_capacity * size_of(contact_pair_state);
	entry_memory, entry_error := mem.alloc(
		entry_bytes, align_of(contact_pair_state), allocator,
	);
	if entry_error != nil || entry_memory == nil
	{
		return .Capacity_Missing;
	}
	slot_bytes := slot_capacity * size_of(i32);
	slot_memory, slot_error := mem.alloc(slot_bytes, align_of(i32), allocator);
	if slot_error != nil || slot_memory == nil
	{
		_ = mem.free(entry_memory, allocator);
		return .Capacity_Missing;
	}
	intrinsics.mem_zero(entry_memory, entry_bytes);
	intrinsics.mem_zero(slot_memory, slot_bytes);
	table^ = {
		entries=([^]contact_pair_state)(entry_memory),
		slots=([^]i32)(slot_memory),
		capacity=pair_capacity,
		slot_capacity=slot_capacity,
		slot_mask=slot_capacity - 1,
	};
	return .Ok;
}

@(private)
contact_pair_table_release :: proc (
	table: ^contact_pair_table,
	allocator: Allocator,
) -> Status
{
	if table == nil
	{
		return .Invalid_Argument;
	}
	result := Status.Ok;
	if table.entries != nil && mem.free(table.entries, allocator) != .None
	{
		result = .Invalid_Argument;
	}
	if table.slots != nil && mem.free(table.slots, allocator) != .None && result == .Ok
	{
		result = .Invalid_Argument;
	}
	table^ = {};
	return result;
}

@(private)
contact_pair_table_clear :: #force_inline proc "contextless" (table: ^contact_pair_table)
{
	if table == nil
	{
		return;
	}
	if table.slots != nil && table.slot_capacity > 0
	{
		intrinsics.mem_zero(table.slots, table.slot_capacity * size_of(i32));
	}
	table.count = 0;
}

@(private)
contact_pair_hash_index :: #force_inline proc "contextless" (
	pair: sim.Collidable_Pair,
	mask: int,
) -> int
{
	pair_copy := pair;
	return int(u32(sim.collidable_pair_hash(&pair_copy))) & mask;
}

@(private)
contact_pair_table_index_of :: #force_inline proc "contextless" (
	table: ^contact_pair_table,
	pair: sim.Collidable_Pair,
) -> int
{
	if table == nil || table.count <= 0 || table.slots == nil
	{
		return -1;
	}
	slot := contact_pair_hash_index(pair, table.slot_mask);
	for
	{
		encoded := int(table.slots[slot]);
		if encoded <= 0
		{
			return -1;
		}
		index := encoded - 1;
		stored := table.entries[index].pair;
		if stored.a.packed == pair.a.packed && stored.b.packed == pair.b.packed
		{
			return index;
		}
		slot = (slot + 1) & table.slot_mask;
	}
}

@(private)
contact_pair_table_set :: proc "contextless" (
	table: ^contact_pair_table,
	value: contact_pair_state,
) -> Status
{
	if table == nil || table.capacity <= 0 || table.entries == nil || table.slots == nil
	{
		return .Capacity_Missing;
	}
	slot := contact_pair_hash_index(value.pair, table.slot_mask);
	for
	{
		encoded := int(table.slots[slot]);
		if encoded <= 0
		{
			if table.count >= table.capacity
			{
				return .Capacity_Missing;
			}
			index := table.count;
			table.count += 1;
			table.entries[index] = value;
			table.slots[slot] = i32(index + 1);
			return .Ok;
		}
		index := encoded - 1;
		stored := table.entries[index].pair;
		if stored.a.packed == value.pair.a.packed && stored.b.packed == value.pair.b.packed
		{
			table.entries[index] = value;
			return .Ok;
		}
		slot = (slot + 1) & table.slot_mask;
	}
}

@(private)
contact_tracker_pair_capacity_growth :: proc "contextless" (
	current_capacity, required_capacity: int,
) -> (int, Status)
{
	if current_capacity < 0 || required_capacity < 0
	{
		return 0, .Invalid_Argument;
	}
	if required_capacity <= current_capacity
	{
		return current_capacity, .Ok;
	}
	target := max(current_capacity, 16);
	for target < required_capacity
	{
		if target > max(int) / 2
		{
			target = required_capacity;
			break;
		}
		target *= 2;
	}
	return target, .Ok;
}

// contact_tracker_init initializes caller-owned pair history. initial_capacity is
// the maximum simultaneously retained pair count before explicit growth
contact_tracker_init :: proc (
	tracker: ^Contact_Tracker,
	initial_capacity: int = 64,
	allocator: Allocator = {},
) -> Status
{
	if tracker == nil || initial_capacity < 0 || tracker.lifecycle == .Ready
	{
		return .Invalid_Argument;
	}
	actual_allocator := contact_tracker_allocator(allocator);
	first_status := contact_pair_table_allocate(
		&tracker.tables[0], initial_capacity, actual_allocator,
	);
	if first_status != .Ok
	{
		return first_status;
	}
	second_status := contact_pair_table_allocate(
		&tracker.tables[1], initial_capacity, actual_allocator,
	);
	if second_status != .Ok
	{
		_ = contact_pair_table_release(&tracker.tables[0], actual_allocator);
		return second_status;
	}
	tracker.allocator = actual_allocator;
	tracker.lifecycle = .Ready;
	return .Ok;
}

// contact_tracker_capacity returns the current pair-history capacity
contact_tracker_capacity :: #force_inline proc "contextless" (
	tracker: ^Contact_Tracker,
) -> int
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return 0;
	}
	return tracker.tables[0].capacity;
}

// contact_tracker_ensure_capacity grows both pair-history buffers geometrically.
// existing pair lifetimes and the current binding are preserved
contact_tracker_ensure_capacity :: proc (
	tracker: ^Contact_Tracker,
	required_capacity: int,
) -> Status
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return .Disposed;
	}
	if required_capacity < 0
	{
		return .Invalid_Argument;
	}
	current_capacity := contact_tracker_capacity(tracker);
	if required_capacity <= current_capacity
	{
		return .Ok;
	}
	target, target_status := contact_tracker_pair_capacity_growth(
		current_capacity, required_capacity,
	);
	if target_status != .Ok
	{
		return target_status;
	}
	new_tables: [2]contact_pair_table;
	status := contact_pair_table_allocate(&new_tables[0], target, tracker.allocator);
	if status != .Ok
	{
		return status;
	}
	status = contact_pair_table_allocate(&new_tables[1], target, tracker.allocator);
	if status != .Ok
	{
		_ = contact_pair_table_release(&new_tables[0], tracker.allocator);
		return status;
	}
	previous := &tracker.tables[int(tracker.previous_table_index)];
	for index in 0 ..< previous.count
	{
		status = contact_pair_table_set(&new_tables[0], previous.entries[index]);
		if status != .Ok
		{
			_ = contact_pair_table_release(&new_tables[1], tracker.allocator);
			_ = contact_pair_table_release(&new_tables[0], tracker.allocator);
			return status;
		}
	}
	_ = contact_pair_table_release(&tracker.tables[0], tracker.allocator);
	_ = contact_pair_table_release(&tracker.tables[1], tracker.allocator);
	tracker.tables = new_tables;
	tracker.previous_table_index = 0;
	return .Ok;
}

// contact_tracker_bind attaches a ready tracker to one ready world and optional
// caller-owned user-ID table. binding begins a new event history. the first
// successfully drained step reports Begin for every retained pair
contact_tracker_bind :: proc "contextless" (
	tracker: ^Contact_Tracker,
	world: ^World,
	users: ^Contact_User_Table = nil,
) -> Status
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return .Disposed;
	}
	if tracker.simulation != nil
	{
		return .Invalid_Argument;
	}
	data := world_data_get(world);
	if data == nil || data.simulation.state != .Ready
	{
		return .Disposed;
	}
	if users != nil &&
		(users.bodies.storage.state != .Ready || users.statics.storage.state != .Ready)
	{
		return .Disposed;
	}
	contact_pair_table_clear(&tracker.tables[0]);
	contact_pair_table_clear(&tracker.tables[1]);
	tracker.simulation = &data.simulation;
	tracker.users = users;
	tracker.last_step_index = data.simulation.step_index;
	tracker.previous_table_index = 0;
	return .Ok;
}

// contact_tracker_clear discards all pair history while retaining allocation and
// binding. the next completed step begins a new event stream
contact_tracker_clear :: proc "contextless" (tracker: ^Contact_Tracker) -> Status
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return .Disposed;
	}
	contact_pair_table_clear(&tracker.tables[0]);
	contact_pair_table_clear(&tracker.tables[1]);
	tracker.previous_table_index = 0;
	if tracker.simulation != nil
	{
		if tracker.simulation.state != .Ready
		{
			return .Disposed;
		}
		tracker.last_step_index = tracker.simulation.step_index;
	}
	return .Ok;
}

// contact_tracker_unbind discards history and detaches the tracker from its
// world. the tracker may then bind to another world
contact_tracker_unbind :: proc "contextless" (tracker: ^Contact_Tracker) -> Status
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return .Disposed;
	}
	contact_pair_table_clear(&tracker.tables[0]);
	contact_pair_table_clear(&tracker.tables[1]);
	tracker.simulation = nil;
	tracker.users = nil;
	tracker.last_step_index = 0;
	tracker.previous_table_index = 0;
	return .Ok;
}

// contact_tracker_destroy releases pair-history storage. destroy or unbind the
// tracker before destroying the bound world
contact_tracker_destroy :: proc (tracker: ^Contact_Tracker) -> Status
{
	if tracker == nil || tracker.lifecycle != .Ready
	{
		return .Disposed;
	}
	result := contact_pair_table_release(&tracker.tables[0], tracker.allocator);
	second := contact_pair_table_release(&tracker.tables[1], tracker.allocator);
	if result == .Ok && second != .Ok
	{
		result = second;
	}
	tracker.simulation = nil;
	tracker.users = nil;
	tracker.last_step_index = 0;
	tracker.previous_table_index = 0;
	tracker.lifecycle = .Disposed;
	return result;
}
