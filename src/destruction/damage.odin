// ordered direct-bond damage. no World access, callbacks or hidden scheduler
package destruction

import "base:intrinsics"

import simulation "entasis:internal/simulation"

Damage_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Invalid_Command,
	Stale_Instance,
	Capacity_Missing,
	Work_Remaining,
}

// pointer-free, table-scoped identity. sequence is supplied by the caller and
// retained verbatim. it is not sorted, required to increase or deduplicated.
// re-enqueuing a command is explicitly new damage, not an idempotent retry
Damage_Command :: struct
{
	instance: Instance_ID,
	sequence: u64,
	bond: Bond_ID,
	amount: f32,
}

// caller-owned ring and slot array, bound once for their common lifetime. input
// commands may not alias the ring. neither backing may move or receive raw
// caller edits while bound. reserve/release may change slots on the owner phase.
// one writer owns enqueue/apply/discard. concurrent
// queues require disjoint instance mutation. asset topology is shared read-only
Damage_Queue :: struct
{
	instances: []Instance,
	commands: []Damage_Command,
	head, count: int,
}

Damage_Result :: struct
{
	status: Damage_Status,
	processed, broken: int,
}

// an empty command backing is an intentional zero-capacity queue. no storage
// is allocated. i32 length admission also keeps all ring arithmetic in int
damage_queue_bind :: proc "contextless" (
	instances: []Instance, commands: []Damage_Command,
) -> (Damage_Queue, Damage_Status)
{
	if len(instances) <= 0 || len(instances) > int(max(i32)) || len(commands) > int(max(i32))
	{
		return {}, .Invalid_Argument;
	}
	return {instances=instances, commands=commands}, .Ok;
}

// preflight the complete batch before touching even unused queue memory. full
// capacity, invalid amounts/IDs and source aliasing all preserve prior state.
// the caller must keep input and slots unchanged for this owner's operation
damage_enqueue :: proc "contextless" (queue: ^Damage_Queue, commands: []Damage_Command) -> Damage_Status
{
	if len(commands) > len(queue.commands) - queue.count
	{
		return .Capacity_Missing;
	}
	if len(commands) == 0
	{
		return .Ok;
	}
	// reject source/backing overlap before either wrapped non-overlapping copy,
	// which must not overwrite source bytes still needed by the other copy
	source: uintptr = uintptr(raw_data(commands));
	destination: uintptr = uintptr(raw_data(queue.commands));
	if (source >= destination && source - destination < uintptr(len(queue.commands) * size_of(Damage_Command))) ||
		(destination > source && destination - source < uintptr(len(commands) * size_of(Damage_Command)))
	{
		return .Invalid_Argument;
	}
	for index: int = 0; index < len(commands); index += 1
	{
		command: Damage_Command = commands[index];
		instance: ^Instance;
		status: Instance_Status;
		instance, status = instance_resolve(queue.instances, command.instance);
		if status != .Ok
		{
			return .Stale_Instance;
		}
		if command.bond < 0 || int(command.bond) >= len(instance.bond_health) ||
			simulation.constraint_positive_finite(command.amount) == .Missing
		{
			return .Invalid_Command;
		}
	}
	tail: int = queue.head + queue.count;
	if tail >= len(queue.commands)
	{
		tail -= len(queue.commands);
	}
	first: int = min(len(commands), len(queue.commands) - tail);
	intrinsics.mem_copy_non_overlapping(raw_data(queue.commands[tail:tail + first]), raw_data(commands[:first]), min(len(queue.commands[tail:tail + first]), len(commands[:first])) * size_of((commands[:first])[0]));
	intrinsics.mem_copy_non_overlapping(raw_data(queue.commands[:len(commands) - first]), raw_data(commands[first:]), min(len(queue.commands[:len(commands) - first]), len(commands[first:])) * size_of((commands[first:])[0]));
	queue.count += len(commands);
	return .Ok;
}

// process a bounded FIFO prefix, including already-broken bonds as consumed
// commands. a stale head is not dropped: earlier commands remain applied and
// the failed command/suffix stay queued. retry only that suffix, or explicitly
// discard it. budget zero does no work. no instance/graph scan occurs here
//
// arithmetic is ordered f32 subtraction with health saturated at zero. positive
// damage below the current health's f32 resolution can leave health unchanged.
// a first break appends one dirty component. its bit prevents duplicates. there
// can be at most support_chunk_count component IDs, all reserved at setup
damage_apply :: proc "contextless" (queue: ^Damage_Queue, maximum_commands: int) -> Damage_Result
{
	result: Damage_Result;
	if maximum_commands < 0
	{
		return {status=.Invalid_Argument};
	}
	limit: int = min(maximum_commands, queue.count);
	head: int = queue.head;
	commands: []Damage_Command = queue.commands;
	instances: []Instance = queue.instances;
	for result.processed < limit
	{
		command: Damage_Command = commands[head];
		instance: ^Instance;
		status: Instance_Status;
		instance, status = instance_resolve(instances, command.instance);
		if status != .Ok
		{
			result.status = .Stale_Instance;
			break;
		}
		bond: int = int(command.bond);
		word: int = bond >> 6;
		bit: u64 = u64(1) << uint(bond & 63);
		if (instance.broken_bonds[word] & bit) == 0
		{
			health: f32 = instance.bond_health[bond];
			if command.amount < health
			{
				instance.bond_health[bond] = health - command.amount;
			}
			else
			{
				instance.bond_health[bond] = 0;
				instance.broken_bonds[word] |= bit;
				component: Component_ID = instance.component_by_chunk[int(instance.asset.bonds[bond].a)];
				dirty_word: int = int(component) >> 6;
				dirty_bit: u64 = u64(1) << uint(int(component) & 63);
				if (instance.dirty_component_bits[dirty_word] & dirty_bit) == 0
				{
					instance.dirty_component_bits[dirty_word] |= dirty_bit;
					instance.dirty_components[int(instance.dirty_count)] = component;
					instance.dirty_count += 1;
				}
				result.broken += 1;
			}
		}
		head += 1;
		if head == len(commands)
		{
			head = 0;
		}
		result.processed += 1;
	}
	// no callbacks or concurrent owner mutation: publish the consumed prefix
	// once, including on a stale-generation stop, not once per command
	queue.head = head;
	queue.count -= result.processed;
	if result.status == .Ok && queue.count > 0
	{
		result.status = .Work_Remaining;
	}
	return result;
}

// explicit caller cancellation, for example a stale front command. reject the
// whole discard if the count is invalid. retain backing and never copy a suffix
damage_discard :: proc "contextless" (queue: ^Damage_Queue, count: int) -> Damage_Status
{
	if count < 0 || count > queue.count
	{
		return .Invalid_Argument;
	}
	if count == 0
	{
		return .Ok;
	}
	queue.head += count;
	if queue.head >= len(queue.commands)
	{
		queue.head -= len(queue.commands);
	}
	queue.count -= count;
	return .Ok;
}
