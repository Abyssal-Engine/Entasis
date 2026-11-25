package simulation

import "base:runtime"

import collections "entasis:collections"
import memory "entasis:memory"

Contact_Region_Provenance :: struct
{
	key: Contact_Region_Key,
	points: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Contact_Region_Point_Key,
}

Cached_Contact_Region :: struct
{
	provenance: Contact_Region_Provenance,
	cache:      Constraint_Cache,
}

Contact_Region_Supplement :: struct
{
	primary:     Contact_Region_Provenance,
	extra:       memory.Buffer(Cached_Contact_Region),
	extra_count: int,
}

pair_cache_region_supplement :: proc "contextless" (cache: ^Pair_Cache, pair: Collidable_Pair) -> ^Contact_Region_Supplement
{
	if cache.regions.count == 0
	{
		return nil;
	}
	key := pair;
	value, _ := collections.quick_dictionary_try_get(&cache.regions, &key);
	return value;
}

pair_cache_constraint_at :: proc "contextless" (
	cache: ^Pair_Cache, pair: Collidable_Pair, primary: Constraint_Cache, ordinal: int,
) -> (Constraint_Cache, Reference_State)
{
	if ordinal == 0
	{
		return primary, .Present;
	}
	supplement := pair_cache_region_supplement(cache, pair);
	if supplement != nil && ordinal > 0 && ordinal <= supplement.extra_count
	{
		return supplement.extra.memory[ordinal - 1].cache, .Present;
	}
	return {}, .Missing;
}

pair_cache_constraint_count :: proc "contextless" (cache: ^Pair_Cache, pair: Collidable_Pair) -> int
{
	supplement := pair_cache_region_supplement(cache, pair);
	return 1 if supplement == nil else 1 + supplement.extra_count;
}

pair_cache_constraint_for_handle :: proc "contextless" (
	cache: ^Pair_Cache, pair: Collidable_Pair, primary: Constraint_Cache, handle: Constraint_Handle,
) -> (Constraint_Cache, Reference_State)
{
	if primary.constraint_handle.value == handle.value
	{
		return primary, .Present;
	}
	supplement := pair_cache_region_supplement(cache, pair);
	if supplement != nil
	{
		for index in 0 ..< supplement.extra_count
		{
			stored := supplement.extra.memory[index].cache;
			if stored.constraint_handle.value == handle.value
			{
				return stored, .Present;
			}
		}
	}
	return {}, .Missing;
}

pair_cache_constraint_region_provenance :: proc "contextless" (
	cache: ^Pair_Cache, pair: Collidable_Pair, primary: Constraint_Cache, handle: Constraint_Handle,
) -> ^Contact_Region_Provenance
{
	supplement := pair_cache_region_supplement(cache, pair);
	if supplement == nil
	{
		return nil;
	}
	if primary.constraint_handle.value == handle.value
	{
		return &supplement.primary;
	}
	for index in 0 ..< supplement.extra_count
	{
		entry := &supplement.extra.memory[index];
		if entry.cache.constraint_handle.value == handle.value
		{
			return &entry.provenance;
		}
	}
	return nil;
}

pair_cache_forget_region_supplement :: proc "contextless" (cache: ^Pair_Cache, pair: Collidable_Pair)
{
	supplement := pair_cache_region_supplement(cache, pair);
	if supplement == nil
	{
		return;
	}
	for index in 0 ..< supplement.extra_count
	{
		pair_cache_unbind_constraint(cache, supplement.extra.memory[index].cache.constraint_handle);
	}
	context = runtime.default_context();
	physics_return_buffer(cache.pool, &supplement.extra);
	key := pair;
	_ = collections.quick_dictionary_fast_remove(&cache.regions, &key);
}

pair_cache_clear_region_supplements :: proc (cache: ^Pair_Cache)
{
	for index in 0 ..< cache.regions.count
	{
		physics_return_buffer(cache.pool, &cache.regions.values.memory[index].extra);
	}
	if cache.regions.table.memory != nil
	{
		collections.quick_dictionary_clear(&cache.regions);
	}
}

pair_cache_forget_region_constraint :: proc "contextless" (
	cache: ^Pair_Cache, pair: Collidable_Pair, primary: ^Constraint_Cache, handle: Constraint_Handle,
) -> Reference_State
{
	supplement := pair_cache_region_supplement(cache, pair);
	if supplement == nil || supplement.extra_count == 0
	{
		return .Missing;
	}
	index := 0;
	if primary.constraint_handle.value == handle.value
	{
		promoted := supplement.extra.memory[0];
		primary^ = promoted.cache;
		supplement.primary = promoted.provenance;
	}
	else
	{
		for index < supplement.extra_count && supplement.extra.memory[index].cache.constraint_handle.value != handle.value
		{
			index += 1;
		}
		if index == supplement.extra_count
		{
			return .Missing;
		}
	}
	pair_cache_unbind_constraint(cache, handle);
	supplement.extra_count -= 1;
	for target in index ..< supplement.extra_count
	{
		supplement.extra.memory[target] = supplement.extra.memory[target + 1];
	}
	supplement.extra.memory[supplement.extra_count] = {};
	return .Present;
}

pair_cache_bind_root :: proc "contextless" (
	cache: ^Pair_Cache, pair: Collidable_Pair, primary: Constraint_Cache, set_index, inactive_index: i32,
)
{
	location := Collision_Pair_Location{pair, set_index, inactive_index};
	cache.constraint_handle_to_pair.memory[primary.constraint_handle.value] = location;
	supplement := pair_cache_region_supplement(cache, pair);
	if supplement != nil
	{
		for index in 0 ..< supplement.extra_count
		{
			handle := supplement.extra.memory[index].cache.constraint_handle;
			cache.constraint_handle_to_pair.memory[handle.value] = location;
		}
	}
}

pair_cache_compact_inactive_root :: proc "contextless" (cache: ^Pair_Cache, index: int)
{
	cache.inactive_count -= 1;
	if index < cache.inactive_count
	{
		moved := cache.inactive_entries.memory[cache.inactive_count];
		cache.inactive_entries.memory[index] = moved;
		pair_cache_bind_root(cache, moved.pair, moved.cache, moved.set_index, i32(index));
	}
	cache.inactive_entries.memory[cache.inactive_count] = {};
}
