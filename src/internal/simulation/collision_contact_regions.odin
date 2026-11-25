package simulation

import math "entasis:math"
import memory "entasis:memory"

import "base:runtime"
import "core:math/linalg"
import "core:slice"

Contact_Region_Row :: struct
{
	key:     Contact_Region_Key,
	point:   Contact_Region_Point,
	contact: Contact,
	order, parent_source: i32,
}

Contact_Region_Output :: struct
{
	pool:  ^memory.Buffer_Pool,
	rows:  memory.Buffer(Contact_Region_Row),
	count: int,
	projected: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]i32,
}

Contact_Region_Manifold :: struct
{
	provenance: Contact_Region_Provenance,
	manifold:   Nonconvex_Contact_Manifold,
	transaction_index: int,
}

Collision_Regions_Completed_Proc :: #type proc "contextless" (
	user: rawptr, pair_id: i32, result: ^Nonconvex_Contact_Manifold, output: ^Contact_Region_Output,
) -> Physics_Status;

collision_contact_region_boundary_policy :: proc "contextless" (
	batcher: ^Collision_Batcher, pair_id: i32,
) -> Reference_State
{
	policy := collision_compound_boundary_policy(batcher);
	if policy == .Present || batcher.procedures.regions_completed == nil ||
		batcher.procedures.allow_child_pair != mixed_narrow_allow_child
	{
		return policy;
	}
	// a mixed-collider world still uses the native policy for other roots.
	// a configured part can reject or reroute a child of its own root
	context = runtime.default_context();
	worker := (^Narrow_Phase_Worker_Context)(batcher.user_context);
	pair := worker.narrow.candidates.memory[pair_id];
	mixed := worker.narrow.bodies.triggers.mixed;
	if mixed_colliders_membership(mixed, pair.a) == .Missing &&
		mixed_colliders_membership(mixed, pair.b) == .Missing
	{
		return .Present;
	}
	return .Missing;
}

collision_region_append :: proc "contextless" (
	output: ^Contact_Region_Output, key: Contact_Region_Key, point: Contact_Region_Point, contact: Contact,
) -> Physics_Status
{
	return collision_region_append_row(output, {key=key, point=point, contact=contact});
}

collision_region_append_row :: proc "contextless" (
	output: ^Contact_Region_Output, row: Contact_Region_Row,
) -> Physics_Status
{
	if output == nil
	{
		return .Ok;
	}
	if output.count >= int(output.rows.length)
	{
		context = runtime.default_context();
		limit := (1 << memory.MAXIMUM_SPAN_SIZE_POWER) / size_of(Contact_Region_Row);
		if output.count >= limit
		{
			return .Capacity_Missing;
		}
		status := physics_ensure_buffer_capacity(
			output.pool, &output.rows, min(limit, max(8, 2 * output.count)), output.count,
		);
		if status != .Ok
		{
			return status;
		}
	}
	output.rows.memory[output.count] = row;
	output.rows.memory[output.count].order = i32(output.count);
	output.count += 1;
	return .Ok;
}

collision_region_output_dispose :: proc "contextless" (output: ^Contact_Region_Output)
{
	if output.rows.memory != nil
	{
		context = runtime.default_context();
		physics_return_buffer(output.pool, &output.rows);
	}
	output.count = 0;
}

collision_region_append_child :: proc "contextless" (
	parent, child: ^Contact_Region_Output, a_base, b_base: int, offset: math.Vector3,
) -> Physics_Status
{
	shift := [3]f64{f64(offset.x), f64(offset.y), f64(offset.z)};
	for source in child.rows.memory[:child.count]
	{
		row := source;
		row.key.leaf_a += a_base;
		row.key.leaf_b += b_base;
		collision_region_offset_point_key(&row.point.key, a_base, b_base);
		row.point.pa += shift;
		row.point.pb += shift;
		row.contact.offset = math.vector3_add(row.contact.offset, offset);
		status := collision_region_append_row(parent, row);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

collision_region_leaf_count :: proc "contextless" (
	shapes: ^Shape_Registry, child: Collision_Child,
) -> int
{
	types: u16;
	count: int;
	_ = collision_boundary_types({child.shape, child.type_id, child.pose}, shapes, 0, &types, &count);
	return count;
}

collision_region_feature_compare :: proc "contextless" (a, b: Contact_Region_Feature) -> int
{
	if a.kind != b.kind
	{
		return -1 if a.kind < b.kind else 1;
	}
	if a.first != b.first
	{
		return -1 if a.first < b.first else 1;
	}
	if a.second != b.second
	{
		return -1 if a.second < b.second else 1;
	}
	return 0;
}

collision_region_key_compare :: proc "contextless" (a, b: Contact_Region_Key) -> int
{
	if a.leaf_a != b.leaf_a
	{
		return -1 if a.leaf_a < b.leaf_a else 1;
	}
	if a.leaf_b != b.leaf_b
	{
		return -1 if a.leaf_b < b.leaf_b else 1;
	}
	order := collision_region_feature_compare(a.feature_a, b.feature_a);
	return order if order != 0 else collision_region_feature_compare(a.feature_b, b.feature_b);
}

collision_region_row_less :: proc (a, b: Contact_Region_Row) -> bool
{
	order := collision_region_key_compare(a.key, b.key);
	return order < 0 if order != 0 else a.order < b.order;
}

collision_region_rows_equivalent :: proc "contextless" (a, b: ^Contact_Region_Row) -> Reference_State
{
	error_a := a.point.error_a + b.point.error_a;
	error_b := a.point.error_b + b.point.error_b;
	if linalg.length2(a.point.pa - b.point.pa) > error_a * error_a ||
	   linalg.length2(a.point.pb - b.point.pb) > error_b * error_b
	{
		return .Missing;
	}
	normal_a, normal_b := a.contact.normal, b.contact.normal;
	difference := [3]f64{f64(normal_a.x) - f64(normal_b.x), f64(normal_a.y) - f64(normal_b.y), f64(normal_a.z) - f64(normal_b.z)};
	angular_error := linalg.length(difference) * max(a.point.reach, b.point.reach);
	return .Present if angular_error <= min(error_a, error_b) else .Missing;
}

collision_region_projection_index :: proc "contextless" (parent: ^Nonconvex_Contact_Manifold, row: Contact) -> int
{
	for selected, index in parent.contacts[:parent.count]
	{
		if row.offset == selected.offset && row.normal == selected.normal && row.depth == selected.depth
		{
			return index;
		}
	}
	return int(parent.count);
}

collision_region_rank :: proc (
	output: ^Contact_Region_Output, parent: ^Nonconvex_Contact_Manifold,
	regions: ^memory.Buffer(Contact_Region_Manifold),
) -> (int, int, int, Physics_Status)
{
	if output.count == 0
	{
		return 0, 0, 0, .Ok;
	}
	rows := output.rows.memory[:output.count];
	count := 0;
	representative: Contact_Region_Key;
	first_projected_row := int(parent.count);
	for source in 0 ..< len(rows)
	{
		row := rows[source];
		duplicate := -1;
		for target in 0 ..< count
		{
			if collision_region_rows_equivalent(&rows[target], &row) == .Present
			{
				duplicate = target;
				break;
			}
		}
		projection_index := collision_region_projection_index(parent, row.contact);
		if duplicate >= 0
		{
			projection_index = min(projection_index, collision_region_projection_index(parent, rows[duplicate].contact));
			if row.point.key.kind == .Native && rows[duplicate].point.key.kind != .Native
			{
				rows[duplicate] = row;
			}
			if projection_index < int(parent.count) && projection_index <= first_projected_row
			{
				representative = rows[duplicate].key;
				first_projected_row = projection_index;
			}
			continue;
		}
		rows[count] = row;
		if projection_index < first_projected_row
		{
			representative = row.key;
			first_projected_row = projection_index;
		}
		count += 1;
	}
	rows = rows[:count];
	slice.sort_by(rows, collision_region_row_less);
	region_count := 1;
	for index in 1 ..< count
	{
		if rows[index].key != rows[index - 1].key
		{
			region_count += 1;
		}
	}
	status := physics_ensure_buffer_capacity(output.pool, regions, region_count, 0);
	if status != .Ok
	{
		return 0, 0, 0, status;
	}
	refs, refs_status := memory.buffer_pool_take_at_least(output.pool, u32, count);
	if refs_status != .Ok
	{
		return 0, 0, 0, physics_memory_status(refs_status);
	}
	defer physics_return_buffer(output.pool, &refs);
	contacts := Collision_Reduction_Candidate_Storage{memory=rawptr(refs.memory), length=refs.length, format=.Packed_U32};
	index, point_count, representative_index: int;
	for region_index in 0 ..< region_count
	{
		start := index;
		key := rows[start].key;
		for index < count && rows[index].key == key
		{
			refs.memory[index - start] = u32(index);
			index += 1;
		}
		region := &regions.memory[region_index];
		region^ = {provenance={key=key}, manifold={offset_b=parent.offset_b}};
		selected: [MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference;
		status = collision_reduction_rank_contacts(rows, contacts, index - start, &region.manifold, selected=&selected);
		if status != .Ok
		{
			return 0, 0, 0, status;
		}
		for contact_index in 0 ..< int(region.manifold.count)
		{
			region.provenance.points[contact_index] = rows[selected[contact_index].packed].point.key;
		}
		point_count += int(region.manifold.count);
		if first_projected_row < int(parent.count) && representative == key
		{
			representative_index = region_index;
		}
	}
	return region_count, point_count, representative_index, .Ok;
}
