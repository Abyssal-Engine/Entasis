package simulation_stage_work

import collections "entasis:collections"
import "base:intrinsics"
import core_math "core:math"
import "core:fmt"
import "core:slice"
import physics "entasis:physics"
import sim "entasis:internal/simulation"

breach_support :: proc "contextless" (leaf: ^Breach_Leaf, direction: [3]f64) -> f64
{
	if leaf.radius != 0
	{
		return breach_dot(breach_double(leaf.pose.position), direction)+leaf.radius;
	}
	result := -core_math.F64_MAX;
	for point in leaf.vertices
	{
		result = max(result, breach_dot(point, direction));
	}
	return result;
}

// the line goes through the reported contact. clipping reconstructs its outward
// surface witness even when the convex task anchored its raw offset to the other leaf
breach_line_interval :: proc "contextless" (
	leaf: ^Breach_Leaf, point, direction: [3]f64, tolerance: f64,
) -> (f64, f64, sim.Reference_State)
{
	lo, hi: f64 = -core_math.F64_MAX, core_math.F64_MAX;
	for axis in 0 ..< 3
	{
		if abs(direction[axis]) < 1e-12
		{
			if point[axis] < leaf.minimum[axis]-tolerance || point[axis] > leaf.maximum[axis]+tolerance
			{
				return 0, 0, .Missing;
			}
			continue;
		}
		a := (leaf.minimum[axis]-tolerance-point[axis])/direction[axis];
		b := (leaf.maximum[axis]+tolerance-point[axis])/direction[axis];
		lo, hi = max(lo, min(a, b)), min(hi, max(a, b));
		if lo > hi
		{
			return 0, 0, .Missing;
		}
	}
	if leaf.radius != 0
	{
		r := point-breach_double(leaf.pose.position);
		projection := breach_dot(r, direction);
		radius := leaf.radius+tolerance;
		discriminant := projection*projection-breach_dot(r, r)+radius*radius;
		if discriminant < 0
		{
			return 0, 0, .Missing;
		}
		delta := core_math.sqrt(discriminant);
		return -projection-delta, -projection+delta, .Present;
	}
	for plane in leaf.planes
	{
		denom := breach_dot(plane.normal, direction);
		gap := plane.offset+tolerance-breach_dot(plane.normal, point);
		if abs(denom) <= 1e-12
		{
			if gap < 0
			{
				return 0, 0, .Missing;
			}
			continue;
		}
		t := gap/denom;
		if denom > 0
		{
			hi = min(hi, t);
		}
		else
		{
			lo = max(lo, t);
		}
		if lo > hi+tolerance
		{
			return 0, 0, .Missing;
		}
	}
	return lo, hi, .Present;
}

breach_penetrates :: proc(world: ^physics.World, fixed, moving: ^Breach_Leaf,
	direction: [3]f64, distance, tolerance: f64) -> (sim.Reference_State, physics.Status)
{
	center := breach_double(moving.pose.position)+distance*direction;
	pose := moving.pose;
	pose.position = {f32(center.x), f32(center.y), f32(center.z)};
	m, status := physics.collision_query(world, fixed.shape, fixed.pose, moving.shape, pose);
	if status == .Not_Found && m.kind == .Convex
	{
		return .Missing, .Ok;
	}
	if status != .Ok
	{
		return .Missing, status;
	}
	if m.kind == .Convex
	{
		for c in m.convex.contacts[:m.convex.count]
		{
			if f64(c.depth) > tolerance
			{
				return .Present, .Ok;
			}
		}
	}
	return .Missing, .Ok;
}

// convex translation overlap is an interval. the projected support bounds its end.
// a sibling still intersecting the finite opponent at that exit closes the local seam
breach_blocked_exit :: proc(world: ^physics.World, source, neighbor, moving: ^Breach_Leaf,
	outward: [3]f64, tolerance: f64) -> (sim.Reference_State, physics.Status)
{
	present, status := breach_penetrates(world, source, moving, outward, 0, tolerance);
	if present == .Missing || status != .Ok
	{
		return .Missing, status;
	}
	lo: f64;
	hi := breach_support(source, outward)+breach_support(moving, -outward)+2*tolerance;
	if hi <= tolerance
	{
		return .Missing, .Ok;
	}
	for _ in 0 ..< 32
	{
		if hi-lo <= tolerance
		{
			break;
		}
		mid := (hi+lo)/2;
		inside, probe := breach_penetrates(world, source, moving, outward, mid, tolerance);
		if probe != .Ok
		{
			return .Missing, probe;
		}
		if inside == .Present
		{
			lo = mid;
		}
		else
		{
			hi = mid;
		}
	}
	inside_lo, low_status := breach_penetrates(world, neighbor, moving, outward, lo, 2*tolerance);
	if inside_lo == .Missing || low_status != .Ok
	{
		return .Missing, low_status;
	}
	return breach_penetrates(world, neighbor, moving, outward, hi, 2*tolerance);
}

breach_covered_source :: proc(owner: ^Breach_Owner, target: ^Breach_Parent, opponents: []Breach_Leaf,
	source_index: int, witness, outward: [3]f64, tolerance, point_tolerance: f64) -> (sim.Reference_State, physics.Status)
{
	source := &target.leaves[source_index];
	for &neighbor, index in target.leaves
	{
		if index == source_index
		{
			continue;
		}
		entry, exit, intersecting := breach_line_interval(&neighbor, witness, outward, point_tolerance);
		if intersecting == .Missing || entry > point_tolerance || exit < 4*point_tolerance
		{
			continue;
		}
		// a witness strictly inside the sibling proves burial. at a
		// shared boundary, the finite opponent can still clear both leaves
		strict: sim.Reference_State = .Present;
		if neighbor.radius != 0
		{
			delta := witness-breach_double(neighbor.pose.position);
			limit := neighbor.radius-tolerance;
			strict = .Present if limit > 0 && breach_dot(delta, delta) < limit*limit else .Missing;
		}
		for plane in neighbor.planes
		{
			if breach_dot(plane.normal, witness) >= plane.offset-tolerance
			{
				strict = .Missing;
				break;
			}
		}
		if strict == .Present
		{
			return .Present, .Ok;
		}
		for &moving in opponents
		{
			blocked, status := breach_blocked_exit(&owner.world, source, &neighbor, &moving, outward, tolerance);
			if blocked == .Present || status != .Ok
			{
				return blocked, status;
			}
		}
	}
	return .Missing, .Ok;
}

breach_point_near_parent :: proc "contextless" (parent: ^Breach_Parent, point: [3]f64, reach: f64) -> sim.Reference_State
{
	for &leaf in parent.leaves
	{
		if point.x >= leaf.minimum.x-reach && point.y >= leaf.minimum.y-reach && point.z >= leaf.minimum.z-reach &&
			point.x <= leaf.maximum.x+reach && point.y <= leaf.maximum.y+reach && point.z <= leaf.maximum.z+reach
		{
			return .Present;
		}
	}
	return .Missing;
}

breach_anchor_quality :: proc(owner: ^Breach_Owner, target, opponent: ^Breach_Parent,
	point, outward: [3]f64, tolerance: f64, source: int = -1, producing_opponent: int = -1,
	point_error: f64 = 0) -> (Breach_Point_Quality, physics.Status)
{
	quality: Breach_Point_Quality = .Unresolved_Anchor;
	first, end := 0, len(target.leaves);
	opponents := opponent.leaves;
	if source >= 0
	{
		if source >= end || producing_opponent < 0 || producing_opponent >= len(opponents)
		{
			return {}, .Invalid_Description;
		}
		first, end = source, source+1;
		opponents = opponents[producing_opponent:producing_opponent+1];
	}
	for index in first ..< end
	{
		leaf := &target.leaves[index];
		_, exit, intersects := breach_line_interval(leaf, point, outward, tolerance);
		if intersects == .Missing || abs(exit) > 4*tolerance
		{
			continue;
		}
		_, actual_exit, actual := breach_line_interval(leaf, point, outward, 0);
		witness := point+actual_exit*outward if actual == .Present else point;
		point_tolerance := tolerance;
		if source >= 0
		{
			point_tolerance = point_error+abs(actual_exit) if actual == .Present else point_error;
		}
		covered, status := breach_covered_source(owner, target, opponents, index, witness, outward, tolerance, point_tolerance);
		if status != .Ok || covered == .Missing
		{
			return .Exterior, status;
		}
		quality = .Buried;
	}
	return quality, .Ok;
}

breach_contact_quality :: proc(owner: ^Breach_Owner, a, b: ^Breach_Parent, c: physics.Solver_Contact_Point,
	column: [2]int = {-1, -1}) -> (Breach_Point_Quality, physics.Status)
{
	direction := breach_double(c.normal);
	point := breach_double(a.pose.position)+breach_double(c.offset_a);
	if !(abs(breach_dot(direction, direction)-1) <= 0.002) || !(abs(c.depth) <= core_math.F32_MAX) ||
		!(abs(point.x) <= core_math.F32_MAX && abs(point.y) <= core_math.F32_MAX && abs(point.z) <= core_math.F32_MAX) ||
		!(abs(c.normal_impulse) <= core_math.F32_MAX)
	{
		return {}, .Invalid_Description;
	}
	tolerance := 8*f64(core_math.F32_EPSILON)*max(1.0, abs(point.x), abs(point.y), abs(point.z));
	reach := abs(f64(c.depth))+2*tolerance;
	if breach_point_near_parent(a, point, reach) == .Missing && breach_point_near_parent(b, point, reach) == .Missing
	{
		return .Outside_Geometry, .Ok;
	}
	direction /= core_math.sqrt(breach_dot(direction, direction));
	if column[0] >= 0 && column[1] >= 0
	{
		// the finite patch stores the B endpoint. its signed depth reaches
		// the corresponding A endpoint on the same axis
		anchor_a := point-f64(c.depth)*direction;
		// only the pair-relative offset and depth are rounded to Float32.
		// world-space padding here would confuse gaps with covered seams
		local := breach_double(c.offset_a);
		point_error := 8*f64(core_math.F32_EPSILON)*(abs(local.x)+abs(local.y)+abs(local.z)+abs(f64(c.depth)))+
			16*core_math.F64_EPSILON*max(1.0, abs(point.x), abs(point.y), abs(point.z));
		qa, status_a := breach_anchor_quality(owner, a, b, anchor_a, -direction, tolerance, column[0], column[1], point_error);
		qb, status_b := breach_anchor_quality(owner, b, a, point, direction, tolerance, column[1], column[0], point_error);
		if status_a != .Ok || status_b != .Ok
		{
			return {}, status_a if status_a != .Ok else status_b;
		}
		if qa == .Buried || qb == .Buried
		{
			return .Buried, .Ok;
		}
		return .Exterior if qa == .Exterior && qb == .Exterior else .Unresolved_Anchor, .Ok;
	}
	// the stored solver offset belongs to one contact anchor. a union
	// recovery can move the other witness tangentially as well as along the
	// normal, so signed depth cannot reconstruct its position
	qa, status := breach_anchor_quality(owner, a, b, point, -direction, tolerance);
	if status != .Ok
	{
		return qa, status;
	}
	qb, status_b := breach_anchor_quality(owner, b, a, point, direction, tolerance);
	if status_b != .Ok || qa == .Unresolved_Anchor
	{
		return qb, status_b;
	}
	if qb == .Unresolved_Anchor || qa == qb
	{
		return qa, .Ok;
	}
	return .Unresolved_Anchor, .Ok;
}

breach_observe_region :: proc(owner: ^Breach_Owner, a, b: ^Breach_Parent, pair: sim.Collidable_Pair,
	handle: physics.Constraint_Handle, provenance: ^sim.Contact_Region_Provenance,
	record: ^Breach_Region_Record) -> (collections.Comparison_Status, physics.Status)
{
	data, status := physics.solver_contact_data(&owner.world, handle);
	count: int = int(data.contact_count);
	if status != .Ok || count < 1 || count > sim.MAXIMUM_MANIFOLD_CONTACT_COUNT ||
		data.pair_a != pair.a || data.pair_b != pair.b || data.material != physics.contact_material_default()
	{
		return .Different, .Invalid_Description;
	}
	leaves: [2]int;
	clipped: u8;
	if provenance != nil
	{
		leaves = {provenance.key.leaf_a, provenance.key.leaf_b};
		for key, index in provenance.points[:count]
		{
			if key.kind == .Clipped || key.kind == .Interior_Section
			{
				clipped |= 1 << u8(index);
			}
		}
	}
	comparison: collections.Comparison_Status = .Equal;
	if record.count != count || record.points != data.contacts || record.leaves != leaves || record.clipped != clipped
	{
		comparison = .Different;
		next: Breach_Region_Record = {count=count, points=data.contacts, leaves=leaves, clipped=clipped};
		for point, index in data.contacts[:count]
		{
			column: [2]int = leaves if (clipped & (1 << u8(index))) != 0 else {-1, -1};
			quality, geometry := breach_contact_quality(owner, a, b, point, column);
			if geometry != .Ok
			{
				return .Different, geometry;
			}
			switch quality
			{
			case .Exterior:
			case .Buried: next.buried_points += 1;
			case .Outside_Geometry: next.outside_points += 1;
			case .Unresolved_Anchor: next.unresolved_points += 1;
			}
		}
		record^ = next;
	}
	owner.last_points += count;
	owner.buried_points += record.buried_points;
	owner.outside_points += record.outside_points;
	if len(a.leaves) > 1 || len(b.leaves) > 1
	{
		owner.checked_compound_points += count-record.unresolved_points;
		owner.unresolved_compound_points += record.unresolved_points;
	}
	return comparison, .Ok;
}

breach_observe :: proc(run: ^Run) -> (Breach_Point_Quality, physics.Status)
{
	owner := &run.breach;
	run.last_pairs, run.last_manifolds = 0, 0;
	owner.last_points, owner.buried_points, owner.outside_points = 0, 0, 0;
	owner.checked_compound_points, owner.unresolved_compound_points = 0, 0;
	owner.seam_contacts, owner.seam_buried, owner.last_regions = 0, 0, 0;
	defer
	{
		if owner.unresolved_compound_points > 0
		{
			owner.max_unresolved_compound_points = max(owner.max_unresolved_compound_points, owner.unresolved_compound_points);
			if owner.first_unresolved_call == 0
			{
				owner.first_unresolved_call = run.frame_index+1;
			}
		}
	}
	input := owner.input;
	if run.frame_index == 0 && breach_import_matches(run) == .Different
	{
		return {}, .Invalid_Description;
	}
	for body in input.bodies
	{
		location, status := sim.bodies_resolve(&run.simulation.bodies, body.handle);
		if status != .Ok || (location.set_index == 0) != (body.set == 0)
		{
			return {}, .Invalid_Description;
		}
		actual, read := physics.body_get(&owner.world, body.handle);
		expected := body.state;
		expected.collidable.shape = owner.shapes[expected.collidable.shape.packed].handle;
		if read != .Ok || actual != expected
		{
			return {}, .Invalid_Description;
		}
		set := &run.simulation.bodies.sets.memory[location.set_index];
		collidable := &set.collidables.memory[location.index];
		if collidable.speculative_margin != body.margin
		{
			return {}, .Invalid_Description;
		}
		tree := &run.simulation.broad_phase.active_tree if body.set == 0 else &run.simulation.broad_phase.static_tree;
		bounds, found := sim.tree_get_leaf_bounds(tree, int(collidable.broad_phase_index));
		if found != .Ok || bounds.min != body.bounds.min || bounds.max != body.bounds.max
		{
			return {}, .Invalid_Description;
		}
	}
	for &flag in run.seen
	{
		flag = 0;
	}
	for count, worker in run.pairs.counts
	{
		for key in run.pairs.keys[worker*run.pairs.capacity:worker*run.pairs.capacity+count]
		{
			slot, exists := slice.binary_search(input.pairs, key);
			if !exists || run.seen[slot] != 0
			{
				return {}, .Invalid_Description;
			}
			run.seen[slot] = 1;
			run.last_pairs += 1;
		}
	}
	if run.last_pairs != len(input.pairs)
	{
		return {}, .Invalid_Description;
	}
	cache := &run.simulation.narrow_phase.pair_cache;
	run.last_manifolds = cache.mapping.count;
	for index in 0 ..< cache.mapping.count
	{
		pair := cache.mapping.keys.memory[index];
		key := pair_key(pair.a, pair.b);
		slot, exists := slice.binary_search(input.pairs, key);
		if !exists || run.seen[slot] != 1
		{
			return {}, .Invalid_Description;
		}
		run.seen[slot] = 2;
		a, b := breach_parent(owner, pair.a), breach_parent(owner, pair.b);
		if a == nil || b == nil
		{
			return {}, .Invalid_Description;
		}
		primary: sim.Constraint_Cache = cache.mapping.values.memory[index];
		regions: int = sim.pair_cache_constraint_count(cache, pair);
		record: ^Breach_Contact_Record = &owner.records[slot];
		old_extra: int = record.extra_count;
		next_extra: int = regions-1;
		different: collections.Comparison_Status = .Different if record.pair != pair || old_extra != next_extra else .Equal;
		if next_extra > max(int)/size_of(Breach_Region_Record)
		{
			return {}, .Capacity_Missing;
		}
		if next_extra > len(record.extra)
		{
			capacity: int = max(next_extra, len(record.extra) + min(len(record.extra), max(int)/size_of(Breach_Region_Record)-len(record.extra)));
			extra, allocation := make([]Breach_Region_Record, capacity);
			if allocation != nil
			{
				return {}, .Capacity_Missing;
			}
			if old_extra != 0
			{
				intrinsics.mem_copy_non_overlapping(raw_data(extra), raw_data(record.extra), old_extra*size_of(Breach_Region_Record));
			}
			delete(record.extra);
			record.extra = extra;
		}
		for &retired in record.extra[min(next_extra, old_extra):old_extra]
		{
			retired = {};
		}
		record.extra_count, record.pair = next_extra, pair;
		owner.last_regions += regions;
		for ordinal in 0 ..< regions
		{
			binding, found := sim.pair_cache_constraint_at(cache, pair, primary, ordinal);
			if found == .Missing
			{
				return {}, .Invalid_Description;
			}
			region: ^Breach_Region_Record = &record.primary if ordinal == 0 else &record.extra[ordinal-1];
			provenance := sim.pair_cache_constraint_region_provenance(cache, pair, primary, binding.constraint_handle);
			changed, status := breach_observe_region(owner, a, b, pair, binding.constraint_handle, provenance, region);
			if status != .Ok
			{
				return {}, status;
			}
			if changed == .Different
			{
				different = .Different;
			}
			if run.options.fixture == .Breach_Seam && key == pair_key({13}, {1<<30})
			{
				owner.seam_contacts += region.count;
				owner.seam_buried += region.buried_points;
			}
		}
		if different == .Different && run.frame_index != 0
		{
			owner.changed_manifolds += 1;
		}
	}
	for &record, slot in owner.records
	{
		if run.seen[slot] != 2 && record.count != 0
		{
			for &region in record.extra[:record.extra_count]
			{
				region = {};
			}
			record.pair, record.primary, record.extra_count = {}, {}, 0;
			owner.changed_manifolds += 1;
		}
	}
	if owner.checked_compound_points+owner.unresolved_compound_points == 0 ||
		(run.options.fixture == .Breach_Seam && owner.seam_contacts == 0)
	{
		return {}, .Invalid_Description;
	}
	if owner.outside_points != 0
	{
		return .Outside_Geometry, .Ok;
	}
	if owner.buried_points != 0
	{
		return .Buried, .Ok;
	}
	return .Unresolved_Anchor if owner.unresolved_compound_points != 0 else .Exterior, .Ok;
}

breach_print_observations :: proc(run: ^Run)
{
	owner := &run.breach;
	fmt.printfln("BREACH_COLLISION_OBSERVATION source_step=%d active=%d sleeping=%d unpruned_child_products=%d parents=%d manifolds=%d regions=%d points=%d checked_compound_anchors=%d unresolved_compound_anchors=%d buried=%d outside_geometry=%d seam_points=%d seam_buried=%d changed_manifolds=%d warmup_failures=%d max_unresolved_compound_anchors=%d first_unresolved_call=%d",
		owner.input.source_step, owner.awake, owner.sleeping, owner.unpruned_child_products, run.last_pairs, run.last_manifolds, owner.last_regions, owner.last_points, owner.checked_compound_points,
		owner.unresolved_compound_points, owner.buried_points, owner.outside_points, owner.seam_contacts, owner.seam_buried,
		owner.changed_manifolds, run.warmup_failures, owner.max_unresolved_compound_points, owner.first_unresolved_call);
	for &record in owner.records
	{
		for ordinal in 0 ..< record.extra_count+1
		{
			region: ^Breach_Region_Record = &record.primary if ordinal == 0 else &record.extra[ordinal-1];
			for point in region.points[:region.count]
			{
				fmt.printfln("BREACH_CONTACT a=%d b=%d feature=%d offset=%.9g,%.9g,%.9g normal=%.9g,%.9g,%.9g depth=%.9g",
					record.pair.a.packed, record.pair.b.packed, point.feature_id, point.offset_a.x, point.offset_a.y, point.offset_a.z,
					point.normal.x, point.normal.y, point.normal.z, point.depth);
			}
		}
	}
}
