package collision_batching_tests

import core_math "core:math"
import "core:math/linalg"
import "core:testing"
import sim "entasis:internal/simulation"

boundary_expect_sat_clip :: proc(t: ^testing.T, before, slab: sim.Boundary_Interval, direction: [3]f64)
{
	axis := sim.Boundary_SAT_Axis{normal={1, 0, 0}, lo=slab.lo, hi=slab.hi};
	expected, actual := before, before;
	slope := linalg.dot(direction, axis.normal);
	if slope == 0
	{
		if slab.lo >= 0 || slab.hi <= 0
		{
			expected = {1, 0};
		}
	}
	else
	{
		first, last := slab.lo/slope, slab.hi/slope;
		expected.lo = max(expected.lo, min(first, last));
		expected.hi = min(expected.hi, max(first, last));
	}
	sim.boundary_sat_clip(&actual, direction, axis);
	for value, index in ([2]f64{actual.lo, actual.hi})
	{
		bound := expected.lo if index == 0 else expected.hi;
		testing.expectf(t, transmute(u64)value == transmute(u64)bound || (core_math.is_nan(value) && core_math.is_nan(bound)),
			"interval=%v slab=%v slope=%g expected=%v actual=%v", before, slab, slope, expected, actual);
	}
}

@(test)
compound_boundary_sat_clipping_matches_divided_endpoints :: proc(t: ^testing.T)
{
	tiny := transmute(f64)u64(1);
	negative_zero := transmute(f64)u64(0x8000000000000000);
	inf := core_math.inf_f64(1);
	for slope in ([7]f64{2, -2, 0, negative_zero, tiny, core_math.F64_MAX, core_math.nan_f64()})
	{
		direction := [3]f64{slope, 0, 0};
		boundary_expect_sat_clip(t, {-inf, inf}, {-2, 2}, direction);
		boundary_expect_sat_clip(t, {0, 1}, {-tiny, 4}, direction);
		boundary_expect_sat_clip(t, {-1, negative_zero}, {-4, tiny}, direction);
		boundary_expect_sat_clip(t, {0.25, 0.75}, {0.5, 1.5}, direction);
		boundary_expect_sat_clip(t, {-core_math.F64_MAX, core_math.F64_MAX}, {-2, 2}, direction);
		boundary_expect_sat_clip(t, {-2, 2}, {core_math.nan_f64(), 3}, direction);
	}
	seed := u32(0x75c19a07);
	for i in 0..<512
	{
		values: [5]f64;
		for &value in values
		{
			seed ~= seed << 13;
			seed ~= seed >> 17;
			seed ~= seed << 5;
			value = core_math.ldexp_f64(f64(seed)/2147483648.0-1, int(seed&31)-16);
		}
		before := sim.Boundary_Interval{min(values[0], values[1]), max(values[0], values[1])};
		slab := sim.Boundary_Interval{min(values[2], values[3]), max(values[2], values[3])};
		slope := values[4];
		if i%2 == 0
		{
			first, last := slope*before.lo, slope*before.hi;
			slab = {core_math.nextafter_f64(min(first, last), -inf), core_math.nextafter_f64(max(first, last), inf)};
		}
		boundary_expect_sat_clip(t, before, slab, {slope, 0, 0});
	}
}

@(test)
compound_boundary_translated_sat_matches_uncached :: proc(t: ^testing.T)
{
	boxes := [2]sim.Box{{half_width=0.91, half_height=0.53, half_length=0.72}, {half_width=0.47, half_height=0.85, half_length=0.39}};
	leaves: [2]sim.Boundary_Resolved_Leaf;
	for &item, i in leaves
	{
		item.leaf.view.shape = &boxes[i];
		item.leaf.view.pose.orientation = {w=1} if i == 0 else {z=0.38268343, w=0.9238795};
		item.leaf.type_id = sim.BOX_TYPE_ID;
		item.leaf.center = {34873.25, -53129.5, 0};
		item.leaf.resolved = &item;
	}
	direction := linalg.normalize([3]f64{3, -5, 2});
	moves := [2][3]f64{{0.010000003, -0.0030000001, 0.0175}, {-0.006000002, 0.018000001, 0.004}};
	for first in 0..<2
	{
		a, b := leaves[first].leaf, leaves[1-first].leaf;
		moved_a, moved_b := sim.boundary_translated(a, moves[first]), sim.boundary_translated(b, moves[1-first]);
		negative_b := b;
		negative_b.center.z = transmute(f64)u64(0x8000000000000000);
		for capacity in ([2]int{23, 64})
		{
			for initial, initial_index in ([3][2]sim.Compound_Boundary_Leaf{{a, b}, {moved_a, moved_b}, {a, negative_b}})
			{
				axes: [64]sim.Boundary_SAT_Axis;
				geometry := sim.Boundary_Geometry{available=axes[:capacity]};
				_ = sim.boundary_poly_interval(initial[0], initial[1], direction, 0, &geometry);
				entry, _ := sim.boundary_sat_lookup(&geometry, a.resolved, b.resolved);
				if !testing.expect(t, entry != nil)
				{
					return;
				}
				for poses in ([6][2]sim.Compound_Boundary_Leaf{{a, b}, {a, negative_b}, {moved_a, b},
					{a, moved_b}, {moved_a, moved_b}, {moved_a, negative_b}})
				{
					complete := sim.boundary_poly_interval(poses[0], poses[1], direction, 0, nil);
					for frontier in ([4]f64{0, complete.lo, complete.hi, core_math.nextafter_f64(complete.hi, core_math.inf_f64(1))})
					{
						expected := sim.boundary_poly_interval(poses[0], poses[1], direction, frontier, nil);
						actual := sim.boundary_poly_interval(poses[0], poses[1], direction, frontier, &geometry);
						testing.expectf(t, transmute(u64)actual.lo == transmute(u64)expected.lo && transmute(u64)actual.hi == transmute(u64)expected.hi,
							"order=%d capacity=%d initial pose=%d frontier=%g expected=%v actual=%v", first, capacity, initial_index, frontier, expected, actual);
					}
				}
				testing.expect_value(t, len(entry.translated_extents) != 0, capacity == len(axes));
			}
		}
	}
}

@(test)
compound_boundary_sat_storage_preserves_active_pairs :: proc(t: ^testing.T)
{
	box := sim.Box{half_width=0.5, half_height=0.5, half_length=0.5};
	leaves: [70]sim.Boundary_Resolved_Leaf;
	other: [1]sim.Boundary_Resolved_Leaf;
	for bank in ([2][]sim.Boundary_Resolved_Leaf{leaves[:], other[:]})
	{
		for &item, i in bank
		{
			item.leaf.view.shape = &box;
			item.leaf.view.pose.orientation = {w=1};
			item.leaf.type_id = sim.BOX_TYPE_ID;
			item.leaf.center = {f64(i)/512, 0, 0};
			item.leaf.ordinal = i;
			item.leaf.resolved = &item;
			item.minimum, item.maximum = {-0.5, -0.5, -0.5}, {0.5, 0.5, 0.5};
		}
	}
	axes: [1600]sim.Boundary_SAT_Axis;
	active: [len(leaves)]sim.Boundary_Active_Pair;
	geometry := sim.Boundary_Geometry{available=axes[:], active=active[:]};
	pair := sim.Compound_Boundary_Pair{
		a={type_id=sim.COMPOUND_TYPE_ID}, b={type_id=sim.BOX_TYPE_ID}, leaves_a=leaves[:], leaves_b=other[:], geometry=&geometry,
	};
	direction := [3]f64{1, 0, 0};
	moved := sim.boundary_translated(leaves[0].leaf, {0.025, 0, 0});
	_ = sim.boundary_poly_interval(moved, other[0].leaf, direction, 0, &geometry);
	first, _ := sim.boundary_sat_lookup(&geometry, &leaves[0], &other[0]);
	if !testing.expect(t, first != nil && sim.boundary_prepare_active(&pair) == .Ok) ||
		!testing.expect(t, geometry.active_state == .Ready && len(geometry.active) == len(leaves))
	{
		return;
	}
	// the earliest active descriptor remains usable after the later colliding
	// pairs and their translated extrema borrow more of the same backing store
	for i in ([3]int{0, 64, 69})
	{
		entry, _ := sim.boundary_sat_lookup(&geometry, &leaves[i], &other[0]);
		if !testing.expect(t, entry != nil && entry == geometry.active[i].sat && entry.a == &leaves[i] && entry.b == &other[0])
		{
			return;
		}
		current := sim.boundary_translated(leaves[i].leaf, {0.025, 0, 0});
		expected := sim.boundary_poly_interval(current, other[0].leaf, direction, 0, nil);
		actual := sim.boundary_poly_interval(current, other[0].leaf, direction, 0, &geometry);
		testing.expect_value(t, actual, expected);
	}
	testing.expect(t, geometry.active[0].sat == first);
	pair.fixed_a = &leaves[0].leaf;
	testing.expect_value(t, sim.boundary_incumbent_blocked(&pair, direction, 0.99), sim.Reference_State.Present);
	testing.expect_value(t, sim.boundary_incumbent_blocked(&pair, direction, 1), sim.Reference_State.Missing);

	// an axis run alone fits here. the full interval still streams when the
	// same scratch cannot hold its descriptor as well
	short_axes: [18]sim.Boundary_SAT_Axis;
	short := sim.Boundary_Geometry{available=short_axes[:]};
	expected := sim.boundary_poly_interval(moved, other[0].leaf, direction, 0, nil);
	actual := sim.boundary_poly_interval(moved, other[0].leaf, direction, 0, &short);
	entry, _ := sim.boundary_sat_lookup(&short, &leaves[0], &other[0]);
	testing.expect_value(t, actual, expected);
	testing.expect(t, entry == nil && len(short.available) == len(short_axes));
}
