package physics_visuals

import "base:intrinsics"
import "core:log"
import "core:testing"
import assets "entasis_examples:showcases/destruction_assets"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import destruction "entasis:destruction"
import math "entasis:math"
import physics "entasis:physics"

connectivity_test_pressure_regions :: proc(c: ^connectivity.Case, payload, deck: physics.Body_Handle) -> []physics.Solver_Contact_Data
{
	for &event, index in c.contact_events[:c.contact_count]
	{
		data: ^physics.Solver_Contact_Data = &event.contact_data;
		if event.kind == .Persist && .Solver_Data_Available in event.flags && data.body_count == 2 &&
			((data.body_handles[0] == payload && data.body_handles[1] == deck) ||
			 (data.body_handles[0] == deck && data.body_handles[1] == payload))
		{
			root: connectivity.Impact_Root = c.impact_roots[index];
			return c.impact_regions[root.first_region:root.end_region];
		}
	}
	return nil;
}

connectivity_test_pair_pressure :: proc(c: ^connectivity.Case, payload, deck: physics.Body_Handle) -> f32
{
	pressure: f32;
	for &data in connectivity_test_pressure_regions(c, payload, deck)
	{
		for point in data.contacts[:int(data.contact_count)]
		{
			if point.depth > 0
			{
				pressure += point.normal_impulse;
			}
		}
	}
	return pressure;
}

connectivity_test_split_pressure :: proc(t: ^testing.T, c: ^connectivity.Case, payload, deck: physics.Body_Handle, seam: destruction.Bond_ID)
{
	regions := connectivity_test_pressure_regions(c, payload, deck);
	if !testing.expect(t, len(regions) > 0)
	{
		return;
	}
	combined: [1]physics.Solver_Contact_Data = {regions[0]};
	combined[0].contact_count = 0;
	for &region in regions
	{
		for point in region.contacts[:region.contact_count]
		{
			if point.depth > 0 && combined[0].contact_count < 2
			{
				combined[0].contacts[combined[0].contact_count] = point;
				combined[0].contact_count += 1;
			}
		}
	}
	if !testing.expect_value(t, int(combined[0].contact_count), 2)
	{
		return;
	}
	for &motion in c.motions[:c.motion_count]
	{
		if motion.body == payload || motion.body == deck
		{
			motion.velocity = {};
		}
	}
	damage: [4]f32;
	for total, trial in ([4]f32{60, 80, 2048, 4096})
	{
		combined[0].contacts[0].normal_impulse, combined[0].contacts[1].normal_impulse = total/2, total/2;
		split: [2]physics.Solver_Contact_Data = {combined[0], combined[0]};
		split[0].contact_count, split[1].contact_count = 1, 1;
		split[1].contacts[0] = combined[0].contacts[1];
		pressure: [2]f32;
		intrinsics.mem_zero(raw_data(c.impact_damage), c.bond_count*size_of(f32));
		if !testing.expect_value(t, connectivity.case_masonry_contact_impacts(c, .Persist, combined[:], pressure[:]), physics.Status.Ok)
		{
			return;
		}
		damage[trial] = c.impact_damage[seam];
		intrinsics.mem_zero(raw_data(c.impact_damage), c.bond_count*size_of(f32));
		if !testing.expect_value(t, connectivity.case_masonry_contact_impacts(c, .Persist, split[:], pressure[:]), physics.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, c.impact_damage[seam], damage[trial]);
	}
	testing.expect_value(t, damage[0], f32(0));
	testing.expect(t, damage[1] > 0 && damage[2] > damage[1]);
	testing.expect_value(t, damage[3], damage[2]);
	// move the same loaded point behind an unloaded representative and retain its mortar damage
	combined[0].contacts[0].normal_impulse, combined[0].contacts[1].normal_impulse = 0, 80;
	split: [2]physics.Solver_Contact_Data = {combined[0], combined[0]};
	split[0].contact_count, split[1].contact_count = 1, 1;
	split[1].contacts[0] = combined[0].contacts[1];
	pressure: [2]f32;
	intrinsics.mem_zero(raw_data(c.impact_damage), c.bond_count*size_of(f32));
	testing.expect_value(t, connectivity.case_masonry_contact_impacts(c, .Persist, split[:1], pressure[:1]), physics.Status.Ok);
	testing.expect_value(t, c.impact_damage[seam], f32(0));
	testing.expect_value(t, connectivity.case_masonry_contact_impacts(c, .Persist, combined[:], pressure[:]), physics.Status.Ok);
	loaded: f32 = c.impact_damage[seam];
	testing.expect(t, loaded > 0);
	intrinsics.mem_zero(raw_data(c.impact_damage), c.bond_count*size_of(f32));
	testing.expect_value(t, connectivity.case_masonry_contact_impacts(c, .Persist, split[:], pressure[:]), physics.Status.Ok);
	testing.expect_value(t, pressure, [2]f32{0, 80});
	testing.expect_value(t, c.impact_damage[seam], loaded);
	connectivity_test_regional_projectile_loads(t, c, payload, combined[0]);
}

connectivity_test_regional_projectile_loads :: proc(t: ^testing.T, c: ^connectivity.Case, body: physics.Body_Handle, base: physics.Solver_Contact_Data)
{
	for &motion in c.motions[:c.motion_count]
	{
		if motion.body == body
		{
			motion.velocity.linear = {-4, -4, 0};
		}
	}
	projectile: connectivity.Projectile = {body=body};
	regions: [2]physics.Solver_Contact_Data = {base, base};
	regions[0].contact_count, regions[1].contact_count = 1, 1;
	regions[1].contacts[0] = base.contacts[1];
	sign: f32 = 1 if base.body_handles[0] == body else -1;
	regions[0].contacts[0].normal = {sign, 0, 0};
	regions[1].contacts[0].normal = {0, sign, 0};
	regions[0].contacts[0].normal_impulse, regions[1].contacts[0].normal_impulse = 20, 30;
	loads: [2]connectivity.Shot_Reaction;
	best: connectivity.Shot_Contact;
	count, status := connectivity.case_projectile_contact(c, &projectile, {}, regions[:], {200, 200, 0}, &best, loads[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, count, 2);
	testing.expect_value(t, best.impulse, f32(30));
	testing.expect_value(t, loads[0].impulse.x, f32(-20));
	testing.expect_value(t, loads[1].impulse.y, f32(-30));
	regions[0].contacts[0].normal_impulse = 0;
	best = {};
	count, status = connectivity.case_projectile_contact(c, &projectile, {}, regions[:], {200, 200, 0}, &best, loads[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, best.impulse, f32(30));
	testing.expect_value(t, loads[0].impulse, physics.Vector3{0, -30, 0});
	regions[0].contacts[0].normal_impulse = 20;
	regions[1].contacts[0].normal = regions[0].contacts[0].normal;
	best = {};
	count, status = connectivity.case_projectile_contact(c, &projectile, {}, regions[:], {200, 0, 0}, &best, loads[:]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, count, 1);
	testing.expect_value(t, best.impulse, f32(200));
	testing.expect_value(t, loads[0].impulse.x, f32(-200));
}

connectivity_test_sleeping_pressure :: proc(t: ^testing.T)
{
	c: ^connectivity.Case = new(connectivity.Case);
	defer free(c);
	defer testing.expect_value(t, connectivity.case_destroy(c), physics.Status.Ok);
	if !testing.expect_value(t, connectivity.case_create(c), physics.Status.Ok)
	{
		return;
	}

	// keep the seam between two adjacent center roadway stones and free that bonded pair
	left, right :: destruction.Chunk_ID(44), destruction.Chunk_ID(45);
	seam: destruction.Bond_ID = destruction.Bond_ID(-1);
	commands: [assets.BRIDGE_BOND_COUNT]destruction.Session_Damage;
	count: int;
	for bond, index in assets.BRIDGE_BONDS
	{
		a_selected: bool = bond.a == left || bond.a == right;
		b_selected: bool = bond.b == left || bond.b == right;
		if a_selected && b_selected
		{
			seam = destruction.Bond_ID(index);
		}
		else if a_selected != b_selected
		{
			commands[count] = {bond=destruction.Bond_ID(index), amount=bond.strength};
			count += 1;
		}
	}
	if !testing.expect(t, seam >= 0 && count > 0) ||
		!testing.expect_value(t, connectivity.case_apply_damage(c, c.root, commands[:count]), physics.Status.Ok)
	{
		return;
	}
	token: destruction.Fracture_Token = c.member_tokens[left];
	payload: physics.Body_Handle = c.member_bodies[left];
	deck: physics.Body_Handle = c.member_bodies[assets.BRIDGE_BEARINGS[0]];
	object, object_status := destruction.session_resolve(&c.session, token);
	state, state_status := physics.body_get(&c.world, payload);
	if !testing.expect_value(t, object_status, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, state_status, physics.Status.Ok) ||
		!testing.expect(t, payload != deck && c.member_bodies[right] == payload && state.local_inertia.inverse_mass > 0)
	{
		return;
	}
	initial_health: f32 = object.cluster.instances[0].bond_health[seam];
	if !testing.expect(t, initial_health > 0)
	{
		return;
	}

	// rest the pair on the intact roadway at a different longitudinal location. increase
	// only its fixture mass and inertia to keep the real resting impulse above the mortar threshold
	bed, bed_status := connectivity.case_masonry_ray(c, physics.ray({2.0, 8, 0}, {0, -1, 0}, 4));
	bounds, bounds_status := physics.shape_bounds(&c.world, state.collidable.shape, state.pose.orientation);
	if !testing.expect_value(t, bed_status, physics.Status.Ok) || !testing.expect_value(t, bounds_status, physics.Status.Ok)
	{
		return;
	}
	state.pose.position = {bed.location.x, bed.location.y-bounds.min.y+0.001, bed.location.z};
	state.activity = physics.body_activity(0.01, 8);
	state.local_inertia.inverse_mass /= 96;
	state.local_inertia.inverse_inertia_tensor = math.symmetric3x3_scale(state.local_inertia.inverse_inertia_tensor, 1.0/96.0);
	if !testing.expect_value(t, physics.body_apply(&c.world, payload, state), physics.Status.Ok) ||
		!testing.expect_value(t, physics.body_set_activity(&c.world, deck, state.activity), physics.Status.Ok)
	{
		return;
	}

	// let the native solver establish and sleep the pair without spending the fixture's mortar
	sleeping_pressure: f32;
	for _ in 0 ..< 120
	{
		if !testing.expect_value(t, physics.world_step(&c.world, connectivity.TIMESTEP), physics.Status.Ok)
		{
			return;
		}
		written, _, drain_status := physics.contact_events_drain(&c.tracker, c.contact_events[:]);
		sleeping, sleep_status := physics.body_is_sleeping(&c.world, payload);
		if !testing.expect_value(t, drain_status, physics.Status.Ok) || !testing.expect_value(t, sleep_status, physics.Status.Ok)
		{
			return;
		}
		c.tick += 1;
		if sleeping
		{
			c.contact_count = written;
			if !testing.expect_value(t, connectivity.case_contact_regions(c), physics.Status.Ok)
			{
				return;
			}
			sleeping_pressure = connectivity_test_pair_pressure(c, payload, deck);
			break;
		}
	}
	if !testing.expectf(t, sleeping_pressure > connectivity.MORTAR_MINIMUM_IMPULSE,
		"sleeping roadway pressure=%f after %d steps", sleeping_pressure, c.tick)
	{
		return;
	}
	cuts: int = c.runtime_cut_count;
	for _ in 0 ..< 4
	{
		if !testing.expect_value(t, connectivity.case_step(c), physics.Status.Ok)
		{
			return;
		}
		sleeping, status := physics.body_is_sleeping(&c.world, payload);
		if !testing.expect_value(t, status, physics.Status.Ok) || !testing.expect(t, sleeping) ||
			!testing.expect_value(t, connectivity_test_pair_pressure(c, payload, deck), sleeping_pressure) ||
			!testing.expect_value(t, c.member_tokens[left], token)
		{
			return;
		}
		object, object_status = destruction.session_resolve(&c.session, token);
		if !testing.expect_value(t, object_status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, object.cluster.instances[0].bond_health[seam], initial_health) ||
			!testing.expect_value(t, c.runtime_cut_count, cuts)
		{
			return;
		}
	}
	if !testing.expect_value(t, physics.body_awaken(&c.world, payload), physics.Status.Ok) ||
		!testing.expect_value(t, connectivity.case_step(c), physics.Status.Ok)
	{
		return;
	}
	active_pressure: f32 = connectivity_test_pair_pressure(c, payload, deck);
	active, active_status := physics.body_is_active(&c.world, payload);
	object, object_status = destruction.session_resolve(&c.session, token);
	if !testing.expect_value(t, active_status, physics.Status.Ok) || !testing.expect(t, active) ||
		!testing.expectf(t, active_pressure > connectivity.MORTAR_MINIMUM_IMPULSE, "fresh roadway pressure=%f", active_pressure) ||
		!testing.expect_value(t, object_status, destruction.Session_Status.Ok)
	{
		return;
	}
	final_health: f32 = object.cluster.instances[0].bond_health[seam];
	testing.expectf(t, final_health < initial_health, "fresh roadway pressure=%f, mortar health %f -> %f",
		active_pressure, initial_health, final_health);
	connectivity_test_split_pressure(t, c, payload, deck, seam);
	log.infof("Watchtower sleeping roadway pressure=%f, fresh pressure=%f, mortar health %f -> %f", sleeping_pressure,
		active_pressure, initial_health, final_health);
}
