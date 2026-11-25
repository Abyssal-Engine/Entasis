package physics_visuals

import "core:fmt"
import "core:testing"
import physics "entasis:physics"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"

@(test)
visual_precision_breach_local_cuts_open_passage_and_recut_fragments :: proc(t: ^testing.T)
{
	c: precision_breach.Case;
	defer testing.expect_value(t, precision_breach.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, precision_breach.case_create(&c, 2), physics.Status.Ok)
	{
		return;
	}
	ray: physics.Ray = precision_breach.case_target_ray();
	filter: physics.Query_Filter = {include=physics.COLLIDABLE_KINEMATIC};
	initial, initial_status := physics.ray_cast_closest(&c.world, ray, filter);
	if !testing.expect_value(t, initial_status, physics.Status.Ok)
	{
		return;
	}
	chip, daylight: u64;
	for c.tick < 600 && c.probe_pass_tick == 0
	{
		if !testing.expect_value(t, precision_breach.case_scripted_step(&c), physics.Status.Ok)
		{
			return;
		}
		if chip == 0 && c.operation_count != 0
		{
			chip = c.tick;
			floor, floor_status := physics.ray_cast_closest(&c.world, ray, filter);
			shoulder, shoulder_status := physics.ray_cast_closest(&c.world, precision_breach.case_target_ray(0.24), filter);
			if !testing.expect_value(t, floor_status, physics.Status.Ok) || !testing.expect_value(t, shoulder_status, physics.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, c.probe_launch_count, 1);
			testing.expect_value(t, c.probe_pass_tick, u64(0));
			testing.expect(t, c.last_action_chips >= 3 && initial.t < floor.t && floor.location.z < precision_breach.PROBE_REAR_PLANE);
			testing.expect(t, abs(floor.t-shoulder.t) > 0.012 || floor.normal != shoulder.normal);
			visual_expect_runtime_caps(t, &c.session, c.tokens[:c.token_count]);
		}
		if chip != 0 && daylight == 0
		{
			_, sightline := physics.ray_cast_closest(&c.world, ray, filter);
			if sightline == .Not_Found
			{
				daylight = c.tick;
				probe, state := physics.body_get(&c.world, c.probe_body);
				if !testing.expect_value(t, state, physics.Status.Ok)
				{
					return;
				}
				origin: physics.Vector3 = {precision_breach.PROBE_ORIGIN.x, precision_breach.PROBE_CHANNEL_Y, -0.90};
				_, throat := physics.sweep_closest(&c.world, probe.collidable.shape, physics.pose(origin),
					physics.velocity({0, 0, 1}), 1.8, filter);
				testing.expectf(t, throat == .Ok, "daylight appears before the full ball width fits, sphere result=%v", throat);
			}
		}
	}
	fmt.printfln("Breach first chips=%d daylight=%d probe pass=%d native cuts=%d loose recuts=%d",
		chip, daylight, c.probe_pass_tick, c.successful_member_count, c.loose_recut_count);
	testing.expect(t, chip > 0 && chip <= 180 && daylight > chip && c.probe_pass_tick > daylight && c.probe_pass_tick <= 600);
	testing.expect(t, c.loose_recut_count > 0);
	_, unhit := physics.ray_cast_closest(&c.world, precision_breach.case_target_ray(-1.35), filter);
	testing.expect_value(t, unhit, physics.Status.Ok);
	visual_breach_off_axis(t);
	_ = visual_breach_struck_face(t);
	visual_breach_other_facets(t);
	visual_breach_protected_picks(t);
}

visual_breach_off_axis :: proc(t: ^testing.T)
{
	c: precision_breach.Case;
	defer testing.expect_value(t, precision_breach.case_destroy(&c), physics.Status.Ok);
	if !testing.expect_value(t, precision_breach.case_create(&c), physics.Status.Ok)
	{
		return;
	}
	offset: f32 = -1.30;
	filter: physics.Query_Filter = {include=physics.COLLIDABLE_KINEMATIC};
	_, before := physics.ray_cast_closest(&c.world, precision_breach.case_target_ray(offset), filter);
	if !testing.expect_value(t, before, physics.Status.Ok)
	{
		return;
	}
	lit: physics.Status = before;
	for aim, index in precision_breach.BREACH_DEMO_AIM
	{
		ray: physics.Ray = precision_breach.case_target_ray(offset+aim[0], precision_breach.PROBE_CHANNEL_Y+aim[1]);
		if index == 1 || index == 4 || index == 10 || index == 11
		{
			ray.origin.z = 6;
			ray.direction.z = -1;
		}
		status: physics.Status = precision_breach.case_hit(&c, ray);
		if !testing.expect(t, status == .Ok || status == .Not_Found) || visual_breach_advance(t, &c, 34) != .Ok
		{
			return;
		}
		_, lit = physics.ray_cast_closest(&c.world, precision_breach.case_target_ray(offset), filter);
		if lit == .Not_Found
		{
			break;
		}
	}
	_, original := physics.ray_cast_closest(&c.world, precision_breach.case_target_ray(), filter);
	testing.expect_value(t, lit, physics.Status.Not_Found);
	testing.expect_value(t, original, physics.Status.Ok);
}

visual_breach_advance :: proc(t: ^testing.T, c: ^precision_breach.Case, steps: int) -> physics.Status
{
	for _ in 0..<steps
	{
		status: physics.Status = precision_breach.case_step(c);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return status;
		}
	}
	return .Ok;
}
