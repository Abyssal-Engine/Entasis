package destruction_precision_breach

import "core:fmt"
import "core:os"
import physics "entasis:physics"

main :: proc()
{
	c: Case;
	status: physics.Status = case_create(&c);
	first_chip, daylight: u64;
	for step: int = 0; step < STEPS && status == .Ok; step += 1
	{
		before: int = c.operation_count;
		status = case_scripted_step(&c);
		if status == .Ok && c.operation_count > before
		{
			if first_chip == 0
			{
				first_chip = c.tick;
			}
			if daylight == 0
			{
				_, sightline := physics.ray_cast_closest(&c.world, case_target_ray(), {include=physics.COLLIDABLE_KINEMATIC});
				if sightline == .Not_Found
				{
					daylight = c.tick;
				}
			}
		}
	}
	fmt.printfln("Precision Breaching: ticks=%d hits=%d components=%d first_chip=%d daylight=%d probe_pass_tick=%d loose_recuts=%d",
		c.tick, c.operation_count, c.token_count, first_chip, daylight, c.probe_pass_tick, c.loose_recut_count);
	if status == .Ok && (first_chip == 0 || first_chip > 180 || daylight <= first_chip || c.probe_pass_tick <= daylight || c.probe_pass_tick > 600)
	{
		status = .Invalid_Description;
	}
	cleanup: physics.Status = case_destroy(&c);
	if status != .Ok || cleanup != .Ok
	{
		fmt.eprintfln("DESTRUCTION_PRECISION_BREACH_FAILED status=%v cleanup=%v", status, cleanup);
		os.exit(2);
	}
}
