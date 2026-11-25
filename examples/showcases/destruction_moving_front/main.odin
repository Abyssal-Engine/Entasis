package destruction_moving_front

import "core:fmt"
import "core:os"
import physics "entasis:physics"

main :: proc()
{
	c: Case;
	status: physics.Status = case_create(&c);
	first_chip, first_release, first_drop: u64;
	for step: int = 0; step < STEPS && status == .Ok; step += 1
	{
		status = case_scripted_step(&c);
		if first_chip == 0 && c.operation_count > 0
		{
			first_chip = c.tick;
		}
		if first_release == 0 && c.support_release_count > 0
		{
			first_release = c.tick;
		}
		if first_release > 0 && first_drop == 0 && case_deck_drop(&c) >= MINIMUM_DECK_DROP
		{
			first_drop = c.tick;
		}
	}
	if status == .Ok && (c.selected_deck != 1 || first_chip == 0 || first_chip > 180 || first_release <= first_chip ||
		first_drop < first_release || first_drop > 600)
	{
		status = .Invalid_Description;
	}
	fmt.printfln("Moving Destruction Front: ticks=%d cuts=%d bodies=%d releases=%d first_chip=%d first_release=%d deck_drop_tick=%d position=%.3f stop=%v material_limited=%v",
		c.tick, c.operation_count, c.token_count, c.support_release_count, first_chip, first_release, first_drop, c.front_position,
		c.stop, c.material_limited);
	cleanup: physics.Status = case_destroy(&c);
	if status != .Ok || cleanup != .Ok
	{
		fmt.eprintfln("DESTRUCTION_MOVING_FRONT_FAILED status=%v cleanup=%v", status, cleanup);
		os.exit(1);
	}
	fmt.println("DESTRUCTION_MOVING_FRONT_OK");
}
