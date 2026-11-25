package destruction_blast_cover

import "core:fmt"
import "core:os"
import collections "entasis:collections"
import physics "entasis:physics"

main :: proc()
{
	c: Case;
	status: physics.Status = case_create(&c);
	drop, released_fraction: [2]f64;
	accepted: collections.Presence_Status;
	for step: int = 0; step < STEPS && status == .Ok; step += 1
	{
		status = case_scripted_step(&c);
		if status == .Ok && c.tick == DECK_CHECK_TICK
		{
			drop, released_fraction, status = case_deck_displacement(&c);
			if status == .Ok
			{
				accepted = case_decks_displaced(drop, released_fraction);
			}
		}
	}
	if status == .Ok
	{
		fmt.printfln("Blast and Cover: ticks=%d blasts=%d successful=%d releases=%d exposed_impulses=%d sheltered_impulses=%d deck_drop=%v released_fraction=%v",
			c.tick, c.operation_count, c.successful_member_count, c.support_release_count, c.impulse_count[1], c.impulse_count[2], drop, released_fraction);
		if accepted == .Missing
		{
			status = .Invalid_Description;
		}
	}
	cleanup: physics.Status = case_destroy(&c);
	if status != .Ok || cleanup != .Ok
	{
		fmt.eprintfln("DESTRUCTION_BLAST_COVER_FAILED status=%v cleanup=%v", status, cleanup);
		os.exit(2);
	}
}
