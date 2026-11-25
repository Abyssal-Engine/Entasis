package destruction_citadel

import "core:fmt"
import "core:os"
import physics "entasis:physics"

main :: proc ()
{
	c: ^Case = new(Case);
	if c == nil
	{
		fmt.eprintln("DESTRUCTION_CITADEL_FAILED allocation");
		os.exit(1);
	}
	status: physics.Status = case_create(c);
	for status == .Ok && c.tick < STEPS
	{
		status = case_step(c);
	}
	operation: string = c.operation;
	fmt.printf("Citadel Fall: steps=%d impact_tick=%d impact_impulse=%.3f cuts=%d leaves=%d damaged_roots=%d\n",
		c.tick, c.impact_tick, c.impact_impulse, c.cut_count, c.current_leaf_count, c.impacted_root_count);
	cleanup: physics.Status = case_destroy(c);
	if status != .Ok || cleanup != .Ok
	{
		fmt.eprintf("DESTRUCTION_CITADEL_FAILED status=%v operation=%s cleanup=%v cleanup_operation=%s\n",
			status, operation, cleanup, c.operation);
		os.exit(1);
	}
	free(c);
	fmt.println("DESTRUCTION_CITADEL_OK");
}
