package profiling_and_state_export

import "core:fmt"
import physics "entasis:physics"

main :: proc()
{
	owner: Case;
	defer case_destroy(&owner);
	if case_create(&owner) != .Ok
	{
		panic("profiling_and_state_export creation");
	}
	for _ in 0 ..< STEPS
	{
		if case_step(&owner) != .Ok
		{
			panic("profiling_and_state_export step");
		}
	}
	if case_check(&owner) != .Ok
	{
		panic("profile/state export");
	}
	fmt.println("profile stage:", physics.profile_stage_text(physics.Profile_Stage.Timestep),
		"ns:", owner.profile.stage_durations_nanoseconds[physics.Profile_Stage.Timestep], "state checksum:", owner.checksum);
}
