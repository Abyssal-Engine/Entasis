package public_api_tests

import "core:testing"
import physics "entasis:physics"

@(test)
default_runtime_initializes_steps_and_disposes :: proc(t: ^testing.T)
{
	world: physics.World;
	description := small_world_description();
	if !testing.expect_value(
		t, physics.world_init(&world, description), physics.Status.Ok,
	)
	{
		return;
	}
	testing.expect_value(t, physics.world_step(&world, 1.0 / 60.0), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
	testing.expect_value(t, physics.world_destroy(&world), physics.Status.Disposed);
}
