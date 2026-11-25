#+test
package native_overhead

import "core:testing"
import physics "entasis:physics"

@(test)
visual_native_mutation_observations :: proc(t: ^testing.T)
{
	owner: Owner;
	testing.expect_value(t, physics.world_init(&owner.world, world_description(2, 1, 0)), physics.Status.Ok);
	defer case_destroy(&owner);
	owner.body_descriptions = make([]physics.Body_Description, 2);
	owner.bodies = make([]physics.Body_Handle, 2);
	owner.static_descriptions = make([]physics.Static_Description, 1);
	owner.statics = make([]physics.Static_Handle, 1);
	owner.a = make([]physics.Body_Description, 2);
	owner.b = make([]physics.Body_Description, 2);
	shape, status := physics.shape_add(&owner.world, physics.sphere(0.25));
	testing.expect_value(t, status, physics.Status.Ok);
	owner.static_descriptions[0] = physics.static_body(shape, physics.pose({0, -10, 0}));
	for &description, index in owner.body_descriptions
	{
		description = physics.body_shapeless(shapeless_inertia(), physics.pose({f32(index), 0, 0}), {}, physics.body_activity(-1, 255));
		owner.a[index], owner.b[index] = description, description;
		owner.a[index].pose.position.y, owner.b[index].pose.position.y = 1, 2;
	}
	bodies, statics, body_status, static_status := create_batches(&owner);
	testing.expect_value(t, bodies, 2);
	testing.expect_value(t, statics, 1);
	testing.expect_value(t, body_status, physics.Status.Ok);
	testing.expect_value(t, static_status, physics.Status.Ok);
	for iteration in 0 ..< 2
	{
		applied, mutation_status := mutate(&owner, iteration);
		testing.expect_value(t, applied, 2);
		testing.expect_value(t, mutation_status, physics.Status.Ok);
		checksum, checksum_status := case_checksum(&owner, .Mutate);
		testing.expect_value(t, checksum_status, physics.Status.Ok);
		testing.expect_value(t, checksum, f64(iteration+1));
	}
}
