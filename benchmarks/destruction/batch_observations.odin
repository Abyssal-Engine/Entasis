package destruction_benchmark

import "core:math"
import "core:mem"
import cooking "entasis:cooking"
import physics "entasis:physics"

// observe generated geometry, mass/center, all six inertia terms and momentum
// after the joined commit. numeric body/token reuse does not enter the digest
batch_validate :: proc (work: ^Batch_Work, sample: ^Batch_Sample) -> physics.Status
{
	digest: u64 = 1469598103934665603;
	for before, index in work.before
	{
		expected: [10]f64 = representative_moments(before, before.pose.position);
		actual: [10]f64;
		tensor: [6]f64;
		expected_tensor: [6]f64 = fixed_tensor(before.local_inertia.inverse_inertia_tensor);
		for body, side in work.children[index]
		{
			state: physics.Body_State;
			status: physics.Status;
			state, status = physics.body_get(&work.world, body);
			if status != .Ok
			{
				return status;
			}
			hull: ^cooking.Cooked_Hull = batch_native_hull(work, index, side);
			if cooking.cooked_hull_validate(hull) != .Ok
			{
				return .Invalid_Description;
			}
			moments: [10]f64 = representative_moments(state, before.pose.position);
			for value, component in moments
			{
				actual[component] += value;
			}
			mass: f64 = 1 / f64(state.local_inertia.inverse_mass);
			x, y, z: f64 = f64(hull.center.x), f64(hull.center.y), f64(hull.center.z);
			parallel: [6]f64 = {y * y + z * z, -x * y, x * x + z * z, -x * z, -y * z, x * x + y * y};
			local: [6]f64 = fixed_tensor(state.local_inertia.inverse_inertia_tensor);
			for value, component in local
			{
				tensor[component] += value + mass * parallel[component];
			}
			fixed_digest_hull(&digest, hull);
			fixed_digest_bytes(&digest, mem.slice_to_bytes(mem.slice_ptr(&state.pose, 1)));
			fixed_digest_bytes(&digest, mem.slice_to_bytes(mem.slice_ptr(&state.velocity, 1)));
			fixed_digest_bytes(&digest, mem.slice_to_bytes(mem.slice_ptr(&state.local_inertia, 1)));
			// rigid velocity at the displaced center must match the original body
			r: physics.Vector3 = {state.pose.position.x - before.pose.position.x,
				state.pose.position.y - before.pose.position.y, state.pose.position.z - before.pose.position.z};
			w: physics.Vector3 = before.velocity.angular;
			velocity: [3]f64 = {f64(before.velocity.linear.x + w.y * r.z - w.z * r.y),
				f64(before.velocity.linear.y + w.z * r.x - w.x * r.z),
				f64(before.velocity.linear.z + w.x * r.y - w.y * r.x)};
			linear: [3]f64 = {f64(state.velocity.linear.x), f64(state.velocity.linear.y), f64(state.velocity.linear.z)};
			for value, axis in linear
			{
				error: f64 = abs(value - velocity[axis]);
				sample.maximum_motion_error = max(sample.maximum_motion_error, error);
				if math.is_nan(error) || math.is_inf(error) || error > 3e-5
				{
					return .Invalid_Description;
				}
			}
			if state.velocity.angular != before.velocity.angular
			{
				return .Invalid_Description;
			}
		}
		for value, component in tensor
		{
			error: f64 = abs(value - expected_tensor[component]) / max(1, abs(expected_tensor[component]));
			if math.is_nan(error) || math.is_inf(error) || error > 2e-4
			{
				return .Invalid_Description;
			}
			sample.maximum_tensor_error = max(sample.maximum_tensor_error, error);
		}
		for value, component in actual
		{
			error: f64 = abs(value - expected[component]) / max(1, abs(expected[component]));
			if math.is_nan(error) || math.is_inf(error) || error > (2e-4 if component < 4 else 3e-5)
			{
				return .Invalid_Description;
			}
			if component == 0
			{
				sample.maximum_mass_error = max(sample.maximum_mass_error, error);
			}
			else if component < 4
			{
				sample.maximum_center_error = max(sample.maximum_center_error, error);
			}
			else
			{
				sample.maximum_motion_error = max(sample.maximum_motion_error, error);
			}
		}
	}
	if sample.digest != 0 && sample.digest != digest
	{
		return .Invalid_Description;
	}
	sample.digest = digest;
	return .Ok;
}
