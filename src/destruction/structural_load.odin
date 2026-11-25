// directional engineering loads from a joined native constraint reaction
package destruction

import "core:math"
import physics "entasis:physics"

Structural_Load_Mode :: enum u8
{
	Tension,
	Compression,
	Shear,
}

Structural_Load_Status :: enum u8
{
	Ok,
	Unsolved,
	Stale,
	Invalid_Argument,
}

// normal points from endpoint a toward b in a's local frame. tensile force on
// a is positive along that normal. area and strength use consistent force/area
// units. the scene owns native constraints and removes failed ones while idle
Structural_Connection :: struct
{
	constraint: physics.Constraint_Handle,
	endpoints: [2]physics.Body_Handle,
	identities: [2]Fracture_Token,
	local_normal: physics.Vector3,
	area: f32,
	tensile_strength, compressive_strength, shear_strength: f32,
}

Structural_Load :: struct
{
	status: Structural_Load_Status,
	exceeded: bit_set[Structural_Load_Mode; u8],
	axial_stress, shear_stress: f64,
}

// world_normal is captured from endpoint a before the solved tick. the reaction
// is measured in that fixed frame. callers using this directional criterion must
// select one solver substep, since the native representative sample need not be
// the directional peak across multiple substeps. equality does not break a bond
structural_load_evaluate :: proc "contextless" (
	connection: Structural_Connection, reaction: physics.Joint_Reaction,
	step: u64, world_normal: physics.Vector3,
) -> Structural_Load
{
	if reaction.state != .Solved
	{
		return {status=.Unsolved};
	}
	if reaction.step != step
	{
		return {status=.Stale};
	}
	for value in ([4]f32{connection.area, connection.tensile_strength, connection.compressive_strength, connection.shear_strength})
	{
		if !(value > 0 && value <= math.F32_MAX)
		{
			return {status=.Invalid_Argument};
		}
	}
	normal: [3]f64 = {f64(world_normal.x), f64(world_normal.y), f64(world_normal.z)};
	length_squared: f64 = normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2];
	if !(abs(length_squared - 1) <= 1e-4) || reaction.sample.body_count < 1 || reaction.sample.body_count > 4 ||
		!(reaction.sample.substep_duration > 0 && reaction.sample.substep_duration <= math.F32_MAX)
	{
		return {status=.Invalid_Argument};
	}
	endpoint: int = -1;
	for index: int = 0; index < int(reaction.sample.body_count); index += 1
	{
		if reaction.sample.bodies[index] == connection.endpoints[0]
		{
			endpoint = index;
			break;
		}
	}
	if endpoint < 0
	{
		return {status=.Invalid_Argument};
	}
	force_value: physics.Vector3 = reaction.sample.forces[endpoint].linear;
	force: [3]f64 = {f64(force_value.x), f64(force_value.y), f64(force_value.z)};
	axial: f64;
	for value, index in force
	{
		if !(abs(value) <= f64(math.F32_MAX))
		{
			return {status=.Invalid_Argument};
		}
		axial += value * normal[index];
	}
	shear_squared: f64;
	for value, index in force
	{
		shear: f64 = value - axial * normal[index];
		shear_squared += shear * shear;
	}
	result: Structural_Load = {axial_stress=axial / f64(connection.area), shear_stress=math.sqrt(shear_squared) / f64(connection.area)};
	if result.axial_stress > f64(connection.tensile_strength)
	{
		result.exceeded += {.Tension};
	}
	if -result.axial_stress > f64(connection.compressive_strength)
	{
		result.exceeded += {.Compression};
	}
	if result.shear_stress > f64(connection.shear_strength)
	{
		result.exceeded += {.Shear};
	}
	return result;
}
