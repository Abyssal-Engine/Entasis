// body-backed support policy. World tags are immutable roots. bonds are paths
package destruction

import physics "entasis:physics"

import simulation "entasis:internal/simulation"

// Fixed uses an immobile kinematic Body_Handle, not a native Static_Handle.
// Kinematic keeps the instantaneous rigid motion. the application owns its
// subsequent trajectory, including rotating-platform motion of separate pieces.
// select the policy at asset-instance physical preparation, not by guessing mass
Anchor_Policy :: enum u8
{
	Reject_Anchored,
	Fixed,
	Kinematic,
}

External_Constraint_Policy :: enum u8
{
	Reject_Connected,
	Detach_And_Report,
}

Parent_Activation_Policy :: enum u8
{
	Require_Active,
	Wake_Before_Remove,
}

@(private)
Anchor_Awake_Exclusion :: struct
{
	bodies: ^simulation.Bodies,
	set_index: i32,
}

@(private)
anchor_awaken_allow_neighbor :: proc "contextless" (
	user_context: rawptr, body: physics.Body_Handle,
) -> simulation.Collision_Testing_State
{
	exclusion: ^Anchor_Awake_Exclusion = (^Anchor_Awake_Exclusion)(user_context);
	location, status := simulation.bodies_resolve(exclusion.bodies, body);
	return .Reject if status == .Ok && location.set_index == exclusion.set_index else .Allow;
}

// called only after target identity and complete output admission in commit.
// an inactive source keeps its entire sleeping island out of the native overlap
// wake. failure may leave awakened neighbors or grown capacity
anchor_awaken_overlaps :: proc (world: ^physics.World, parent: physics.Body_Handle) -> physics.Status
{
	when simulation.PRECISION_MODE == .Double_Coordinates
	{
		return simulation.Physics_Status.Invalid_Argument;
	}
	else
	{
		bounds: physics.Bounding_Box;
		status: physics.Status;
		bounds, status = physics.body_bounds(world, parent);
		if status != .Ok
		{
			return status;
		}
		simulation_value: ^physics.Simulation;
		simulation_value, status = physics.world_borrow_simulation(world);
		if status != .Ok
		{
			return status;
		}
		location: simulation.Body_Memory_Location;
		location, status = simulation.bodies_resolve(&simulation_value.bodies, parent);
		if status != .Ok
		{
			return status;
		}
		if location.set_index != simulation.BODIES_ACTIVE_SET_INDEX
		{
			exclusion: Anchor_Awake_Exclusion = {bodies=&simulation_value.bodies, set_index=location.set_index};
			return simulation.simulation_awaken_inactive_bodies_in_bounds_filtered(
				simulation_value, bounds, anchor_awaken_allow_neighbor, &exclusion);
		}
		return simulation.simulation_awaken_inactive_bodies_in_bounds_filtered(simulation_value, bounds, nil, nil);
	}
}
