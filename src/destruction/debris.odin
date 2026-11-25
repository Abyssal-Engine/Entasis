// opt-in retirement of explicitly selected mapped debris, never a World scan
package destruction

import simulation "entasis:internal/simulation"
import physics "entasis:physics"

Debris_Mode :: enum u8
{
	Retain,
	Expired_And_Sleeping,
	Expired,
}

// deleting simulated material is outside fracture's mass/momentum conservation.
// retain/Forbidden are the defaults. no automatic fallback, forced sleeping,
// sibling collision suppression or deletion of anchored/kinematic support
Debris_Mass_Loss :: enum u8
{
	Forbidden,
	Explicitly_Allowed,
}

Debris_Policy :: struct
{
	mode: Debris_Mode,
	mass_loss: Debris_Mass_Loss,
	minimum_age: u64,
}

Debris_State :: enum u8
{
	Empty,
	Live,
	Retiring,
	Cleanup_Pending,
	Retired,
	Faulted,
}

Debris_Status :: enum u8
{
	Ok,
	Invalid_Argument,
	Stale,
	In_Use,
	Retained,
	Not_Due,
	Not_Sleeping,
	Output_Full,
	Protected,
	Blocked,
	Cleanup_Pending,
	Already_Retired,
	Faulted,
}

// borrowed identity, not another deletion owner: Body_Map still owns the body/
// shape obligation. keep that map/backing/World alive. advance the authoritative
// Fracture_Token generation on replacement/reuse and revision on geometry change.
// supply that current token at retirement, never the saved token unconditionally.
// native numeric handles are not generations. rebinding a source map or externally
// recycling its bodies violates the map contract even if numeric handles match.
// do not reuse this record or its token while cleanup remains pending
Debris_Record :: struct
{
	mapping: ^Body_Map,
	world: physics.World,
	instance: Instance_ID,
	entries: []Component_Body,
	token: Fracture_Token,
	component: Component_ID,
	entry: Component_Body,
	physical_shape: physics.Shape_Handle,
	policy: Debris_Policy,
	born_tick: u64,
	material_mass: f64,
	state: Debris_State,
}

// pointer-free, once per actual body removal, even if later owned-shape cleanup
// is blocked. the map still carries that cleanup obligation. this mass is the
// reciprocal of the admitted body's f32 inverse mass at capture, not conserved
// material routed to another piece. application render/user IDs retire here too
Debris_Event :: struct
{
	token: Fracture_Token,
	instance: Instance_ID,
	component: Component_ID,
	body: physics.Body_Handle,
	tick: u64,
	material_mass: f64,
	reason: Debris_Mode,
}

Debris_Result :: struct
{
	status: Debris_Status,
	commit: Commit_Status,
	cause: physics.Status,
	emitted: i32,
}

// capture at publication (or another explicit owner phase). body-map ownership
// is stable but body descriptions can change later. retirement rechecks dynamic
// mass/shape so an application change cannot silently erase supported material
debris_capture :: proc "contextless" (
	world: ^physics.World, mapping: ^Body_Map, component: Component_ID,
	token: Fracture_Token, born_tick: u64, policy: Debris_Policy = {},
) -> (Debris_Record, Debris_Status)
{
	if world == nil || world^ == nil || mapping == nil || mapping.world != world^ ||
		token.generation == 0 || token.revision == 0 || component < 0 || int(component) >= len(mapping.entries)
	{
		return {}, .Invalid_Argument;
	}
	if mapping.state != .Ready
	{
		return {}, .In_Use;
	}
	if (policy.mode != .Retain && policy.mode != .Expired_And_Sleeping && policy.mode != .Expired) ||
		(policy.mass_loss != .Forbidden && policy.mass_loss != .Explicitly_Allowed) ||
		(policy.mode != .Retain && policy.mass_loss != .Explicitly_Allowed)
	{
		return {}, .Invalid_Argument;
	}
	entry: Component_Body = mapping.entries[int(component)];
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(world, entry.body);
	if status != .Ok
	{
		return {}, .Stale;
	}
	if simulation.constraint_positive_finite(body.local_inertia.inverse_mass) == .Missing
	{
		return {}, .Protected;
	}
	return {mapping=mapping, world=world^, instance=mapping.instance, entries=mapping.entries,
		token=token, component=component, entry=entry, physical_shape=body.collidable.shape, policy=policy, born_tick=born_tick,
		material_mass=1 / f64(body.local_inertia.inverse_mass), state=.Live}, .Ok;
}

// at most one caller-selected record per operation. call in bounded explicit
// caller order. unrelated sleepers/bodies/records are not scanned. a zero output
// slice defers physical removal without waking anything. default retain and age/
// sleep polling never mutate the World or its activity thresholds.
// once selected, Retiring remembers the decision across a blocked native retry.
// successful sleeping retirement awakens its native connected island first.
// native wake/reservation may allocate or persist after a later rejection.
// a Faulted native body-removal error requires diagnosis with further World
// mutation/stepping stopped. it is not a safe retry or a published retirement.
// external joints stay rejected by body_map_remove. remove/remap them explicitly.
// no stepping/reentry/other owner mutation may interleave with this call
debris_retire :: proc (
	world: ^physics.World, record: ^Debris_Record, current: Fracture_Token,
	tick: u64, events: []Debris_Event,
) -> Debris_Result
{
	if record == nil || record.state == .Empty || tick < record.born_tick
	{
		return {status=.Invalid_Argument};
	}
	if record.state == .Faulted
	{
		return {status=.Faulted};
	}
	if record.state == .Retired
	{
		return {status=.Already_Retired};
	}
	if fracture_token_matches(record.token, current) == .Missing
	{
		return {status=.Stale};
	}
	mapping: ^Body_Map = record.mapping;
	if world == nil || world^ == nil || world^ != record.world || mapping.world != record.world ||
		mapping.instance.generation != record.instance.generation || mapping.instance.slot != record.instance.slot ||
		len(mapping.entries) != len(record.entries) ||
		raw_data(mapping.entries) != raw_data(record.entries)
	{
		return {status=.Stale};
	}
	if mapping.state != .Ready
	{
		return {status=.In_Use};
	}
	entry: Component_Body = mapping.entries[int(record.component)];
	if entry.body != record.entry.body || entry.owned_shape != record.entry.owned_shape
	{
		return {status=.Stale};
	}
	if record.state == .Cleanup_Pending
	{
		cleanup: Commit_Status = body_map_remove(world, mapping, record.component);
		if cleanup != .Ok
		{
			return {status=.Cleanup_Pending, commit=cleanup};
		}
		record.entry = mapping.entries[int(record.component)];
		record.state = .Retired;
		return {status=.Ok, commit=.Ok};
	}
	if record.state == .Live
	{
		if record.policy.mode == .Retain
		{
			return {status=.Retained};
		}
		if tick - record.born_tick < record.policy.minimum_age
		{
			return {status=.Not_Due};
		}
		if record.policy.mode == .Expired_And_Sleeping
		{
			activation: physics.Body_Activation_State;
			status: physics.Status;
			activation, status = physics.body_activation_state(world, entry.body);
			if status != .Ok
			{
				return {status=.Stale, cause=status};
			}
			if activation != .Sleeping
			{
				return {status=.Not_Sleeping};
			}
		}
	}
	if len(events) == 0
	{
		return {status=.Output_Full};
	}
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(world, entry.body);
	if status != .Ok
	{
		return {status=.Stale, cause=status};
	}
	if simulation.constraint_positive_finite(body.local_inertia.inverse_mass) == .Missing ||
		1 / f64(body.local_inertia.inverse_mass) != record.material_mass || body.collidable.shape != record.physical_shape
	{
		return {status=.Protected};
	}
	// shape/mass edits require a new token and record. the physical shape may
	// be a borrowed cache hull rather than a private owned_shape obligation
	record.state = .Retiring;
	status = physics.body_awaken(world, entry.body);
	if status != .Ok
	{
		return {status=.Blocked, cause=status};
	}
	cleanup: Commit_Status = body_map_remove(world, mapping, record.component);
	if mapping.entries[int(record.component)].body != physics.body_handle_invalid()
	{
		if cleanup == .Cleanup_Blocked
		{
			// native body removal failed after its preflight. do not label an
			// unknown partially retired native state as an intact-parent retry
			record.state = .Faulted;
			return {status=.Faulted, commit=cleanup};
		}
		return {status=.Blocked, commit=cleanup};
	}
	events[0] = {token=record.token, instance=record.instance, component=record.component,
		body=entry.body, tick=tick, material_mass=record.material_mass, reason=record.policy.mode};
	record.entry = mapping.entries[int(record.component)];
	if cleanup != .Ok
	{
		record.state = .Cleanup_Pending;
		return {status=.Cleanup_Pending, commit=cleanup, emitted=1};
	}
	record.state = .Retired;
	return {status=.Ok, commit=.Ok, emitted=1};
}
