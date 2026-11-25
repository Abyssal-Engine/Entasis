// physical preparation only. no World, shape import, body mutation or impulses
package destruction

import math "entasis:math"
import memory "entasis:memory"

import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Split_Status :: enum u8
{
	Ok,
	No_Split,
	Invalid_Argument,
	Invalid_Asset,
	Stale_Instance,
	Invalid_Changes,
	Pending_Damage,
	Parent_Mismatch,
	Mass_Not_Representable,
	Capacity_Missing,
}

// one caller-backed immutable mass column per asset, shared by all instances.
// only support rows are readable. keep it and the referenced asset alive and
// unchanged until all readers finish. never shallow-copy to claim ownership
Split_Mass_Data :: struct
{
	asset: ^Asset,
	children: []physics.Compound_Mass_Child,
}

// cold preparation. asset_create owns geometry validation. this boundary additionally
// admits usable physical inertia. it never copies or modifies hull topology.
// failed preparation publishes no view. backing contents are then unspecified
split_mass_prepare :: proc "contextless" (
	asset: ^Asset, backing: []physics.Compound_Mass_Child,
) -> (Split_Mass_Data, Split_Status)
{
	if asset == nil || asset.state != .Ready
	{
		return {}, .Invalid_Asset;
	}
	if len(backing) < len(asset.chunks)
	{
		return {}, .Capacity_Missing;
	}
	for chunk, index in asset.chunks
	{
		if chunk.support != .Support
		{
			continue;
		}
		inertia: physics.Body_Inertia;
		status: physics.Status;
		inertia, status = simulation.convex_hull_inertia(&asset.shape_slots[int(chunk.shape_slot)].hull, 1);
		if status != .Ok || physics.compound_mass_tensor_validate(inertia.inverse_inertia_tensor) != .Ok
		{
			return {}, .Mass_Not_Representable;
		}
		tensor: physics.Symmetric3x3 = math.symmetric3x3_invert(inertia.inverse_inertia_tensor);
		tensor = math.symmetric3x3_scale(tensor, chunk.mass);
		tensor = math.symmetric3x3_rotation_sandwich(math.matrix3x3_from_quaternion(chunk.local_pose.orientation), tensor);
		if physics.compound_mass_tensor_validate(tensor) != .Ok
		{
			return {}, .Mass_Not_Representable;
		}
		backing[index] = {local_position=chunk.local_pose.position, mass=chunk.mass, inertia_tensor=tensor};
	}
	return {asset=asset, children=backing[:len(asset.chunks)]}, .Ok;
}

// all records are pointer-free. members name workspace.members, not borrowed
// instance ranges. body collidable policy/activity are copied from the parent.
// its shape is invalidated until shape_stage_prepare supplies the new owning geometry.
// piece axes stay parallel to the asset axes. no principal-axis diagonalization
Split_Piece :: struct
{
	component: Component_ID,
	anchor: Chunk_Anchor,
	members: Component_Range,
	local_center: physics.Vector3,
	mass: f32,
	body: physics.Body_State,
}

Split_Plan :: struct
{
	instance: Instance_ID,
	source: Component_ID,
	piece_count, member_count: i32,
	asset_origin: physics.Vector3,
	local_center: physics.Vector3,
	mass: f32,
	parent: physics.Body_State,
	anchor_policy: Anchor_Policy,
}

Split_Plan_Layout :: struct
{
	members, pieces, word_count: int,
}

// bind once per admitted in-flight source group. new use invalidates previous
// views even on failure. only .Ok publishes records and counts. a retained plan
// must keep its backing, immutable mass data and asset alive until consumption.
// all backing is disjoint from live inputs and from other concurrent plans
Split_Plan_Workspace :: struct
{
	children: []physics.Compound_Mass_Child,
	members: []Chunk_ID,
	pieces: []Split_Piece,
}

split_plan_storage_layout :: proc "contextless" (
	member_capacity, piece_capacity: int,
) -> (Split_Plan_Layout, Split_Status)
{
	if member_capacity < 0 || piece_capacity < 0
	{
		return {}, .Invalid_Argument;
	}
	maximum_bytes: int = 1 << memory.MAXIMUM_SPAN_SIZE_POWER;
	if member_capacity > maximum_bytes / (size_of(physics.Compound_Mass_Child) + size_of(Chunk_ID)) ||
		piece_capacity > maximum_bytes / size_of(Split_Piece)
	{
		return {}, .Capacity_Missing;
	}
	layout: Split_Plan_Layout;
	layout.members = member_capacity * size_of(physics.Compound_Mass_Child);
	layout.pieces = (layout.members + member_capacity * size_of(Chunk_ID) + 7) & ~int(7);
	byte_count: int = layout.pieces + piece_capacity * size_of(Split_Piece);
	if byte_count > maximum_bytes
	{
		return {}, .Capacity_Missing;
	}
	layout.word_count = (byte_count + 7) >> 3;
	return layout, .Ok;
}

split_plan_workspace_bind :: proc "contextless" (
	backing: []u64, member_capacity, piece_capacity: int,
) -> (Split_Plan_Workspace, Split_Status)
{
	layout: Split_Plan_Layout;
	status: Split_Status;
	layout, status = split_plan_storage_layout(member_capacity, piece_capacity);
	if status != .Ok
	{
		return {}, status;
	}
	if len(backing) < layout.word_count
	{
		return {}, .Capacity_Missing;
	}
	if layout.word_count == 0
	{
		return {}, .Ok;
	}
	bytes: [^]u8 = ([^]u8)(raw_data(backing));
	return {
		children=([^]physics.Compound_Mass_Child)(bytes)[:member_capacity],
		members=([^]Chunk_ID)(&bytes[layout.members])[:member_capacity],
		pieces=([^]Split_Piece)(&bytes[layout.pieces])[:piece_capacity],
	}, .Ok;
}

Split_Intent :: enum u8
{
	Fracture,
	Geometry_Revision,
}

// consume exactly one complete connectivity_update source group, while membership is still the
// published partition. no intervening instance mutation is allowed during this
// call. generation checks protect slot reuse, not destroyed borrowed assets.
// different source groups use their own copied Body_State and reserved plan.
// Fracture keeps the original one-piece No_Split behavior. Geometry_Revision
// explicitly requests a replacement even if the revised graph remains connected.
// parent axes must be the asset axes rotated by parent.pose.orientation, its
// origin the represented source COM. dynamic inertia must match the material.
// explicit fixed/kinematic support requires zero inertia and a World-rooted group.
// the complete-group contract comes from connectivity_update, not approximate mass matching.
// physical matching rejects incompatible parents. it cannot prove that a
// caller did not omit negligible material within the numerical error budget.
// no extra version, graph cursor, body map or geometry registry exists
split_plan_prepare :: proc "contextless" (
	instances: []Instance, id: Instance_ID, mass_data: Split_Mass_Data,
	parent: physics.Body_State, changes: []Component_Change,
	workspace: Split_Plan_Workspace, anchor_policy: Anchor_Policy = .Reject_Anchored,
	intent: Split_Intent = .Fracture,
) -> (Split_Plan, Split_Status)
{
	instance: ^Instance;
	instance_status: Instance_Status;
	instance, instance_status = instance_resolve(instances, id);
	if instance_status != .Ok
	{
		return {}, .Stale_Instance;
	}
	if len(changes) == 0
	{
		return {}, .Invalid_Changes;
	}
	if mass_data.asset != instance.asset
	{
		return {}, .Invalid_Asset;
	}
	source: Component_ID = changes[0].source;
	if changes[0].component != source
	{
		return {}, .Invalid_Changes;
	}
	member_count: int = 0;
	source_anchor: Chunk_Anchor = .Free;
	for change, index in changes
	{
		component: int = int(change.component);
		if change.source != source || component < 0 || component >= int(instance.component_count) ||
			(index > 0 && change.component <= changes[index - 1].component) ||
			change.range != instance.components[component] || change.range.count <= 0
		{
			return {}, .Invalid_Changes;
		}
		if instance.dirty_component_bits[component >> 6] & (u64(1) << uint(component & 63)) != 0
		{
			return {}, .Pending_Damage;
		}
		if change.anchor == .World
		{
			source_anchor = .World;
		}
		member_count += int(change.range.count);
	}
	if intent != .Fracture && intent != .Geometry_Revision
	{
		return {}, .Invalid_Argument;
	}
	if len(changes) == 1 && intent == .Fracture
	{
		return {}, .No_Split;
	}
	if member_count > len(workspace.members) || member_count > len(workspace.children) || len(changes) > len(workspace.pieces)
	{
		return {}, .Capacity_Missing;
	}
	if simulation.constraint_vector3_finite(parent.pose.position) == .Missing ||
		simulation.constraint_unit_quaternion(parent.pose.orientation) == .Missing ||
		simulation.constraint_vector3_finite(parent.velocity.linear) == .Missing ||
		simulation.constraint_vector3_finite(parent.velocity.angular) == .Missing
	{
		return {}, .Parent_Mismatch;
	}
	// Kinematic support is explicit. a partially locked dynamic body is not an
	// anchored parent, and a free kinematic group is not silently made dynamic
	switch anchor_policy
	{
		case .Reject_Anchored:
			if simulation.constraint_positive_finite(parent.local_inertia.inverse_mass) == .Missing ||
				physics.compound_mass_tensor_validate(parent.local_inertia.inverse_inertia_tensor) != .Ok
			{
				return {}, .Parent_Mismatch;
			}
		case .Fixed, .Kinematic:
			// padding is not physical state. exact scalar zero checks also avoid
			// generated full-struct equality calls and underflow in length tests
			tensor: physics.Symmetric3x3 = parent.local_inertia.inverse_inertia_tensor;
			if source_anchor != .World || parent.local_inertia.inverse_mass != 0 ||
				tensor.xx != 0 || tensor.yx != 0 || tensor.yy != 0 ||
				tensor.zx != 0 || tensor.zy != 0 || tensor.zz != 0 ||
				(anchor_policy == .Fixed &&
				(parent.velocity.linear.x != 0 || parent.velocity.linear.y != 0 || parent.velocity.linear.z != 0 ||
				parent.velocity.angular.x != 0 || parent.velocity.angular.y != 0 || parent.velocity.angular.z != 0))
			{
				return {}, .Parent_Mismatch;
			}
		case:
			return {}, .Invalid_Argument;
	}
	first: Chunk_ID = instance.component_members[int(changes[0].range.start)];
	origin: physics.Vector3 = mass_data.children[int(first)].local_position;
	cursor: int = 0;
	for change in changes
	{
		start: int = int(change.range.start);
		for index: int = start; index < start + int(change.range.count); index += 1
		{
			chunk: Chunk_ID = instance.component_members[index];
			workspace.members[cursor] = chunk;
			child: physics.Compound_Mass_Child = mass_data.children[int(chunk)];
			child.local_position = math.vector3_subtract(child.local_position, origin);
			workspace.children[cursor] = child;
			cursor += 1;
		}
	}
	whole: physics.Compound_Mass_Properties;
	status: physics.Status;
	whole, status = physics.compound_mass_properties_precomputed(workspace.children[:member_count]);
	if status != .Ok
	{
		return {}, .Mass_Not_Representable;
	}
	// admit the parent's actual inverse against the computed ordinary tensor.
	// a global inverse-tensor norm can hide large errors on weak inertia axes
	if anchor_policy == .Reject_Anchored &&
		(abs(parent.local_inertia.inverse_mass - whole.inertia.inverse_mass) > 2e-4 * whole.inertia.inverse_mass ||
		physics.compound_mass_inverse_validate(whole.inertia_tensor, parent.local_inertia.inverse_inertia_tensor) != .Ok)
	{
		return {}, .Parent_Mismatch;
	}
	cursor = 0;
	for change, piece_index in changes
	{
		end: int = cursor + int(change.range.count);
		piece_mass: physics.Compound_Mass_Properties;
		piece_mass, status = physics.compound_mass_properties_precomputed(workspace.children[cursor:end]);
		if status != .Ok
		{
			return {}, .Mass_Not_Representable;
		}
		r: physics.Vector3 = math.quaternion_transform(math.vector3_subtract(piece_mass.center, whole.center), parent.pose.orientation);
		body: physics.Body_State = parent;
		body.pose.position = math.vector3_add(parent.pose.position, r);
		body.velocity.linear = math.vector3_add(parent.velocity.linear, math.vector3_cross(parent.velocity.angular, r));
		body.local_inertia = piece_mass.inertia;
		if anchor_policy != .Reject_Anchored && change.anchor == .World
		{
			body.local_inertia = {};
		}
		body.collidable.shape = physics.shape_handle_invalid();
		if simulation.constraint_vector3_finite(body.pose.position) == .Missing || simulation.constraint_vector3_finite(body.velocity.linear) == .Missing
		{
			return {}, .Mass_Not_Representable;
		}
		workspace.pieces[piece_index] = {
			component=change.component, anchor=change.anchor,
			members={start=i32(cursor), count=change.range.count},
			local_center=piece_mass.center, mass=piece_mass.mass, body=body,
		};
		cursor = end;
	}
	// these counts are the only publication. failure may write private scratch,
	// but never publishes a partial physical split or changes instance/parent
	return {
		instance=id, source=source, piece_count=i32(len(changes)), member_count=i32(member_count),
		asset_origin=origin, local_center=whole.center, mass=whole.mass, parent=parent, anchor_policy=anchor_policy,
	}, .Ok;
}
