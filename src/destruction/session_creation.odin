// native compound creation with the same cache owner used by later revisions
package destruction

import math "entasis:math"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

Session_Pose_Frame :: enum u8
{
	Center_Of_Mass,
	Asset_Origin,
}

Session_Compound_Description :: struct
{
	asset: ^Asset,
	interfaces: []Bond_Interface,
	pose: physics.Rigid_Pose,
	velocity: physics.Body_Velocity,
	activity: physics.Activity_Description,
	material: physics.Material,
	application: u64,
}

// the session owns the new body, compound and imported hull registrations. the
// immutable authored asset and cooked wrappers remain borrowed. the pose
// defaults to the center of mass and the velocity is always specified there.
// failed creation preserves the owned cleanup prefix for session_destroy
session_create_compound :: proc (
	session: ^Session, description: Session_Compound_Description, pose_frame: Session_Pose_Frame = .Center_Of_Mass,
) -> (Fracture_Token, Session_Status)
{
	if session == nil || session.state != .Ready || session.queued != 0 || session.change_count != 0
	{
		return {}, .Busy;
	}
	if description.asset == nil || description.asset.state != .Ready ||
		(pose_frame != .Center_Of_Mass && pose_frame != .Asset_Origin)
	{
		return {}, .Invalid_Argument;
	}
	if session.object_count == max(int) || session_reserve(session, session.object_count + 1, 0, 0) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	object: ^Session_Object = session_take_slot(session);
	index: int = object.slot;
	defer
	{
		if object.state == .Reserved && session_cluster_release(session, &object.owned_cluster) == .Ok
		{
			session_return_slot(session, object);
		}
	}
	status: Session_Status = session_cluster_admit(session, &object.owned_cluster, description.asset);
	if status != .Ok
	{
		return {}, status;
	}
	cluster: ^Session_Cluster = object.owned_cluster.memory;
	if cluster.instances[0].component_count != 1
	{
		return {}, .Invalid_Argument;
	}
	if len(description.interfaces) > 0
	{
		status = session_cluster_set_interfaces(session, cluster, description.interfaces);
		if status != .Ok
		{
			return {}, status;
		}
	}
	object.cluster, object.state, object.ownership = cluster, .Retiring, .Transferred;
	object.token = {};
	token: Fracture_Token = {object=session.last_object_id + 1, generation=1, revision=1};
	object.body, object.original_shape = physics.body_handle_invalid(), physics.shape_handle_invalid();
	object.parent, object.next, object.children = -1, -1, {-1, -1};
	object.material = description.material;
	object.component = 0;
	world: ^physics.World = session.description.world;
	asset: ^Asset = description.asset;
	members: []Chunk_ID = cluster.instances[0].component_members[:int(asset.support_chunk_count)];
	origin, geometry_center: physics.Vector3;
	origin, geometry_center = component_geometry_frame(asset, members);
	anchor: Chunk_Anchor;
	for member, child_index in members
	{
		child: physics.Compound_Mass_Child = cluster.mass.children[int(member)];
		child.local_position = math.vector3_subtract(child.local_position, origin);
		cluster.workspace.children[child_index] = child;
		if asset.chunks[int(member)].anchor == .World
		{
			anchor = .World;
		}
	}
	mass: physics.Compound_Mass_Properties;
	physics_status: physics.Status;
	mass, physics_status = physics.compound_mass_properties_precomputed(cluster.workspace.children[:len(members)]);
	if physics_status != .Ok
	{
		return {}, .Invalid_Argument;
	}
	local_center: physics.Vector3 = math.vector3_add(origin, mass.center);
	body_pose: physics.Rigid_Pose = description.pose;
	if pose_frame == .Asset_Origin
	{
		body_pose.position = physics.rigid_pose_transform(local_center, description.pose);
		if simulation.constraint_vector3_finite(body_pose.position) == .Missing
		{
			return {}, .Invalid_Argument;
		}
	}
	for member, child_index in members
	{
		chunk: Chunk = asset.chunks[int(member)];
		slot: int = int(chunk.shape_slot);
		if cluster.cache.handles[slot] == physics.shape_handle_invalid()
		{
			cluster.cache.handles[slot], physics_status = physics.shape_import_convex_hull(world, &asset.shape_slots[slot].hull);
			if physics_status != .Ok
			{
				return {}, .Capacity_Missing;
			}
		}
		local_pose: physics.Rigid_Pose = chunk.local_pose;
		local_pose.position = math.vector3_subtract(math.vector3_subtract(local_pose.position, origin), geometry_center);
		cluster.stage.children[child_index] = physics.compound_child(cluster.cache.handles[slot], local_pose);
	}
	object.original_shape, physics_status = physics.shape_import_compound(world, cluster.stage.children[:len(members)]);
	if physics_status != .Ok
	{
		return {}, .Capacity_Missing;
	}
	body: physics.Body_Description = physics.body_dynamic(object.original_shape, mass.inertia, body_pose,
		description.velocity, description.activity);
	if anchor == .World
	{
		body.local_inertia, body.velocity = {}, {};
	}
	object.body, physics_status = physics.body_add(world, body);
	if physics_status != .Ok
	{
		return {}, .Invalid_Argument if physics_status == .Invalid_Argument || physics_status == .Invalid_Description else .Capacity_Missing;
	}
	cluster.mapping.entries[0] = {body=object.body};
	cluster.object_indices.memory[0] = index;
	object.geometry = {asset=asset, mass=mass.mass, local_center=local_center, application=description.application};
	if physics.body_property_set(&session.body_ids, object.body, token) != .Ok
	{
		return {}, .Capacity_Missing;
	}
	object.state = .Live;
	_ = session_publish_identity(session, object);
	if session.description.revision_storage == .Current_Material
	{
		session_link_material_cluster(session, &object.owned_cluster);
	}
	return token, .Ok;
}
