package rendering

import "core:math"
import scene "entasis_tools:physics/scene"
import slice "entasis_examples:showcases/destruction_slice/presentation"
import citadel "entasis_examples:showcases/destruction_citadel/presentation"

geometry_bounds :: proc(r: ^Renderer, geometries: []scene.Geometry, id: u32, pose: scene.Pose,
	state: scene.State, entity: u32, filter: View_Filter, minimum, maximum: ^scene.Vec3, part: i32 = -1)
{
	g: ^scene.Geometry = &geometries[id];
	if g.kind == .Compound
	{
		for child, index in g.children
		{
			geometry_bounds(r, geometries, child.geometry, scene.pose_compose(pose, child.pose),
				state, entity, filter, minimum, maximum, i32(index) if part < 0 else part);
		}
		return;
	}
	if .Sensors in filter.hidden && .Sensor in renderer_effective_state(r, entity, part, state)
	{
		return;
	}
	for corner in 0 ..< 8
	{
		point: scene.Vec3;
		for axis in 0 ..< 3
		{
			point[axis] = g.minimum[axis] if corner&(1<<uint(axis)) == 0 else g.maximum[axis];
		}
		point = scene.pose_transform(pose, point);
		for axis in 0 ..< 3
		{
			minimum[axis] = min(minimum[axis], point[axis]);
			maximum[axis] = max(maximum[axis], point[axis]);
		}
	}
}

visible_bounds :: proc(p: ^scene.Scene_Packet, r: ^Renderer, filter: View_Filter) -> (scene.Vec3, scene.Vec3)
{
	renderer_part_roles(r, p);
	minimum: scene.Vec3={math.F32_MAX, math.F32_MAX, math.F32_MAX};
	maximum: scene.Vec3=-minimum;
	subject: scene.Availability;
	for id, index in p.frame.ids
	{
		if r.presentation == .Slice && slice.camera_subject(p.entities[id].group) == .Unavailable
		{
			continue;
		}
		if r.presentation == .Citadel && citadel.camera_subject(p.entities[id].group) == .Unavailable
		{
			continue;
		}
		if entity_visible(p, id, index, filter) == .Available && p.entities[id].kind != .Static
		{
			geometry_bounds(r, p.geometries[:], p.entities[id].geometry, p.frame.poses[index],
				p.frame.states[index], id, filter, &minimum, &maximum);
		}
	}
	if minimum.x != math.F32_MAX
	{
		subject = .Available;
	}
	for id, index in p.frame.ids
	{
		if r.presentation == .Slice && slice.camera_subject(p.entities[id].group) == .Unavailable
		{
			continue;
		}
		if r.presentation == .Citadel && citadel.camera_subject(p.entities[id].group) == .Unavailable
		{
			continue;
		}
		if p.entities[id].kind != .Static || entity_visible(p, id, index, filter) == .Unavailable
		{
			continue;
		}
		entity_minimum: scene.Vec3 = {math.F32_MAX, math.F32_MAX, math.F32_MAX};
		entity_maximum: scene.Vec3 = -entity_minimum;
		geometry_bounds(r, p.geometries[:], p.entities[id].geometry, p.frame.poses[index],
			p.frame.states[index], id, filter, &entity_minimum, &entity_maximum);
		if entity_minimum.x == math.F32_MAX
		{
			continue;
		}
		extent: scene.Vec3 = entity_maximum-entity_minimum;
		if subject == .Available && .Sensor not_in p.frame.states[index] &&
			extent.x > 4*max(0.01, extent.y) && extent.z > 4*max(0.01, extent.y)
		{
			continue;
		}
		for axis in 0 ..< 3
		{
			minimum[axis] = min(minimum[axis], entity_minimum[axis]);
			maximum[axis] = max(maximum[axis], entity_maximum[axis]);
		}
	}
	if r.presentation == .Citadel
	{
		return minimum, maximum;
	}
	query: i32 = -1;
	for overlay in p.frame.overlays
	{
		if overlay.kind == .Query_Path
		{
			query += 1;
		}
		if overlay_visible(p, overlay, filter, query) == .Unavailable
		{
			continue;
		}
		points: [3]scene.Vec3 = {overlay.a, overlay.b, overlay.c};
		count: int = 2;
		if overlay.kind == .Sphere_Volume
		{
			radius: scene.Vec3 = {overlay.value, overlay.value, overlay.value};
			points[0], points[1] = overlay.a-radius, overlay.a+radius;
		}
		#partial switch overlay.kind
		{
		case .Point, .Enter, .Stay, .Exit, .Joint_Break: count = 1;
		case .Triangle: count = 3;
		}
		for point in points[:count]
		{
			for axis in 0 ..< 3
			{
				minimum[axis] = min(minimum[axis], point[axis]);
				maximum[axis] = max(maximum[axis], point[axis]);
			}
		}
	}
	return minimum, maximum;
}
