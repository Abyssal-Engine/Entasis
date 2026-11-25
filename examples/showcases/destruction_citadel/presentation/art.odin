package destruction_citadel_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import "core:math"

STONE :: u32(0);
PROJECTILE :: u32(1);
FOUNDATION :: u32(2);
BRASS :: u32(3);
FRACTURE_PART :: u32(1);
SURFACE_PARTS :: [2]u32{0, FRACTURE_PART};

PALETTE :: presentation.Palette{
	{0.24, 0.28, 0.31, 1}, {0.12, 0.15, 0.19, 1}, {0.98, 0.25, 0.24, 1},
	{0.58, 0.34, 0.17, 1}, {0.64, 0.39, 0.13, 1}, {1, 0.59, 0.17, 1},
};

root_group :: proc(root: int) -> u32
{
	return BRASS if root == 7 else STONE;
}

camera_subject :: proc(group: u32) -> scene.Availability
{
	return .Available if group == STONE || group == BRASS else .Unavailable;
}

overlay_visibility :: proc(overlay: scene.Overlay) -> scene.Availability
{
	return .Unavailable if overlay.kind == .Contact_Impulse || overlay.kind == .Contact else .Available;
}

style :: proc(group, part: u32) -> int
{
	if camera_subject(group) == .Available && part == FRACTURE_PART
	{
		return 3;
	}
	switch group
	{
	case PROJECTILE: return 5;
	case FOUNDATION: return 1;
	case BRASS: return 4;
	case: return 0;
	}
}

@(private="file")
dot :: proc(a, b: scene.Vec3) -> f32
{
	return a.x*b.x+a.y*b.y+a.z*b.z;
}

fit :: proc(minimum, maximum: scene.Vec3, aspect: f32) -> presentation.Camera
{
	camera: presentation.Camera = {target=(minimum+maximum)/2, yaw=-2.1, pitch=0.16};
	camera.target.y = minimum.y+(maximum.y-minimum.y)*0.46;
	right: scene.Vec3 = {math.sin(camera.yaw), 0, -math.cos(camera.yaw)};
	up: scene.Vec3 = {-math.cos(camera.yaw)*math.sin(camera.pitch), math.cos(camera.pitch), -math.sin(camera.yaw)*math.sin(camera.pitch)};
	back: scene.Vec3 = {math.cos(camera.yaw)*math.cos(camera.pitch), math.sin(camera.pitch), math.sin(camera.yaw)*math.cos(camera.pitch)};
	tangent: f32 = math.tan(f32(math.PI/8));
	for corner in 0 ..< 8
	{
		point: scene.Vec3;
		for axis in 0 ..< 3
		{
			point[axis] = minimum[axis] if corner&(1<<uint(axis)) == 0 else maximum[axis];
		}
		relative: scene.Vec3 = point-camera.target;
		depth: f32 = dot(relative, back);
		camera.distance = max(camera.distance, depth+1.16*abs(dot(relative, up))/tangent,
			depth+1.16*abs(dot(relative, right))/(tangent*aspect));
	}
	camera.distance = max(1, camera.distance);
	return camera;
}

direct :: proc(p: ^scene.Scene_Packet, initial_minimum, initial_maximum, minimum, maximum: scene.Vec3, observation: presentation.Impact_Effect_Observation, aspect: f32) -> presentation.Camera
{
	camera: presentation.Camera = fit(initial_minimum, initial_maximum, aspect);
	if observation.impact == .Available
	{
		pullback: f32 = clamp((observation.age-0.8)/4, 0, 1);
		pullback = pullback*pullback*(3-2*pullback);
		wide: presentation.Camera = fit(minimum, maximum, aspect);
		camera.distance = camera.distance*0.93*(1-pullback)+max(camera.distance*1.12, wide.distance)*pullback;
		camera.target = camera.target*(1-pullback*0.35)+wide.target*(pullback*0.35);
		camera.yaw += pullback*0.10;
		camera.pitch += pullback*0.10;
		shake: f32 = 0.16*math.exp(-observation.age*12);
		camera.target += scene.Vec3{math.sin(observation.age*83)*shake, math.sin(observation.age*107)*shake, 0};
	}
	else
	{
		for id, index in p.frame.ids
		{
			if p.entities[id].group == PROJECTILE
			{
				delta: scene.Vec3 = p.frame.poses[index].position-camera.target;
				distance: f32 = math.sqrt(dot(delta, delta));
				approach: f32 = clamp(1-distance/(camera.distance*1.1), 0, 1);
				camera.distance *= 1.07-approach*0.12;
				break;
			}
		}
	}
	return camera;
}

shadow_sources :: proc(shadows: ^presentation.Shadow_Sources, p: ^scene.Scene_Packet)
{
	ground_found: scene.Availability;
	for id, index in p.frame.ids
	{
		entity: scene.Entity = p.entities[id];
		if entity.group == FOUNDATION && entity.kind == .Static
		{
			top: f32 = p.frame.poses[index].position.y+p.geometries[entity.geometry].maximum.y;
			if ground_found == .Unavailable || top > shadows.ground_height
			{
				shadows.ground_height = top;
				ground_found = .Available;
			}
		}
	}
	for id, index in p.frame.ids
	{
		entity: scene.Entity = p.entities[id];
		if camera_subject(entity.group) == .Unavailable || shadows.count >= len(shadows.sources)
		{
			continue;
		}
		geometry: scene.Geometry = p.geometries[entity.geometry];
		position: scene.Vec3 = p.frame.poses[index].position;
		span: scene.Vec3 = geometry.maximum-geometry.minimum;
		shadows.sources[shadows.count] = {position.x, position.y, position.z, max(0.3, math.sqrt(span.x*span.x+span.y*span.y+span.z*span.z)*0.3)};
		shadows.count += 1;
	}
}
