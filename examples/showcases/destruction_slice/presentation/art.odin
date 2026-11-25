package destruction_slice_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import "core:math"

FLOOR_COLOR :: [4]f32{0.08, 0.11, 0.15, 1};
ATMOSPHERE :: f32(2);

FLOOR_GROUP :: u32(0);
LAST_ROOT_GROUP :: u32(9);
EXTERIOR_PART :: u32(0);
FRACTURE_PART :: u32(1);
SURFACE_PARTS :: [2]u32{EXTERIOR_PART, FRACTURE_PART};

root_group :: proc(root: int) -> u32
{
	return u32(root+1);
}

mesh_owner_group :: proc(group: u32) -> u32
{
	return group if group > FLOOR_GROUP && group <= LAST_ROOT_GROUP else FLOOR_GROUP;
}

camera_subject :: proc(group: u32) -> scene.Availability
{
	return .Available if group != FLOOR_GROUP else .Unavailable;
}

style :: proc(group, part: u32) -> int
{
	return 1 if group == FLOOR_GROUP else 3 if part == FRACTURE_PART else 0;
}

fit :: proc(minimum, maximum: scene.Vec3, aspect: f32) -> presentation.Camera
{
	return {target=(minimum+maximum)/2, yaw=-f32(math.PI/2), pitch=0.10,
		distance=max(15, (maximum.y-minimum.y+3)/(2*math.tan(f32(math.PI/8))),
			(maximum.x-minimum.x+3)/(2*math.tan(f32(math.PI/8))*aspect))};
}

Slice_Surface :: enum
{
	Exterior, Fracture,
}

slice_surface_color :: proc(group: u32, surface: Slice_Surface) -> presentation.Color
{
	seed: u32 = group*747796405+2891336453;
	seed = ((seed>>((seed>>28)+4))~seed)*277803737;
	seed = (seed>>22)~seed;
	// equivalent to raylib ColorFromHSV, including f32 truncation
	hue: f32 = f32(seed%360);
	color: presentation.Color = {0, 0, 0, 255};
	for channel, index in ([3]f32{5, 3, 1})
	{
		k: f32 = math.mod(channel+hue/60, 6);
		value: f32 = 0.96-0.96*0.76*max(0, min(k, min(4-k, 1)));
		color[index] = u8(255*value);
	}
	if surface == .Fracture
	{
		color[0] = u8((u32(color[0])+3*250)/4);
		color[1] = u8((u32(color[1])+3*240)/4);
		color[2] = u8((u32(color[2])+3*211)/4);
	}
	return color;
}

shadow_sources :: proc(shadows: ^presentation.Shadow_Sources, p: ^scene.Scene_Packet)
{
	for id, index in p.frame.ids
	{
		entity: scene.Entity = p.entities[id];
		if entity.group == 0
		{
			shadows.ground_height = p.frame.poses[index].position.y+p.geometries[entity.geometry].maximum.y;
			break;
		}
	}
	for id, index in p.frame.ids
	{
		entity: scene.Entity = p.entities[id];
		if entity.group == 0 || shadows.count >= len(shadows.sources)
		{
			continue;
		}
		geometry: scene.Geometry = p.geometries[entity.geometry];
		span: scene.Vec3 = geometry.maximum-geometry.minimum;
		position: scene.Vec3 = p.frame.poses[index].position;
		source: [4]f32 = {position.x, position.y, position.z, max(0.15, math.sqrt(span.x*span.x+span.y*span.y+span.z*span.z)*0.3)};
		shadows.sources[shadows.count] = source;
		shadows.count += 1;
	}
}
