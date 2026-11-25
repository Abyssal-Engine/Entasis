package destruction_connectivity_presentation

import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import "core:math"

Bridge_Art_Group :: enum u32
{
	Masonry=6, Terrain, Water, Projectile,
}

Bridge_Art_Part :: enum u32
{
	Stone=0, Shade=2, Core=3, Trim=4,
}

Bridge_Style :: enum u8
{
	Classic, Authored,
}

DETAIL_PART_FIRST :: u32(256);
AUTHORED_SKY_TOP :: presentation.Color{19, 32, 48, 255};
AUTHORED_SKY_BOTTOM :: presentation.Color{38, 58, 75, 255};

packet_style :: proc(packet: ^scene.Scene_Packet) -> Bridge_Style
{
	for entity in packet.entities
	{
		if entity.group == u32(Bridge_Art_Group.Masonry)
		{
			return .Authored;
		}
	}
	return .Classic;
}

material_style :: proc(group, part: u32, fallback: int) -> int
{
	surface_part: u32 = part-DETAIL_PART_FIRST if part >= DETAIL_PART_FIRST else part;
	#partial switch Bridge_Art_Group(group)
	{
	case .Masonry:
		#partial switch Bridge_Art_Part(surface_part)
		{
		case .Stone, .Shade, .Core, .Trim: return int(surface_part);
		}
	case .Terrain: return 1;
	case .Water: return 2;
	case .Projectile: return 5;
	}
	return fallback;
}

overlay_visibility :: proc(overlay: scene.Overlay) -> scene.Availability
{
	if overlay.kind == .Contact_Impulse && overlay.entity_a == scene.NO_ENTITY &&
		overlay.entity_b == scene.NO_ENTITY && overlay.part_a == -1 && overlay.part_b == -1
	{
		return .Unavailable;
	}
	return .Available;
}

palette :: proc(style: Bridge_Style) -> presentation.Palette
{
	if style == .Authored
	{
		return {{0.32, 0.37, 0.43, 1}, {0.18, 0.23, 0.28, 1}, {0.14, 0.26, 0.31, 1},
			{0.58, 0.34, 0.17, 1}, {0.54, 0.40, 0.25, 1}, {1, 0.59, 0.17, 1}};
	}
	return {{0.72, 0.66, 0.53, 1}, {0.20, 0.22, 0.25, 1}, {0.84, 0.49, 0.26, 1},
		{0.47, 0.39, 0.29, 1}, {0.48, 0.59, 0.60, 1}, {0.60, 0.54, 0.43, 1}};
}

fit :: proc(aspect: f32, style: Bridge_Style) -> presentation.Camera
{
	target, position: scene.Vec3 = {0, 4, 0.4}, {-8, 9.5, -18};
	if style == .Authored
	{
		target, position = {0, 4.8, 0}, {-8, 11, -36};
	}
	return presentation.fixed_camera_fit(target, position, aspect);
}

Bridge_Shadow_Caster :: struct
{
	priority, entity: u32,
	body: int,
	child: ^scene.Geometry_Child,
}

bridge_shadow_compare :: proc(a, b: Bridge_Shadow_Caster) -> int
{
	if a.priority != b.priority
	{
		return -1 if a.priority < b.priority else 1;
	}
	if a.entity != b.entity
	{
		return -1 if a.entity < b.entity else 1;
	}
	for value, axis in a.child.pose.position
	{
		other: f32 = b.child.pose.position[axis];
		if value != other
		{
			return -1 if value < other else 1;
		}
	}
	rotation: [4]f32 = transmute([4]f32)a.child.pose.orientation;
	other_rotation: [4]f32 = transmute([4]f32)b.child.pose.orientation;
	for value, component in rotation
	{
		other: f32 = other_rotation[component];
		if value != other
		{
			return -1 if value < other else 1;
		}
	}
	return 0;
}

shadow_sources :: proc(shadows: ^presentation.Shadow_Sources, p: ^scene.Scene_Packet)
{
	masonry: u32 = u32(Bridge_Art_Group.Masonry);
	casters: [32]Bridge_Shadow_Caster;
	count: int;
	for id, index in p.frame.ids
	{
		entity: scene.Entity = p.entities[id];
		if entity.group != masonry
		{
			continue;
		}
		for &child in p.geometries[entity.geometry].children
		{
			// odd multiplication permutes the geometry IDs and spreads the initial sample across the span
			caster: Bridge_Shadow_Caster = {priority=child.geometry*0x9e3779b9, entity=id, body=index, child=&child};
			if count == len(casters) && bridge_shadow_compare(caster, casters[count-1]) >= 0
			{
				continue;
			}
			position: int = min(count, len(casters)-1);
			for position > 0 && bridge_shadow_compare(caster, casters[position-1]) < 0
			{
				casters[position] = casters[position-1];
				position -= 1;
			}
			casters[position] = caster;
			count = min(count+1, len(casters));
		}
	}
	for caster in casters[:count]
	{
		geometry: ^scene.Geometry = &p.geometries[caster.child.geometry];
		pose: scene.Pose = scene.pose_compose(p.frame.poses[caster.body], caster.child.pose);
		center: scene.Vec3 = scene.pose_transform(pose, (geometry.minimum+geometry.maximum)*0.5);
		span: scene.Vec3 = geometry.maximum-geometry.minimum;
		shadows.sources[shadows.count] = {center.x, center.y, center.z, max(0.3, math.sqrt(span.x*span.x+span.y*span.y+span.z*span.z)*0.3)};
		shadows.count += 1;
	}
}
