package destruction_assets

import "core:math"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"

FRACTURE_STONE_CAPACITY :: 65;
FRACTURE_JOINT_CAPACITY :: 256;
FRACTURE_DENSITY :: f32(16);

FRACTURE_STONE_POINTS :: 16;

Fracture_Stone :: struct
{
	points: [FRACTURE_STONE_POINTS]physics.Vector3,
	point_count: int,
	anchor: destruction.Chunk_Anchor,
}

Fracture_Joint :: struct
{
	count: int,
	ring: [2*FRACTURE_STONE_POINTS]physics.Vector3,
}

// the Asset borrows its hulls from this stable owner. the Session copies each joint ring
Fracture_Assembly :: struct
{
	asset: destruction.Asset,
	hulls: [FRACTURE_STONE_CAPACITY]cooking.Cooked_Hull,
	joints: [FRACTURE_JOINT_CAPACITY]Fracture_Joint,
	interfaces: [FRACTURE_JOINT_CAPACITY]destruction.Bond_Interface,
}

fracture_stone_prism :: proc "contextless" (profile: [4][2]f32, front, rear: f32,
	anchor: destruction.Chunk_Anchor = .Free) -> Fracture_Stone
{
	stone: Fracture_Stone = {anchor=anchor, point_count=8};
	for p, index in profile
	{
		stone.points[index] = {p.x, p.y, front};
		stone.points[index+4] = {p.x, p.y, rear};
	}
	return stone;
}

fracture_stone_box :: proc "contextless" (left, right, bottom, top, front, rear: f32,
	anchor: destruction.Chunk_Anchor = .Free) -> Fracture_Stone
{
	return fracture_stone_prism({{left, bottom}, {right, bottom}, {right, top}, {left, top}}, front, rear, anchor);
}

fracture_stone_shaft :: proc "contextless" (center, bottom, top, bottom_width, top_width, front, rear, bevel: f32,
	anchor: destruction.Chunk_Anchor = .Free) -> Fracture_Stone
{
	stone: Fracture_Stone = {anchor=anchor, point_count=FRACTURE_STONE_POINTS};
	for end in 0 ..< 2
	{
		y: f32 = bottom if end == 0 else top;
		width: f32 = bottom_width if end == 0 else top_width;
		left, right: f32 = center-width, center+width;
		profile: [8][2]f32 = {{left+bevel, front}, {right-bevel, front}, {right, front+bevel}, {right, rear-bevel},
			{right-bevel, rear}, {left+bevel, rear}, {left, rear-bevel}, {left, front+bevel}};
		for p, index in profile
		{
			stone.points[8*end+index] = {p[0], y, p[1]};
		}
	}
	return stone;
}

fracture_hull_face :: proc "contextless" (hull: ^physics.Convex_Hull, face: int) -> (int, int)
{
	start: int = int(hull.face_start_indices.memory[face]);
	end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
	return start, end;
}

fracture_stone_mass :: proc "contextless" (hull: ^physics.Convex_Hull) -> f32
{
	six_volume: f64;
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		start, end := fracture_hull_face(hull, face);
		a: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start]));
		b: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start+1]));
		for index in start+2 ..< end
		{
			c: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index]));
			six_volume += f64(a.x)*(f64(b.y)*f64(c.z)-f64(b.z)*f64(c.y)) +
				f64(a.y)*(f64(b.z)*f64(c.x)-f64(b.x)*f64(c.z)) + f64(a.z)*(f64(b.x)*f64(c.y)-f64(b.y)*f64(c.x));
			b = c;
		}
	}
	return f32(abs(six_volume) * f64(FRACTURE_DENSITY) / 6);
}

fracture_stone_face :: proc "contextless" (stone: ^cooking.Cooked_Hull, face: int,
	ring: ^[FRACTURE_STONE_POINTS]physics.Vector3) -> int
{
	hull: ^physics.Convex_Hull = &stone.hull;
	start, end := fracture_hull_face(hull, face);
	for index in start ..< end
	{
		point: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[index]));
		ring[index-start] = vectors.vector3_add(point, stone.center);
	}
	return end-start;
}

// intersect outward-wound cooked faces to obtain their actual mortar patch
fracture_joint_patch :: proc "contextless" (a, b: []physics.Vector3, normal: physics.Vector3) -> Fracture_Joint
{
	tolerance :: f32(0.00002);
	for point in b
	{
		if abs(vectors.vector3_dot(vectors.vector3_subtract(point, a[0]), normal)) > tolerance
		{
			return {};
		}
	}
	patch: Fracture_Joint = {count=len(a)};
	for p, index in a
	{
		patch.ring[index] = p;
	}
	for vertex, index in b
	{
		edge: physics.Vector3 = vectors.vector3_subtract(b[(index+1)%len(b)], vertex);
		inward: physics.Vector3 = vectors.vector3_normalize(vectors.vector3_cross(edge, normal));
		clipped: Fracture_Joint;
		previous: physics.Vector3 = patch.ring[patch.count-1];
		previous_distance: f32 = vectors.vector3_dot(vectors.vector3_subtract(previous, vertex), inward);
		for point in patch.ring[:patch.count]
		{
			distance: f32 = vectors.vector3_dot(vectors.vector3_subtract(point, vertex), inward);
			if (distance > tolerance && previous_distance < -tolerance) ||
				(distance < -tolerance && previous_distance > tolerance)
			{
				fraction: f32 = previous_distance/(previous_distance-distance);
				clipped.ring[clipped.count] = vectors.vector3_add(previous,
					vectors.vector3_scale(vectors.vector3_subtract(point, previous), fraction));
				clipped.count += 1;
			}
			if distance >= -tolerance
			{
				clipped.ring[clipped.count] = point;
				clipped.count += 1;
			}
			previous, previous_distance = point, distance;
		}
		if clipped.count < 3
		{
			return {};
		}
		patch = clipped;
	}
	return patch;
}

fracture_assembly_create :: proc (assembly: ^Fracture_Assembly, ctx: ^cooking.Cooking_Context,
	stones: []Fracture_Stone, cohesion: f32) -> physics.Status
{
	chunks: [FRACTURE_STONE_CAPACITY]destruction.Chunk;
	slots: [FRACTURE_STONE_CAPACITY]^cooking.Cooked_Hull;
	bonds: [FRACTURE_JOINT_CAPACITY]destruction.Bond;
	bond_count: int;
	for &stone, index in stones
	{
		status: physics.Status;
		assembly.hulls[index], status = cooking.cook_hull(ctx, stone.points[:stone.point_count]);
		if status != .Ok
		{
			return status;
		}
		slots[index] = &assembly.hulls[index];
		chunks[index] = {
			local_pose=physics.pose(slots[index].center), mass=fracture_stone_mass(&slots[index].hull),
			material=physics.material_default(), shape_slot=i32(index),
			parent=destruction.CHUNK_ID_NONE, support=.Support, anchor=stone.anchor,
		};
	}
	for i in 0 ..< len(stones)
	{
		for j in i+1 ..< len(stones)
		{
			direction: physics.Vector3 = vectors.vector3_subtract(chunks[j].local_pose.position, chunks[i].local_pose.position);
			for ai in 0 ..< int(slots[i].hull.face_start_indices.length)
			{
				normal, _ := physics.convex_hull_get_face_plane(&slots[i].hull, ai);
				if vectors.vector3_dot(direction, normal) <= 0
				{
					continue;
				}
				for bi in 0 ..< int(slots[j].hull.face_start_indices.length)
				{
					opposite, _ := physics.convex_hull_get_face_plane(&slots[j].hull, bi);
					if vectors.vector3_dot(normal, opposite) > -1+0.000002
					{
						continue;
					}
					a, b: [FRACTURE_STONE_POINTS]physics.Vector3;
					a_count: int = fracture_stone_face(slots[i], ai, &a);
					b_count: int = fracture_stone_face(slots[j], bi, &b);
					patch: Fracture_Joint = fracture_joint_patch(a[:a_count], b[:b_count], normal);
					if patch.count == 0
					{
						continue;
					}
					measure, measured := destruction.cut_bond_measure(patch.ring[:patch.count], normal);
					if measured != .Ok || measure.area < 0.00001
					{
						continue;
					}
					if bond_count == len(bonds)
					{
						return .Capacity_Missing;
					}
					bonds[bond_count] = {a=destruction.Chunk_ID(i), b=destruction.Chunk_ID(j), normal=normal,
						area=f32(measure.area), strength=f32(measure.area)*cohesion,
						centroid={f32(measure.centroid.x), f32(measure.centroid.y), f32(measure.centroid.z)}};
					assembly.joints[bond_count] = patch;
					assembly.interfaces[bond_count] = {vertices=assembly.joints[bond_count].ring[:patch.count]};
					bond_count += 1;
					break;
				}
			}
		}
	}
	created: destruction.Asset_Status;
	assembly.asset, created = destruction.asset_create(ctx, {chunks=chunks[:len(stones)], bonds=bonds[:bond_count], shape_slots=slots[:len(stones)]});
	return .Ok if created == .Ok else (.Capacity_Missing if created == .Capacity_Missing else .Invalid_Description);
}

fracture_assembly_interfaces :: proc "contextless" (assembly: ^Fracture_Assembly) -> []destruction.Bond_Interface
{
	return assembly.interfaces[:len(assembly.asset.bonds)];
}

fracture_assembly_destroy :: proc (assembly: ^Fracture_Assembly) -> physics.Status
{
	if assembly.asset.state == .Ready && destruction.asset_destroy(&assembly.asset) != .Ok
	{
		return .Shape_In_Use;
	}
	for &hull in assembly.hulls
	{
		if hull.state == .Ready && cooking.cooked_hull_destroy(&hull) != .Ok
		{
			return .Shape_In_Use;
		}
	}
	return .Ok;
}

GALLERY_HALF_SPAN :: f32(2.25);
GALLERY_HALF_DEPTH :: f32(0.60);
GALLERY_SPRING_Y :: f32(2.25);
GALLERY_ROOF_Y :: f32(4.50);
GALLERY_DECK_TOP :: f32(4.86);
GALLERY_OPENING_HALF_SPAN :: f32(1.30);

gallery_pier :: proc "contextless" (stones: ^[3]Fracture_Stone, center, lower_half_width, top_half_width: f32)
{
	y: [4]f32 = {0, 0.72, 1.45, GALLERY_SPRING_Y};
	width: [4]f32 = {lower_half_width+0.10, lower_half_width, top_half_width+0.035, top_half_width};
	for &stone, index in stones^
	{
		stone = fracture_stone_shaft(center, y[index], y[index+1], width[index], width[index+1],
			-GALLERY_HALF_DEPTH, GALLERY_HALF_DEPTH, 0.085, .World if index == 0 else .Free);
	}
}

gallery_arch :: proc "contextless" (stones: ^[7]Fracture_Stone, center: f32)
{
	angles: [8]f32 = {0, 24, 45, 75, 105, 135, 156, 180};
	inside, outside: [8][2]f32;
	for angle, index in angles
	{
		radians: f32 = angle*f32(math.PI/180);
		x, y: f32 = math.cos(radians), math.sin(radians);
		if index == 0 || index == len(angles)-1
		{
			y = 0;
		}
		r: f32 = GALLERY_HALF_SPAN/max(abs(x), y);
		outer_x: f32 = r*x;
		outer_y: f32 = r*y;
		if index <= 2 || index >= 5
		{
			outer_x = GALLERY_HALF_SPAN if x > 0 else -GALLERY_HALF_SPAN;
		}
		if index >= 2 && index <= 5
		{
			outer_y = GALLERY_HALF_SPAN;
		}
		inside[index] = {center+GALLERY_OPENING_HALF_SPAN*x, GALLERY_SPRING_Y+GALLERY_OPENING_HALF_SPAN*y};
		outside[index] = {center+outer_x, GALLERY_SPRING_Y+outer_y};
	}
	for &stone, index in stones^
	{
		stone = fracture_stone_prism({inside[index], outside[index], outside[index+1], inside[index+1]},
			-GALLERY_HALF_DEPTH, GALLERY_HALF_DEPTH);
	}
}

gallery_deck :: proc "contextless" (stones: ^[3]Fracture_Stone, center: f32)
{
	width: f32 = 2*GALLERY_HALF_SPAN/f32(len(stones^));
	for &stone, index in stones^
	{
		left: f32 = center-GALLERY_HALF_SPAN+f32(index)*width;
		stone = fracture_stone_box(left, left+width, GALLERY_ROOF_Y, GALLERY_DECK_TOP, -0.70, 0.70);
	}
}
