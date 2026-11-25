package destruction_assets

import "core:math"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

@(private)
FRACTURE_TAPER_MOUTH :: [5][2]f64{{-1, -0.24}, {-0.32, -0.93}, {0.94, -0.57}, {0.74, 0.69}, {-0.44, 0.96}};
@(private)
FRACTURE_PRISM_MOUTH :: [4][2]f64{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
@(private)
FRACTURE_EVENT_SITES :: [3][3]f64{{-0.31, -0.21, 0.23}, {0.37, -0.14, 0.31}, {-0.08, 0.34, 0.27}};

@(private)
Fracture_Envelope_Frame :: struct
{
	origin, right, up, stroke: [3]f64,
	dual: [3][3]f64,
}

@(private)
Fracture_Footprint_Edge :: struct
{
	normal: [2]f64,
	offset: f64,
}

@(private)
fracture_widen_vector :: proc "contextless" (point: physics.Vector3) -> [3]f64
{
	return {f64(point.x), f64(point.y), f64(point.z)};
}

@(private)
fracture_rotate_vector64 :: proc "contextless" (rotation: [3][3]f64, point: [3]f64) -> [3]f64
{
	return {cooking.convex_clip_dot64(rotation[0], point), cooking.convex_clip_dot64(rotation[1], point),
		cooking.convex_clip_dot64(rotation[2], point)};
}

@(private)
fracture_envelope_dual :: proc "contextless" (right, up, stroke: [3]f64) -> [3][3]f64
{
	right_dual: [3]f64 = cooking.convex_clip_cross64(up, stroke);
	up_dual: [3]f64 = cooking.convex_clip_cross64(stroke, right);
	stroke_dual: [3]f64 = cooking.convex_clip_cross64(right, up);
	determinant: f64 = cooking.convex_clip_dot64(right, right_dual);
	return {right_dual/determinant, up_dual/determinant, stroke_dual/determinant};
}

@(private)
fracture_envelope_point :: proc "contextless" (frame: Fracture_Envelope_Frame, x, y, z: f64) -> [3]f64
{
	return frame.origin + frame.right*x + frame.up*y + frame.stroke*z;
}

@(private)
fracture_impact_clip_chord :: proc "contextless" (span: ^[2]f64, clearance, rate: f64)
{
	if rate < 0
	{
		span[0] = max(span[0], clearance/rate);
	}
	else if rate > 0
	{
		span[1] = min(span[1], clearance/rate);
	}
	else if clearance < 0
	{
		span^ = {1, 0};
	}
}

@(private)
fracture_build_envelope :: proc "contextless" (
	impact: ^Fracture_Impact, geometry: destruction.Session_Geometry, hull: ^physics.Convex_Hull,
	rotation: [3][3]f64, center: [3]f64, frame: Fracture_Envelope_Frame, width, height, mouth, depth: f64,
)
{
	corners: [len(FRACTURE_TAPER_MOUTH)][2]f64;
	footprint: [len(corners)]Fracture_Footprint_Edge;
	prism: [len(FRACTURE_PRISM_MOUTH)][2]f64 = FRACTURE_PRISM_MOUTH;
	taper: [len(FRACTURE_TAPER_MOUTH)][2]f64 = FRACTURE_TAPER_MOUTH;
	authored: [][2]f64 = prism[:];
	for index in 0 ..< int(hull.point_count)
	{
		body: [3]f64 = center + fracture_rotate_vector64(rotation, fracture_widen_vector(physics.convex_hull_get_point(hull, index)));
		point: [3]f64 = fracture_rotate_vector64(frame.dual, body-frame.origin);
		if abs(point.x) > width || abs(point.y) > height || point.z < mouth || point.z > depth
		{
			authored = taper[:];
			break;
		}
	}
	for corner, index in authored
	{
		corners[index] = {corner.x*width, corner.y*height};
	}
	for index in 0 ..< len(authored)
	{
		point: [2]f64 = corners[index];
		edge: [2]f64 = corners[(index+1)%len(authored)] - point;
		normal: [2]f64 = {edge.y, -edge.x};
		footprint[index] = {normal, normal.x*point.x+normal.y*point.y};
	}
	entry: f64 = mouth;
	for member in geometry.members
	{
		chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
		shape: ^physics.Convex_Hull = &geometry.asset.shape_slots[int(chunk.shape_slot)].hull;
		member_center: [3]f64 = cooking.convex_clip_relative64(chunk.local_pose.position, geometry.local_center, 1);
		member_rotation: [3][3]f64 = destruction.asset_cut_rotation(chunk.local_pose.orientation);
		entry = fracture_envelope_mouth_entry(entry, frame, corners[:len(authored)], footprint[:len(authored)],
			shape, member_center, member_rotation);
	}
	alignment: [len(impact.planes)]f64;
	fracture_envelope_add_plane(impact, &alignment, frame, {0, 0, -1}, fracture_envelope_point(frame, 0, 0, entry));
	if len(authored) == len(FRACTURE_PRISM_MOUTH)
	{
		fracture_envelope_add_plane(impact, &alignment, frame, {0, 0, 1}, fracture_envelope_point(frame, 0, 0, depth));
	}
	for edge, index in footprint[:len(authored)]
	{
		slope: f64;
		if len(authored) == len(FRACTURE_TAPER_MOUTH)
		{
			slope = (edge.normal.x*0.12*width + edge.normal.y*0.06*height - edge.offset)/(depth-entry);
		}
		pivot: [3]f64 = fracture_envelope_point(frame, corners[index].x, corners[index].y, entry);
		fracture_envelope_add_plane(impact, &alignment, frame, {edge.normal.x, edge.normal.y, -slope}, pivot);
	}
}

@(private)
fracture_envelope_add_plane :: proc "contextless" (
	impact: ^Fracture_Impact, alignment: ^[6]f64, frame: Fracture_Envelope_Frame, coefficient, pivot: [3]f64,
)
{
	normal: [3]f64 = frame.dual[0]*coefficient.x + frame.dual[1]*coefficient.y + frame.dual[2]*coefficient.z;
	length: f64 = math.sqrt(cooking.convex_clip_dot64(normal, normal));
	unit: [3]f64 = normal/length;
	axis: physics.Vector3 = {f32(unit.x), f32(unit.y), f32(unit.z)};
	// only the stroke-dual term projects along the stroke, so prism sides tie exactly
	along: f64 = coefficient.z/length;
	slot: int = impact.plane_count;
	for slot > 0 && alignment[slot-1] < along
	{
		impact.planes[slot] = impact.planes[slot-1];
		alignment[slot] = alignment[slot-1];
		slot -= 1;
	}
	impact.planes[slot] = {axis, cooking.convex_clip_dot64(fracture_widen_vector(axis), pivot)};
	alignment[slot] = along;
	impact.plane_count += 1;
}

@(private)
fracture_envelope_mouth_entry :: proc "contextless" (
	entry: f64, frame: Fracture_Envelope_Frame, corners: [][2]f64, footprint: []Fracture_Footprint_Edge,
	hull: ^physics.Convex_Hull, center: [3]f64, rotation: [3][3]f64,
) -> f64
{
	earliest: f64 = entry;
	// the clipped solid's extrema come from hull edges or footprint corner lines
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		first, end := fracture_hull_face(hull, face);
		vertex: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[end-1]));
		a: [3]f64 = fracture_rotate_vector64(frame.dual, center-frame.origin + fracture_rotate_vector64(rotation, fracture_widen_vector(vertex)));
		for slot in first ..< end
		{
			vertex = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[slot]));
			b: [3]f64 = fracture_rotate_vector64(frame.dual, center-frame.origin + fracture_rotate_vector64(rotation, fracture_widen_vector(vertex)));
			if min(a.z, b.z) < earliest
			{
				delta: [3]f64 = b-a;
				span: [2]f64 = {0, 1};
				for edge in footprint
				{
					which: f64 = edge.normal.x*a.x + edge.normal.y*a.y;
					rate: f64 = edge.normal.x*delta.x + edge.normal.y*delta.y;
					fracture_impact_clip_chord(&span, edge.offset-which, rate);
				}
				if span[0] <= span[1]
				{
					earliest = min(earliest, a.z+delta.z*(span[0] if delta.z >= 0 else span[1]));
				}
			}
			a = b;
		}
	}
	// use the inverse of the same widened member transform as the edge walk
	member_dual: [3][3]f64 = fracture_envelope_dual({rotation[0].x, rotation[1].x, rotation[2].x},
		{rotation[0].y, rotation[1].y, rotation[2].y}, {rotation[0].z, rotation[1].z, rotation[2].z});
	advance: [3]f64 = fracture_rotate_vector64(member_dual, frame.stroke);
	for corner in corners
	{
		origin: [3]f64 = fracture_rotate_vector64(member_dual, fracture_envelope_point(frame, corner.x, corner.y, 0)-center);
		span: [2]f64 = {-max(f64), earliest};
		for face in 0 ..< int(hull.face_start_indices.length)
		{
			axis, offset := physics.convex_hull_get_face_plane(hull, face);
			normal: [3]f64 = fracture_widen_vector(axis);
			fracture_impact_clip_chord(&span, f64(offset)-cooking.convex_clip_dot64(normal, origin),
				cooking.convex_clip_dot64(normal, advance));
		}
		if span[0] <= span[1]
		{
			earliest = span[0];
		}
	}
	return earliest;
}

@(private)
fracture_impact_contains_body_point :: proc "contextless" (impact: ^Fracture_Impact, point: [3]f64) -> collections.Presence_Status
{
	for plane in impact.planes[:impact.plane_count]
	{
		if cooking.convex_clip_dot64(fracture_widen_vector(plane.normal), point) > plane.offset
		{
			return .Missing;
		}
	}
	return .Present;
}

@(private)
fracture_centered_site_interior :: proc "contextless" (
	site: physics.Vector3, impact: ^Fracture_Impact, hull: ^physics.Convex_Hull,
	rotation: [3][3]f64, center: [3]f64,
) -> collections.Presence_Status
{
	point: [3]f64 = fracture_widen_vector(site);
	if fracture_impact_contains_body_point(impact, point) == .Missing
	{
		return .Missing;
	}
	relative: [3]f64 = point-center;
	local: [3]f64 = relative.x*rotation[0] + relative.y*rotation[1] + relative.z*rotation[2];
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		if !(cooking.convex_clip_dot64(fracture_widen_vector(normal), local) < f64(offset))
		{
			return .Missing;
		}
	}
	return .Present;
}
