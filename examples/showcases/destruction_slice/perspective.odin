// finite perspective admission clips the real hull-plane section to a camera cone
package destruction_slice

import collections "entasis:collections"
import math "entasis:math"

import core_math "core:math"
import physics "entasis:physics"

slice_perspective_validate :: proc "contextless" (request: ^Slice_Request) -> physics.Status
{
	for value in ([3]f32{request.origin.x, request.origin.y, request.origin.z})
	{
		if !(abs(value) <= core_math.F32_MAX)
		{
			return .Invalid_Argument;
		}
	}
	for boundary in request.boundaries
	{
		for value in ([3]f32{boundary.x, boundary.y, boundary.z})
		{
			if !(abs(value) <= core_math.F32_MAX)
			{
				return .Invalid_Argument;
			}
		}
		if abs(f64(math.vector3_dot(boundary, boundary))-1) > 1e-4 ||
			abs(math.vector3_dot(boundary, request.normal)) > 1e-4
		{
			return .Invalid_Argument;
		}
	}
	a, b: physics.Vector3 = request.boundaries[0], request.boundaries[1];
	cross: [3]f64 = {f64(a.y)*f64(b.z)-f64(a.z)*f64(b.y),
		f64(a.z)*f64(b.x)-f64(a.x)*f64(b.z), f64(a.x)*f64(b.y)-f64(a.y)*f64(b.x)};
	if cross == {}
	{
		return .Invalid_Argument;
	}
	projection: [3]f64 = {f64(request.normal.x)*f64(request.origin.x),
		f64(request.normal.y)*f64(request.origin.y), f64(request.normal.z)*f64(request.origin.z)};
	scale: f64 = max(1, abs(request.offset), abs(projection.x)+abs(projection.y)+abs(projection.z));
	if abs(projection.x+projection.y+projection.z-request.offset) > 32*f64(core_math.F32_EPSILON)*scale
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

slice_perspective_section :: proc "contextless" (
	hull: ^physics.Convex_Hull, pose: physics.Rigid_Pose, request: ^Slice_Request,
) -> collections.Presence_Status
{
	inverse: physics.Quaternion = math.quaternion_conjugate(pose.orientation);
	normal: physics.Vector3 = math.quaternion_transform(request.normal, inverse);
	offset: f64 = request.offset-(f64(request.normal.x)*f64(pose.position.x)+
		f64(request.normal.y)*f64(pose.position.y)+f64(request.normal.z)*f64(pose.position.z));
	boundaries: [2]physics.Vector3;
	origins: [2]f64;
	for boundary, side in request.boundaries
	{
		boundaries[side] = math.quaternion_transform(boundary, inverse);
		origins[side] = f64(boundary.x)*(f64(pose.position.x)-f64(request.origin.x))+
			f64(boundary.y)*(f64(pose.position.y)-f64(request.origin.y))+
			f64(boundary.z)*(f64(pose.position.z)-f64(request.origin.z));
	}
	lower, upper: f64 = core_math.F64_MAX, -core_math.F64_MAX;
	hit: collections.Presence_Status = .Missing;
	for face: int = 0; face < int(hull.face_start_indices.length); face += 1
	{
		start: int = int(hull.face_start_indices.memory[face]);
		end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
		segment: [2][3]f64;
		count, axis: int;
		for edge: int = start; edge < end; edge += 1
		{
			next: int = edge+1 if edge+1 < end else start;
			a: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[edge]));
			b: physics.Vector3 = physics.convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[next]));
			da: f64 = f64(normal.x)*f64(a.x)+f64(normal.y)*f64(a.y)+f64(normal.z)*f64(a.z)-offset;
			db: f64 = f64(normal.x)*f64(b.x)+f64(normal.y)*f64(b.y)+f64(normal.z)*f64(b.z)-offset;
			lower, upper = min(lower, da), max(upper, da);
			if (da <= 0 && db >= 0) || (da >= 0 && db <= 0)
			{
				points: [2][3]f64 = {{f64(a.x), f64(a.y), f64(a.z)}, {f64(b.x), f64(b.y), f64(b.z)}};
				crossings: int = 2;
				if da != db
				{
					points[0] += (points[1]-points[0])*(da/(da-db));
					crossings = 1;
				}
				for point in points[:crossings]
				{
					if count == 0
					{
						segment[0], count = point, 1;
					}
					else if count == 1 && point != segment[0]
					{
						for candidate: int = 1; candidate < 3; candidate += 1
						{
							if abs(point[candidate]-segment[0][candidate]) > abs(point[axis]-segment[0][axis])
							{
								axis = candidate;
							}
						}
						segment[1], count = point, 2;
						if segment[0][axis] > segment[1][axis]
						{
							segment[0], segment[1] = segment[1], segment[0];
						}
					}
					else if count == 2
					{
						if point[axis] < segment[0][axis]
						{
							segment[0] = point;
						}
						if point[axis] > segment[1][axis]
						{
							segment[1] = point;
						}
					}
				}
			}
		}
		if count == 0
		{
			continue;
		}
		if count == 1
		{
			segment[1] = segment[0];
		}
		// both halfspaces must admit the same point on this section segment
		minimum, maximum: f64 = 0, 1;
		for boundary, side in boundaries
		{
			a: f64 = origins[side]+f64(boundary.x)*segment[0].x+f64(boundary.y)*segment[0].y+f64(boundary.z)*segment[0].z;
			b: f64 = origins[side]+f64(boundary.x)*segment[1].x+f64(boundary.y)*segment[1].y+f64(boundary.z)*segment[1].z;
			if a < 0 && b < 0
			{
				maximum = -1;
				break;
			}
			if a < 0
			{
				minimum = max(minimum, a/(a-b));
			}
			else if b < 0
			{
				maximum = min(maximum, a/(a-b));
			}
		}
		if minimum <= maximum
		{
			hit = .Present;
		}
	}
	return hit if lower < 0 && upper > 0 else .Missing;
}
