package observation

import "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"
import presentation "entasis_tools:physics/presentation"
import scene "entasis_tools:physics/scene"

Masonry_Surface :: struct
{
	geometry: ^scene.Geometry,
	vertices, indices: int,
}

Masonry_Mesh :: [presentation.STYLE_COUNT]Masonry_Surface;

masonry_vertex :: proc(surface: ^Masonry_Surface, point: scene.Vec3)
{
	if geometry := surface.geometry; geometry != nil
	{
		geometry.vertices[surface.vertices] = point;
		for axis in 0 ..< 3
		{
			geometry.minimum[axis] = min(geometry.minimum[axis], point[axis]);
			geometry.maximum[axis] = max(geometry.maximum[axis], point[axis]);
		}
	}
	surface.vertices += 1;
}

masonry_polygon :: proc(surface: ^Masonry_Surface, first: int)
{
	for vertex in first+1 ..< surface.vertices-1
	{
		if geometry := surface.geometry; geometry != nil
		{
			geometry.indices[surface.indices] = u32(first);
			geometry.indices[surface.indices+1] = u32(vertex);
			geometry.indices[surface.indices+2] = u32(vertex+1);
		}
		surface.indices += 3;
	}
}

// pass a convex, outward-wound face. measure with nil geometry before filling
masonry_face :: proc(surface: ^Masonry_Surface, points: []scene.Vec3)
{
	first: int = surface.vertices;
	for point in points
	{
		masonry_vertex(surface, point);
	}
	masonry_polygon(surface, first);
}

// the two coordinates weight the second and third source vertices
Masonry_Clip_Vertex :: [2]f64;

// each span holds 3 + len(planes) vertices. the result borrows the final span
masonry_clip_triangle :: proc "contextless" (triangle: [3]physics.Vector3,
	planes: []cooking.Convex_Clip_Plane, polygon, scratch: []Masonry_Clip_Vertex) -> ([]Masonry_Clip_Vertex, scene.Status)
{
	if len(polygon) < 3
	{
		return nil, .Invalid_Data;
	}
	polygon[0], polygon[1], polygon[2] = {0, 0}, {1, 0}, {0, 1};
	input, output: []Masonry_Clip_Vertex = polygon, scratch;
	count: int = len(triangle);
	for plane in planes
	{
		if count < 3
		{
			return nil, .Ok;
		}
		affine: [3]f64;
		roundoff: f64;
		affine, roundoff = masonry_triangle_plane(triangle, plane);
		limit: int = min(count+1, len(output));
		length: int;
		previous: Masonry_Clip_Vertex = input[count-1];
		previous_distance: f64 = masonry_clip_distance(previous, affine, roundoff);
		for current in input[:count]
		{
			distance: f64 = masonry_clip_distance(current, affine, roundoff);
			if (previous_distance < 0 && distance > 0) || (previous_distance > 0 && distance < 0)
			{
				if length == limit
				{
					return nil, .Invalid_Data;
				}
				fraction: f64 = previous_distance/(previous_distance-distance);
				output[length] = previous+(current-previous)*fraction;
				length += 1;
			}
			if distance <= 0
			{
				if length == limit
				{
					return nil, .Invalid_Data;
				}
				output[length] = current;
				length += 1;
			}
			previous, previous_distance = current, distance;
		}
		input, output, count = output, input, length;
	}
	return input[:count] if count >= 3 else nil, .Ok;
}

masonry_triangle_plane :: proc "contextless" (triangle: [3]physics.Vector3,
	plane: cooking.Convex_Clip_Plane) -> ([3]f64, f64)
{
	dots: [3]f64;
	scale: f64 = abs(plane.offset);
	for point, index in triangle
	{
		x, y, z: f64 = f64(point.x)*f64(plane.normal.x), f64(point.y)*f64(plane.normal.y), f64(point.z)*f64(plane.normal.z);
		dots[index] = (x+y)+z;
		scale += abs(x)+abs(y)+abs(z);
	}
	// include the dot products, coefficient differences and affine evaluation
	return {dots[0]-plane.offset, dots[1]-dots[0], dots[2]-dots[0]}, 32*math.F64_EPSILON*scale;
}

masonry_clip_distance :: proc "contextless" (vertex: Masonry_Clip_Vertex, affine: [3]f64, roundoff: f64) -> f64
{
	distance: f64 = (affine[0]+affine[1]*vertex[0])+affine[2]*vertex[1];
	return 0 if abs(distance) <= roundoff else distance;
}

masonry_triangle_position :: proc "contextless" (triangle: [3]physics.Vector3, vertex: Masonry_Clip_Vertex) -> physics.Vector3
{
	a, b, c: physics.Vector3 = triangle[0], triangle[1], triangle[2];
	u, v: f64 = vertex[0], vertex[1];
	w: f64 = 1-u-v;
	return {
		f32((w*f64(a.x)+u*f64(b.x))+v*f64(c.x)),
		f32((w*f64(a.y)+u*f64(b.y))+v*f64(c.y)),
		f32((w*f64(a.z)+u*f64(b.z))+v*f64(c.z)),
	};
}
