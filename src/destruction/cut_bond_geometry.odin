package destruction

import "core:math"
import cooking "entasis:cooking"
import physics "entasis:physics"

Cut_Bond_Numerics :: enum u8
{
	Binary,
	Partition,
}

Cut_Bond_Measure :: struct
{
	origin, normal, centroid, narrowing: [3]f64,
	scale, area, area_error: f64,
}

// use the convex clipper's local 8*f32-epsilon policy. normalized coordinates
// keep products finite and translated geometry does not enlarge the tolerance
cut_bond_measure :: proc "contextless" (
	vertices: []physics.Vector3, bond_normal: physics.Vector3, inherited_scale: f64 = 0,
	numerics: Cut_Bond_Numerics = .Binary,
) -> (Cut_Bond_Measure, Cut_Bonds_Status)
{
	if len(vertices) < 3
	{
		return {}, .Sliver;
	}
	lo: [3]f64 = {f64(vertices[0].x), f64(vertices[0].y), f64(vertices[0].z)};
	hi: [3]f64 = lo;
	for vertex in vertices
	{
		point: [3]f64 = {f64(vertex.x), f64(vertex.y), f64(vertex.z)};
		for axis: int = 0; axis < 3; axis += 1
		{
			if !(abs(point[axis]) <= f64(math.F32_MAX))
			{
				return {}, .Invalid_Interface;
			}
			lo[axis] = min(lo[axis], point[axis]);
			hi[axis] = max(hi[axis], point[axis]);
		}
	}
	scale: f64 = max(inherited_scale, max(hi[0] - lo[0], max(hi[1] - lo[1], hi[2] - lo[2])));
	if !(scale > 0)
	{
		return {}, .Sliver;
	}
	normal: [3]f64 = {f64(bond_normal.x), f64(bond_normal.y), f64(bond_normal.z)};
	length: f64 = math.sqrt(cooking.convex_clip_dot64(normal, normal));
	if !(length > 0 && length <= math.F64_MAX)
	{
		return {}, .Invalid_Interface;
	}
	normal /= length;
	origin: physics.Vector3 = vertices[0];
	tolerance: f64 = 8 * f64(math.F32_EPSILON);
	absolute_normal: [3]f64 = {abs(normal[0]), abs(normal[1]), abs(normal[2])};
	narrowing: [3]f64;
	normalized_narrowing: [3]f64;
	quadratic_error: f64;
	if numerics == .Partition
	{
		// each endpoint of a difference can narrow by half an ULP. bound
		// their combined error for plane distance, convex turns and fan area
		for axis: int = 0; axis < 3; axis += 1
		{
			narrowing[axis] = f64(math.F32_EPSILON) * max(abs(lo[axis]), abs(hi[axis]));
		}
		normalized_narrowing = narrowing / scale;
		quadratic_error = 2 * (
			absolute_normal[0] * normalized_narrowing[1] * normalized_narrowing[2] +
			absolute_normal[1] * normalized_narrowing[0] * normalized_narrowing[2] +
			absolute_normal[2] * normalized_narrowing[0] * normalized_narrowing[1]);
	}
	ring_span: f64 = max(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]);
	plane_tolerance: f64 = max(tolerance * (ring_span / scale) if numerics == .Partition else tolerance,
		cooking.convex_clip_dot64(absolute_normal, narrowing) / scale);
	position_uncertainty: f64 = math.sqrt(cooking.convex_clip_dot64(narrowing, narrowing)) / scale;
	area2, area_error2: f64;
	moment: [3]f64;
	for vertex, index in vertices
	{
		local: [3]f64 = cooking.convex_clip_relative64(vertex, origin, scale);
		if abs(cooking.convex_clip_dot64(normal, local)) > plane_tolerance
		{
			return {}, .Nonplanar_Interface;
		}
		if index > 0 && index + 1 < len(vertices)
		{
			next: [3]f64 = cooking.convex_clip_relative64(vertices[index + 1], origin, scale);
			weight: f64 = cooking.convex_clip_dot64(normal, cooking.convex_clip_cross64(local, next));
			area2 += weight;
			moment += (local + next) * weight;
			if numerics == .Partition
			{
				local_projection: [3]f64 = cooking.convex_clip_cross64(normal, local);
				next_projection: [3]f64 = cooking.convex_clip_cross64(normal, next);
				linear_weights: [3]f64 = {
					abs(local_projection[0]) + abs(next_projection[0]),
					abs(local_projection[1]) + abs(next_projection[1]),
					abs(local_projection[2]) + abs(next_projection[2]),
				};
				area_error2 += cooking.convex_clip_dot64(linear_weights, normalized_narrowing) + quadratic_error;
			}
		}
	}
	if !(abs(area2) > tolerance)
	{
		return {}, .Sliver;
	}
	winding: f64 = 1;
	if area2 < 0
	{
		winding = -1;
	}
	for vertex, index in vertices
	{
		next: physics.Vector3 = vertices[(index + 1) % len(vertices)];
		edge: [3]f64 = cooking.convex_clip_relative64(next, vertex, scale);
		edge_squared: f64 = cooking.convex_clip_dot64(edge, edge);
		// a resolved partition ring can contain two distinct narrowed
		// intersections one ULP apart. keep both endpoints and measure
		// every turn against the same coordinate error as the full ring
		if edge_squared == 0 || (edge_squared <= tolerance*tolerance &&
			(numerics == .Binary || edge_squared > position_uncertainty*position_uncertainty))
		{
			return {}, .Sliver;
		}
		for point in vertices
		{
			delta: [3]f64 = cooking.convex_clip_relative64(point, vertex, scale);
			turn: f64 = winding * cooking.convex_clip_dot64(normal, cooking.convex_clip_cross64(edge, delta));
			delta_squared: f64 = cooking.convex_clip_dot64(delta, delta);
			turn_uncertainty: f64 = 64 * math.F64_EPSILON * math.sqrt(edge_squared * delta_squared);
			if numerics == .Partition
			{
				turn_uncertainty += position_uncertainty *
					(math.sqrt(edge_squared) + math.sqrt(delta_squared) + position_uncertainty);
			}
			if turn < -turn_uncertainty
			{
				return {}, .Nonconvex_Interface;
			}
		}
	}
	anchor: [3]f64 = {f64(origin.x), f64(origin.y), f64(origin.z)};
	return {origin=anchor, normal=normal, centroid=anchor + moment * (scale / (3 * area2)),
		narrowing=narrowing, scale=scale, area=0.5 * abs(area2) * scale * scale,
		area_error=0.5 * area_error2 * scale * scale}, .Ok;
}

cut_bond_distance :: proc "contextless" (
	point: physics.Vector3, origin, normal: [3]f64, offset: f64,
) -> f64
{
	local: [3]f64 = {f64(point.x) - origin[0], f64(point.y) - origin[1], f64(point.z) - origin[2]};
	return cooking.convex_clip_dot64(normal, local) - offset;
}

// keeps on-plane vertices unchanged, creates intersections only between strict
// opposite sides and rejects f32 intersections outside the local plane tolerance
cut_bond_half :: proc "contextless" (
	source, destination: []physics.Vector3, measure: Cut_Bond_Measure,
	normal: [3]f64, offset, tolerance: f64, side: cooking.Convex_Plane_Side,
) -> (int, Cut_Bonds_Status)
{
	count: int;
	for a, index in source
	{
		b: physics.Vector3 = source[(index + 1) % len(source)];
		da: f64 = cut_bond_distance(a, measure.origin, normal, offset);
		db: f64 = cut_bond_distance(b, measure.origin, normal, offset);
		if da * f64(side) >= -tolerance
		{
			if count == len(destination)
			{
				return 0, .Ambiguous_Cut;
			}
			destination[count] = a;
			count += 1;
		}
		if (da > tolerance && db < -tolerance) || (da < -tolerance && db > tolerance)
		{
			t: f64 = da / (da - db);
			point: physics.Vector3 = {f32(f64(a.x) + (f64(b.x) - f64(a.x)) * t),
				f32(f64(a.y) + (f64(b.y) - f64(a.y)) * t), f32(f64(a.z) + (f64(b.z) - f64(a.z)) * t)};
			if abs(cut_bond_distance(point, measure.origin, normal, offset)) > tolerance
			{
				return 0, .Narrowing_Failure;
			}
			if count == len(destination)
			{
				return 0, .Ambiguous_Cut;
			}
			destination[count] = point;
			count += 1;
		}
	}
	return count, .Ok;
}
