package simulation

import "base:intrinsics"
import core_math "core:math"
import "core:math/linalg"
import math "entasis:math"

Boundary_Finite_Number :: struct
{
	value, error: f64,
}

Boundary_Finite_Vector :: [3]Boundary_Finite_Number;

Boundary_Finite_Triangle :: struct
{
	e, f, n: Boundary_Finite_Vector,
	n2, orientation: Boundary_Finite_Number,
	outward_support: f64,
}

Boundary_Finite_Hull :: struct
{
	leaf: ^Boundary_Resolved_Leaf,
	triangles: []Boundary_Finite_Triangle,
	vertex: Boundary_Finite_Vector,
	has_vertex: Reference_State,
}

boundary_finite_sum :: #force_inline proc "contextless" (a, b: Boundary_Finite_Number) -> Boundary_Finite_Number
{
	value := a.value+b.value;
	back := value-a.value;
	residue := (a.value-(value-back))+(b.value-back);
	error := (a.error+b.error+abs(residue))*(1+8*core_math.F64_EPSILON);
	return {value, error};
}

boundary_finite_difference :: #force_inline proc "contextless" (a, b: Boundary_Finite_Number) -> Boundary_Finite_Number
{
	return boundary_finite_sum(a, {-b.value, b.error});
}

boundary_finite_product :: #force_inline proc "contextless" (a, b: Boundary_Finite_Number) -> Boundary_Finite_Number
{
	value := a.value*b.value;
	residue := intrinsics.fused_mul_add(a.value, b.value, -value);
	error := abs(a.value)*b.error+abs(b.value)*a.error+a.error*b.error+abs(residue);
	// the fused residue can itself underflow for very small products
	if abs(value) < core_math.F64_MIN/core_math.F64_EPSILON && a.value != 0 && b.value != 0
	{
		error += core_math.F64_MIN;
	}
	return {value, error*(1+8*core_math.F64_EPSILON)};
}

boundary_finite_vector :: #force_inline proc "contextless" (value: [3]f64) -> Boundary_Finite_Vector
{
	return {{value.x, 0}, {value.y, 0}, {value.z, 0}};
}

boundary_finite_vector_sum :: #force_inline proc "contextless" (a, b: Boundary_Finite_Vector) -> (sum: Boundary_Finite_Vector)
{
	#unroll for i in 0..<3
	{
		sum[i] = boundary_finite_sum(a[i], b[i]);
	}
	return;
}

boundary_finite_vector_difference :: #force_inline proc "contextless" (a, b: Boundary_Finite_Vector) -> (delta: Boundary_Finite_Vector)
{
	#unroll for i in 0..<3
	{
		delta[i] = boundary_finite_difference(a[i], b[i]);
	}
	return;
}

boundary_finite_scale :: #force_inline proc "contextless" (a: Boundary_Finite_Vector, b: f64) -> (scaled: Boundary_Finite_Vector)
{
	#unroll for i in 0..<3
	{
		scaled[i] = boundary_finite_product(a[i], {b, 0});
	}
	return;
}

boundary_finite_dot :: #force_inline proc "contextless" (a, b: Boundary_Finite_Vector) -> Boundary_Finite_Number
{
	first := boundary_finite_product(a.x, b.x);
	second := boundary_finite_product(a.y, b.y);
	third := boundary_finite_product(a.z, b.z);
	return boundary_finite_sum(boundary_finite_sum(first, second), third);
}

boundary_finite_cross :: #force_inline proc "contextless" (a, b: Boundary_Finite_Vector) -> (normal: Boundary_Finite_Vector)
{
	#unroll for i in 0..<3
	{
		j, k := (i+1)%3, (i+2)%3;
		left := boundary_finite_product(a[j], b[k]);
		right := boundary_finite_product(a[k], b[j]);
		normal[i] = boundary_finite_difference(left, right);
	}
	return;
}

boundary_finite_rotate :: proc "contextless" (leaf: Compound_Boundary_Leaf, point: Boundary_Finite_Vector) -> Boundary_Finite_Vector
{
	q := leaf.view.pose.orientation;
	if q.x == 0 && q.y == 0 && q.z == 0
	{
		return point;
	}
	axis := boundary_finite_vector({f64(q.x), f64(q.y), f64(q.z)});
	cross := boundary_finite_cross(axis, point);
	rotation := boundary_finite_vector_sum(boundary_finite_scale(cross, f64(q.w)), boundary_finite_cross(axis, cross));
	return boundary_finite_vector_sum(point, boundary_finite_scale(rotation, 2));
}

boundary_finite_signs :: proc "contextless" (difference: Boundary_Finite_Number) -> Boundary_Relation
{
	if !(abs(difference.value) <= core_math.F64_MAX)
	{
		return .Unresolved;
	}
	if difference.value < -difference.error
	{
		return .Positive;
	}
	if difference.value > difference.error
	{
		return .Separated;
	}
	return .Touching if difference.value == 0 && difference.error == 0 else .Unresolved;
}

boundary_finite_face_bounds :: proc "contextless" (distance: Boundary_Relation, bounds: [3]Boundary_Finite_Number) -> Boundary_Relation
{
	state := distance;
	for bound in bounds
	{
		if bound.value < -bound.error
		{
			return .Separated;
		}
		if !(bound.value >= bound.error)
		{
			state = .Unresolved;
		}
	}
	return state;
}

boundary_finite_edge :: proc "contextless" (a, b: Boundary_Finite_Vector, r2: Boundary_Finite_Number) -> Boundary_Relation
{
	edge := boundary_finite_vector_difference(b, a);
	length := boundary_finite_dot(edge, edge);
	if !(length.value > length.error)
	{
		return .Separated if length.value == 0 && length.error == 0 else .Unresolved;
	}
	from := boundary_finite_dot(a, edge);
	if from.value > from.error
	{
		return .Separated;
	}
	to := boundary_finite_dot(b, edge);
	if to.value < -to.error
	{
		return .Separated;
	}
	cross := boundary_finite_cross(a, edge);
	distance := boundary_finite_difference(boundary_finite_dot(cross, cross), boundary_finite_product(r2, length));
	state := boundary_finite_signs(distance);
	if state != .Separated && !(-from.value >= from.error && to.value >= to.error)
	{
		return .Unresolved;
	}
	return state;
}

boundary_finite_higher_overlap :: #force_inline proc "contextless" (a, b: Boundary_Relation) -> Boundary_Relation
{
	if a == .Positive || b == .Positive
	{
		return .Positive;
	}
	if a == .Unresolved || b == .Unresolved
	{
		return .Unresolved;
	}
	return .Touching if a == .Touching || b == .Touching else .Separated;
}

boundary_sphere_hull_pair :: #force_inline proc "contextless" (a, b: Compound_Boundary_Leaf) -> Reference_State
{
	return .Present if (a.type_id == SPHERE_TYPE_ID && b.type_id == CONVEX_HULL_TYPE_ID) ||
		(b.type_id == SPHERE_TYPE_ID && a.type_id == CONVEX_HULL_TYPE_ID) else .Missing;
}

boundary_finite_centroid :: proc "contextless" (hull: Compound_Boundary_Leaf) -> Boundary_Finite_Vector
{
	// the centroid numerator has the same supporting-plane sign as its mean
	centroid: Boundary_Finite_Vector;
	stored := (^Convex_Hull)(hull.view.shape);
	for i in 0..<boundary_vertex_count(hull)
	{
		point := boundary_finite_vector(boundary_f64(convex_hull_get_point(stored, i)));
		centroid = boundary_finite_vector_sum(centroid, point);
	}
	return boundary_finite_rotate(hull, centroid);
}

boundary_finite_triangle :: #force_inline proc "contextless" (anchor, previous, next, inward: Boundary_Finite_Vector) -> Boundary_Finite_Triangle
{
	e := boundary_finite_vector_difference(previous, anchor);
	f := boundary_finite_vector_difference(next, anchor);
	n := boundary_finite_cross(e, f);
	n2 := boundary_finite_dot(n, n);
	orientation: Boundary_Finite_Number;
	if n2.value > n2.error
	{
		orientation = boundary_finite_dot(n, inward);
	}
	return {e=e, f=f, n=n, n2=n2, orientation=orientation, outward_support=core_math.inf_f64(1)};
}

boundary_finite_hull :: proc "contextless" (hull: Compound_Boundary_Leaf, prepared: []Boundary_Finite_Hull) -> ^Boundary_Finite_Hull
{
	for &entry in prepared
	{
		if entry.leaf == hull.resolved || (entry.leaf.leaf.view.shape == hull.view.shape &&
			entry.leaf.leaf.view.pose.orientation == hull.view.pose.orientation)
		{
			return &entry;
		}
	}
	return nil;
}

boundary_finite_face_support :: proc "contextless" (hull: Compound_Boundary_Leaf, anchor: Boundary_Finite_Vector,
	frame: ^Boundary_Finite_Triangle,
) -> f64
{
	if !(frame.n2.value > frame.n2.error && abs(frame.orientation.value) > frame.orientation.error)
	{
		return core_math.inf_f64(1);
	}
	stored := (^Convex_Hull)(hull.view.shape);
	highest: f64;
	for i in 0..<boundary_vertex_count(hull)
	{
		point := boundary_finite_rotate(hull, boundary_finite_vector(boundary_f64(convex_hull_get_point(stored, i))));
		offset := boundary_finite_dot(frame.n, boundary_finite_vector_difference(point, anchor));
		if frame.orientation.value > frame.orientation.error
		{
			offset.value = -offset.value;
		}
		upper := core_math.nextafter_f64(offset.value+offset.error, core_math.inf_f64(1));
		if !(abs(upper) <= core_math.F64_MAX)
		{
			return core_math.inf_f64(1);
		}
		highest = max(highest, upper);
	}
	return highest;
}

boundary_prepare_finite_hulls :: proc "contextless" (geometry: ^Boundary_Geometry, tail: []Boundary_Active_Pair)
{
	// the complete active list retains the prefix of the worker's result
	// scratch. only its unused tail belongs to these translation-invariant frames
	if len(geometry.active) == 0 || len(tail) == 0
	{
		return;
	}
	bytes := len(tail)*size_of(Boundary_Active_Pair);
	entries := boundary_scratch_view(Boundary_Finite_Hull, raw_data(tail), bytes);
	if len(entries) < len(geometry.active)
	{
		return;
	}
	entries = entries[:len(geometry.active)];
	end := uintptr(raw_data(entries))+uintptr(len(entries)*size_of(Boundary_Finite_Hull));
	frames := boundary_scratch_view(Boundary_Finite_Triangle, rawptr(end), bytes-int(end-uintptr(raw_data(tail))));
	count: int;
	for entry in geometry.active
	{
		hull := entry.b if entry.a.leaf.type_id == SPHERE_TYPE_ID else entry.a;
		if hull.leaf.type_id != CONVEX_HULL_TYPE_ID || boundary_finite_hull(hull.leaf, entries[:count]) != nil
		{
			continue;
		}
		stored := (^Convex_Hull)(hull.leaf.view.shape);
		face_count := boundary_face_count(hull.leaf);
		triangle_count := int(stored.face_vertex_indices.length-stored.face_start_indices.memory[0])-2*face_count;
		if triangle_count > len(frames)
		{
			continue;
		}
		triangles := frames[:triangle_count];
		centroid := boundary_finite_centroid(hull.leaf);
		vertices := f64(boundary_vertex_count(hull.leaf));
		index: int;
		for face in 0..<face_count
		{
			anchor := boundary_finite_rotate(hull.leaf, boundary_finite_vector(boundary_face_local_vertex(hull.leaf, face, 0)));
			previous := boundary_finite_rotate(hull.leaf, boundary_finite_vector(boundary_face_local_vertex(hull.leaf, face, 1)));
			inward := boundary_finite_vector_difference(centroid, boundary_finite_scale(anchor, vertices));
			for i in 2..<boundary_face_vertices(hull.leaf, face)
			{
				next := boundary_finite_rotate(hull.leaf, boundary_finite_vector(boundary_face_local_vertex(hull.leaf, face, i)));
				triangles[index] = boundary_finite_triangle(anchor, previous, next, inward);
				if i == 2 && len(geometry.active) > 1
				{
					triangles[index].outward_support = boundary_finite_face_support(hull.leaf, anchor, &triangles[index]);
				}
				previous = next;
				index += 1;
			}
		}
		entries[count] = {leaf=hull, triangles=triangles};
		count += 1;
		frames = frames[triangle_count:];
	}
	geometry.finite_hulls = entries[:count];
}

boundary_finite_first_face :: proc "contextless" (hull: Compound_Boundary_Leaf, center: [3]f64) -> (first: int, greatest: f64)
{
	// stored planes choose a face to try. only finite vertex geometry certifies a result
	local := boundary_rotate(math.quaternion_conjugate(hull.view.pose.orientation), center-hull.center);
	stored := (^Convex_Hull)(hull.view.shape);
	greatest = -core_math.F64_MAX;
	for face in 0..<boundary_face_count(hull)
	{
		normal, offset := convex_hull_get_face_plane(stored, face);
		distance := linalg.dot(boundary_f64(normal), local)-f64(offset);
		if distance > greatest
		{
			first, greatest = face, distance;
		}
	}
	return;
}

boundary_finite_vertex :: #force_inline proc "contextless" (point: Boundary_Finite_Vector, r2: Boundary_Finite_Number) -> Boundary_Relation
{
	return boundary_finite_signs(boundary_finite_difference(boundary_finite_dot(point, point), r2));
}

boundary_finite_bounds_separated :: #force_inline proc "contextless" (hull: Compound_Boundary_Leaf, shift: Boundary_Finite_Vector,
	radius: Boundary_Finite_Number,
) -> Reference_State
{
	if hull.resolved != nil
	{
		// include the complete rotated extent to bound projection terms cancelled in any one axis
		lo, hi := hull.resolved.minimum, hull.resolved.maximum;
		extent := max(abs(lo.x), abs(hi.x))+max(abs(lo.y), abs(hi.y))+max(abs(lo.z), abs(hi.z));
		for bound, axis in shift
		{
			error := 64*core_math.F64_EPSILON*(extent+abs(bound.value)+radius.value)+bound.error;
			if bound.value+lo[axis]-radius.value > error || bound.value+hi[axis]+radius.value < -error
			{
				return .Present;
			}
		}
	}
	return .Missing;
}

boundary_sphere_hull_endpoint_positive :: proc "contextless" (a, b: Compound_Boundary_Leaf, geometry: ^Boundary_Geometry) -> Reference_State
{
	sphere, hull := a, b;
	if b.type_id == SPHERE_TYPE_ID
	{
		sphere, hull = b, a;
	}
	prepared := boundary_finite_hull(hull, geometry.finite_hulls);
	if prepared != nil
	{
		radius := Boundary_Finite_Number{value=f64((^Sphere)(sphere.view.shape).radius)};
		r2 := boundary_finite_product(radius, radius);
		shift := boundary_finite_vector_difference(boundary_finite_vector(hull.center), boundary_finite_vector(sphere.center));
		if boundary_finite_bounds_separated(hull, shift, radius) == .Present
		{
			return .Missing;
		}
		if prepared.has_vertex == .Present && boundary_finite_vertex(boundary_finite_vector_sum(prepared.vertex, shift), r2) == .Positive
		{
			return .Present;
		}
		face, distance := boundary_finite_first_face(hull, sphere.center);
		if distance > radius.value
		{
			stored := (^Convex_Hull)(hull.view.shape);
			index := int(stored.face_start_indices.memory[face]-stored.face_start_indices.memory[0])-2*face;
			frame := &prepared.triangles[index];
			if frame.outward_support <= core_math.F64_MAX
			{
				anchor := boundary_finite_rotate(hull, boundary_finite_vector(boundary_face_local_vertex(hull, face, 0)));
				height := boundary_finite_dot(frame.n, boundary_finite_vector_sum(anchor, shift));
				if frame.orientation.value > frame.orientation.error
				{
					height.value = -height.value;
				}
				// this triangle rules out center containment. every hull point
				// projects at or below height plus the outward vertex support
				if height.value < -height.error
				{
					bound := boundary_finite_sum(height, {value=frame.outward_support});
					if bound.value < -bound.error &&
						boundary_finite_signs(boundary_finite_difference(boundary_finite_product(bound, bound),
							boundary_finite_product(r2, frame.n2))) == .Separated
					{
						return .Missing;
					}
				}
			}
		}
	}
	return .Present if boundary_sphere_hull_relation(a, b, geometry) == .Positive else .Missing;
}

boundary_sphere_hull_relation :: proc "contextless" (a, b: Compound_Boundary_Leaf, geometry: ^Boundary_Geometry = nil) -> Boundary_Relation
{
	sphere, hull := a, b;
	if b.type_id == SPHERE_TYPE_ID
	{
		sphere, hull = b, a;
	}
	radius := Boundary_Finite_Number{value=f64((^Sphere)(sphere.view.shape).radius)};
	r2 := boundary_finite_product(radius, radius);
	shift := boundary_finite_vector_difference(boundary_finite_vector(hull.center), boundary_finite_vector(sphere.center));
	if boundary_finite_bounds_separated(hull, shift, radius) == .Present
	{
		return .Separated;
	}
	vertices := boundary_vertex_count(hull);
	count := f64(vertices);
	stored := (^Convex_Hull)(hull.view.shape);
	prepared: ^Boundary_Finite_Hull;
	frames: []Boundary_Finite_Triangle;
	if geometry != nil
	{
		prepared = boundary_finite_hull(hull, geometry.finite_hulls);
		if prepared != nil
		{
			frames = prepared.triangles;
			if prepared.has_vertex == .Present && boundary_finite_vertex(boundary_finite_vector_sum(prepared.vertex, shift), r2) == .Positive
			{
				return .Positive;
			}
		}
	}
	centroid: Boundary_Finite_Vector;
	if len(frames) == 0
	{
		centroid = boundary_finite_centroid(hull);
	}
	face_count := boundary_face_count(hull);
	first_face, _ := boundary_finite_first_face(hull, sphere.center);
	inside, outside: Reference_State = .Present, .Missing;
	nearest := Boundary_Relation.Separated;
	for step in 0..<face_count
	{
		face := first_face+step;
		if face >= face_count
		{
			face -= face_count;
		}
		anchor := boundary_finite_rotate(hull, boundary_finite_vector(boundary_face_local_vertex(hull, face, 0)));
		previous := boundary_finite_rotate(hull, boundary_finite_vector(boundary_face_local_vertex(hull, face, 1)));
		p := boundary_finite_vector_sum(anchor, shift);
		inward: Boundary_Finite_Vector;
		first_triangle: int;
		if len(frames) == 0
		{
			inward = boundary_finite_vector_difference(centroid, boundary_finite_scale(anchor, count));
		}
		else
		{
			// every preceding face fan contains two fewer triangles than vertices
			first_triangle = int(stored.face_start_indices.memory[face]-stored.face_start_indices.memory[0])-2*face;
		}
		q := boundary_finite_vector_sum(previous, shift);
		for i in 2..<boundary_face_vertices(hull, face)
		{
			next := boundary_finite_rotate(hull, boundary_finite_vector(boundary_face_local_vertex(hull, face, i)));
			r := boundary_finite_vector_sum(next, shift);
			for point, k in ([3]Boundary_Finite_Vector{p, q, r})
			{
				state := boundary_finite_vertex(point, r2);
				if state == .Positive
				{
					if prepared != nil
					{
						prepared.vertex = ([3]Boundary_Finite_Vector{anchor, previous, next})[k];
						prepared.has_vertex = .Present;
					}
					return .Positive;
				}
				nearest = boundary_finite_higher_overlap(nearest, state);
			}
			frame: Boundary_Finite_Triangle = ---;
			if len(frames) == 0
			{
				frame = boundary_finite_triangle(anchor, previous, next, inward);
			}
			else
			{
				frame = frames[first_triangle+i-2];
			}
			e, f, n, n2 := frame.e, frame.f, frame.n, frame.n2;
			if n2.value > n2.error
			{
				orientation := frame.orientation;
				height := boundary_finite_dot(n, p);
				if orientation.value > orientation.error
				{
					height.value = -height.value;
				}
				else if !(orientation.value < -orientation.error)
				{
					inside = .Missing;
				}
				if abs(orientation.value) > orientation.error
				{
					if height.value < height.error
					{
						inside = .Missing;
					}
					if height.value < -height.error
					{
						outside = .Present;
					}
				}
				delta := boundary_finite_difference(boundary_finite_product(height, height), boundary_finite_product(r2, n2));
				state := boundary_finite_signs(delta);
				if state != .Separated
				{
					// the normal component vanishes from the projected barycentric numerators
					u := boundary_finite_dot(boundary_finite_cross(p, f), n);
					v := boundary_finite_dot(boundary_finite_cross(e, p), n);
					u.value, v.value = -u.value, -v.value;
					w := boundary_finite_difference(n2, boundary_finite_sum(u, v));
					nearest = boundary_finite_higher_overlap(nearest, boundary_finite_face_bounds(state, {u, v, w}));
					if nearest == .Positive
					{
						return .Positive;
					}
				}
			}
			else if n2.value != 0 || n2.error != 0
			{
				inside = .Missing;
				nearest = boundary_finite_higher_overlap(nearest, .Unresolved);
			}
			nearest = boundary_finite_higher_overlap(nearest, boundary_finite_edge(p, q, r2));
			nearest = boundary_finite_higher_overlap(nearest, boundary_finite_edge(q, r, r2));
			nearest = boundary_finite_higher_overlap(nearest, boundary_finite_edge(r, p, r2));
			if nearest == .Positive
			{
				return .Positive;
			}
			previous, q = next, r;
		}
	}
	if inside == .Present && vertices >= 4 && face_count >= 4
	{
		return .Positive;
	}
	return nearest if outside == .Present else .Unresolved;
}
