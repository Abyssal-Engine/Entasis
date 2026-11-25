package simulation

import math "entasis:math"
import engine_memory "entasis:memory"

import "base:runtime"
import core_math "core:math"
import "core:math/linalg"

Contact_Region_Feature_Kind :: enum u8
{
	Face,
	Edge,
	Vertex,
}

Contact_Region_Feature :: struct
{
	kind: Contact_Region_Feature_Kind,
	first, second: int,
}

Contact_Region_Key :: struct
{
	leaf_a, leaf_b: int,
	feature_a, feature_b: Contact_Region_Feature,
}

Boundary_Patch_Limit_Kind :: enum u8
{
	Source_Ring,
	Incident_Ring,
	Incident_Vertex,
	Source_Column,
	Incident_Column,
	Source_Section,
	Incident_Section,
	Depth,
}

Boundary_Patch_Limit :: struct
{
	kind: Boundary_Patch_Limit_Kind,
	leaf, face, edge: int,
}

Contact_Region_Point_Kind :: enum u8
{
	Native,
	Clipped,
	Interior_Section,
	Recovered,
}

Contact_Region_Point_Key :: struct
{
	kind: Contact_Region_Point_Kind,
	side: Collision_Task_Route_Order,
	ambiguous: Reference_State,
	witness_a, witness_b: Contact_Region_Feature,
	source_face, incident_face: int,
	limits: [2]Boundary_Patch_Limit,
	section: Boundary_Patch_Limit,
}

collision_region_offset_point_key :: proc "contextless" (key: ^Contact_Region_Point_Key, a_base, b_base: int)
{
	if key.kind != .Clipped && key.kind != .Interior_Section
	{
		return;
	}
	source, incident := a_base, b_base;
	if key.side == .Flipped
	{
		source, incident = b_base, a_base;
	}
	limits := [3]^Boundary_Patch_Limit{&key.limits[0], &key.limits[1], &key.section};
	count := 3 if key.kind == .Interior_Section else 2;
	for limit in limits[:count]
	{
		switch limit.kind
		{
		case .Source_Ring, .Source_Column, .Source_Section:
			limit.leaf += source;
		case .Incident_Ring, .Incident_Vertex, .Incident_Column, .Incident_Section:
			limit.leaf += incident;
		case .Depth:
		}
	}
}

Contact_Region_Point :: struct
{
	key: Contact_Region_Point_Key,
	pa, pb: [3]f64,
	error_a, error_b, reach: f64,
}

Boundary_Face_Contact :: struct
{
	pair: ^Compound_Boundary_Pair,
	a, b, source, opponent: Compound_Boundary_Leaf,
	side: Collision_Task_Route_Order,
	face: int,
	outward: [3]f64,
	height, depth: f64,
	covers: []^Boundary_Resolved_Leaf,
	covers_prepared: Reference_State,
}

boundary_face_vertices :: proc "contextless" (leaf: Compound_Boundary_Leaf, face: int) -> int
{
	if leaf.type_id == BOX_TYPE_ID
	{
		return 4;
	}
	start, end, _ := convex_hull_face_range_validated((^Convex_Hull)(leaf.view.shape), face);
	return end-start;
}

boundary_face_local_vertex :: proc "contextless" (leaf: Compound_Boundary_Leaf, face, i: int) -> [3]f64
{
	local: [3]f64;
	if leaf.type_id == BOX_TYPE_ID
	{
		box := (^Box)(leaf.view.shape);
		half := [3]f64{f64(box.half_width), f64(box.half_height), f64(box.half_length)};
		k := face/2;
		local[k] = half[k] if face%2 == 0 else -half[k];
		local[(k+1)%3] = half[(k+1)%3] if i==1 || i==2 else -half[(k+1)%3];
		local[(k+2)%3] = half[(k+2)%3] if i>=2 else -half[(k+2)%3];
	}
	else
	{
		hull := (^Convex_Hull)(leaf.view.shape);
		start := int(hull.face_start_indices.memory[face]);
		local = boundary_f64(convex_hull_get_point(hull, int(hull.face_vertex_indices.memory[start+i])));
	}
	return local;
}

boundary_face_vertex_ordinal :: proc "contextless" (leaf: Compound_Boundary_Leaf, face, i: int) -> int
{
	if leaf.type_id == BOX_TYPE_ID
	{
		p := boundary_face_local_vertex(leaf, face, i);
		ordinal: int;
		for axis in 0..<3
		{
			if p[axis] > 0
			{
				ordinal |= 1 << uint(axis);
			}
		}
		return ordinal;
	}
	hull := (^Convex_Hull)(leaf.view.shape);
	return int(hull.face_vertex_indices.memory[int(hull.face_start_indices.memory[face])+i]);
}

boundary_face_vertex :: proc "contextless" (leaf: Compound_Boundary_Leaf, face, i: int) -> [3]f64
{
	return leaf.center+boundary_rotate(leaf.view.pose.orientation, boundary_face_local_vertex(leaf, face, i));
}

boundary_support_feature :: proc "contextless" (leaf: Compound_Boundary_Leaf, outward: [3]f64) -> Contact_Region_Feature
{
	first, second := -1, -1;
	count: int;
	// find the support in local coordinates so translation does not change
	// which registered features remain distinguishable along this axis
	local_outward := boundary_rotate(math.quaternion_conjugate(leaf.view.pose.orientation), outward);
	peak := -core_math.F64_MAX;
	support: int;
	for i in 0..<boundary_vertex_count(leaf)
	{
		p := linalg.dot(boundary_local_vertex(leaf, i), local_outward);
		if p > peak
		{
			peak, support = p, i;
		}
	}
	for i in 0..<boundary_vertex_count(leaf)
	{
		local := boundary_local_vertex(leaf, i);
		projected := linalg.dot(local, local_outward);
		error := 12*f64(core_math.F32_EPSILON)*linalg.length(local);
		if peak-projected > error
		{
			continue;
		}
		if count == 0
		{
			first = i;
		}
		else if count == 1
		{
			second = i;
		}
		count += 1;
	}
	if count >= 3
	{
		face := -1;
		alignment: f64;
		for f in 0..<boundary_face_count(leaf)
		{
			n, _ := boundary_local_plane(leaf, f);
			value := linalg.dot(n, local_outward);
			if value <= alignment
			{
				continue;
			}
			on_face: int;
			for i in 0..<boundary_face_vertices(leaf, f)
			{
				p := boundary_face_local_vertex(leaf, f, i);
				if peak-linalg.dot(p, local_outward) <= 12*f64(core_math.F32_EPSILON)*linalg.length(p)
				{
					on_face += 1;
				}
			}
			if on_face == count
			{
				face, alignment = f, value;
			}
		}
		if face >= 0
		{
			return {.Face, face, 0};
		}
	}
	if count == 2
	{
		for face in 0..<boundary_face_count(leaf)
		{
			vertex_count := boundary_face_vertices(leaf, face);
			previous := boundary_face_vertex_ordinal(leaf, face, vertex_count-1);
			for i in 0..<vertex_count
			{
				current := boundary_face_vertex_ordinal(leaf, face, i);
				if min(previous, current) == first && max(previous, current) == second
				{
					return {.Edge, first, second};
				}
				previous = current;
			}
		}
	}
	return {.Vertex, support, 0};
}

boundary_contact_region_key :: proc "contextless" (a, b: Compound_Boundary_Leaf, n: [3]f64) -> Contact_Region_Key
{
	return {a.ordinal, b.ordinal, boundary_support_feature(a, -n), boundary_support_feature(b, n)};
}

boundary_contact_region_point :: proc "contextless" (
	a, b: Compound_Boundary_Leaf, pa, pb: [3]f64, key: Contact_Region_Point_Key,
) -> Contact_Region_Point
{
	return {key, pa, pb, boundary_error(a, pa), boundary_error(b, pb),
		max(linalg.length(pa-a.center), linalg.length(pb-b.center))};
}

boundary_point_feature :: proc "contextless" (
	leaf: Compound_Boundary_Leaf, point: [3]f64, error: f64,
) -> (Contact_Region_Feature, Reference_State)
{
	local := boundary_rotate(math.quaternion_conjugate(leaf.view.pose.orientation), point-leaf.center);
	tolerance := error*error;
	vertex := -1;
	for i in 0..<boundary_vertex_count(leaf)
	{
		if linalg.length2(boundary_local_vertex(leaf, i)-local) <= tolerance
		{
			if vertex >= 0
			{
				return {}, .Missing;
			}
			vertex = i;
		}
	}
	if vertex >= 0
	{
		return {.Vertex, vertex, 0}, .Present;
	}
	face := -1;
	face_count: int;
	edge: Contact_Region_Feature;
	on_edge: Reference_State;
	for f in 0..<boundary_face_count(leaf)
	{
		n, h := boundary_local_plane(leaf, f);
		if abs(linalg.dot(n, local)-h) > error
		{
			continue;
		}
		face, face_count = f, face_count+1;
		count := boundary_face_vertices(leaf, f);
		previous := boundary_face_vertex_ordinal(leaf, f, count-1);
		start := boundary_local_vertex(leaf, previous);
		for i in 0..<count
		{
			current := boundary_face_vertex_ordinal(leaf, f, i);
			end := boundary_local_vertex(leaf, current);
			segment := end-start;
			length_squared := linalg.length2(segment);
			if length_squared > 0
			{
				t := clamp(linalg.dot(local-start, segment)/length_squared, f64(0), f64(1));
				if linalg.length2(local-(start+t*segment)) <= tolerance
				{
					candidate := Contact_Region_Feature{.Edge, min(previous, current), max(previous, current)};
					if on_edge == .Present && candidate != edge
					{
						return {}, .Missing;
					}
					edge, on_edge = candidate, .Present;
				}
			}
			previous, start = current, end;
		}
	}
	if on_edge == .Present
	{
		return edge, .Present;
	}
	if face_count == 1
	{
		return {.Face, face, 0}, .Present;
	}
	return {}, .Missing;
}

boundary_contact_region_native_point :: proc "contextless" (
	a, b: Compound_Boundary_Leaf, pa, pb, normal: [3]f64, kind: Contact_Region_Point_Kind,
) -> Contact_Region_Point
{
	point := boundary_contact_region_point(a, b, pa, pb, {kind=kind, ambiguous=.Present});
	fa, found_a := boundary_point_feature(a, pa, point.error_a);
	fb, found_b := boundary_point_feature(b, pb, point.error_b);
	point.key.witness_a, point.key.witness_b = fa, fb;
	if found_a == .Missing || found_b == .Missing
	{
		return point;
	}
	if fa.kind == .Vertex || fb.kind == .Vertex
	{
		point.key.ambiguous = .Missing;
	}
	else if fa.kind == .Edge && fb.kind == .Edge
	{
		ea := boundary_rotate(a.view.pose.orientation, boundary_local_vertex(a, fa.second)-boundary_local_vertex(a, fa.first));
		eb := boundary_rotate(b.view.pose.orientation, boundary_local_vertex(b, fb.second)-boundary_local_vertex(b, fb.first));
		// a projected edge intersection fixes one point only when both
		// directed edges resolve a transverse crossing in the contact plane
		la, lb := linalg.length(ea), linalg.length(eb);
		error := 2*(point.error_a*lb+point.error_b*la)+12*f64(core_math.F32_EPSILON)*la*lb;
		if abs(linalg.dot(linalg.cross(ea, eb), normal)) > error
		{
			point.key.ambiguous = .Missing;
		}
	}
	return point;
}

boundary_face_native :: proc "contextless" (
	face: ^Boundary_Face_Contact, set: ^Compound_Boundary_Contacts,
) -> (Reference_State, Physics_Status)
{
	n := face.outward;
	near := boundary_error(face.a, face.b.center) +
		boundary_error(face.b, face.a.center);
	a, b := face.a, face.b;
	shift := n*(face.depth+near);
	if face.side == .Expected
	{
		a = boundary_translated(a, shift);
	}
	else
	{
		b = boundary_translated(b, shift);
	}
	gap := boundary_signed_plane(a, b, n if face.side == .Expected else -n);
	margin := core_math.nextafter_f32(f32(max(f64(0), gap)+near), core_math.inf_f32(1));
	manifold, status := boundary_native(face.pair, a, b, margin);
	if status != .Ok
	{
		return .Missing, status;
	}
	if manifold.count == 0
	{
		return .Missing, .Ok;
	}
	row_normal := boundary_f64(manifold.normal);
	oriented := row_normal if face.side == .Expected else -row_normal;
	if linalg.dot(oriented, n) < 1-64*f64(core_math.F32_EPSILON)
	{
		return .Missing, .Ok;
	}
	// the detailed task identifies the feature. this clipped patch belongs
	// to the registered plane, including its exact cap/roof normal
	row_normal = n if face.side == .Expected else -n;
	motion_a := a.center-face.a.center;
	motion_b := b.center-face.b.center;
	accepted: Reference_State;
	for row in manifold.contacts[:manifold.count]
	{
		anchor := a.center+boundary_f64(row.offset);
		pa, va := boundary_witness(a, anchor, -row_normal);
		pb, vb := boundary_witness(b, anchor, row_normal);
		if va == .Missing || vb == .Missing
		{
			continue;
		}
		pa -= motion_a;
		pb -= motion_b;
		// project the detailed task's incident feature onto this finite
		// face at the original pose. both witnesses follow this contact line
		incident := pa if face.side == .Expected else pb;
		on_face := incident + n*(face.height-linalg.dot(incident, n));
		local := boundary_rotate(math.quaternion_conjugate(face.source.view.pose.orientation), on_face-face.source.center);
		inside := Reference_State.Present;
		for i in 0..<boundary_face_count(face.source)
		{
			axis, h := boundary_local_plane(face.source, i);
			if linalg.dot(local, axis) > h+near
			{
				inside = .Missing;
				break;
			}
		}
		if inside == .Missing
		{
			continue;
		}
		if face.side == .Expected
		{
			pb = on_face;
		}
		else
		{
			pa = on_face;
		}
		footprint := boundary_line(face.opponent, on_face, n, near);
		if footprint.lo > footprint.hi || footprint.lo > f64(face.pair.margin)+near || footprint.hi < -near
		{
			continue;
		}
		ea, sa := boundary_exposed(face.pair, face.pair.a, face.a, face.b, pa, -row_normal);
		if sa != .Ok
		{
			return .Missing, sa;
		}
		if ea == .Missing
		{
			continue;
		}
		eb, sb := boundary_exposed(face.pair, face.pair.b, face.b, face.a, pb, row_normal);
		if sb != .Ok
		{
			return .Missing, sb;
		}
		depth := linalg.dot(pb-pa, row_normal);
		if eb == .Missing || depth < -f64(face.pair.margin) || (face.depth > 0 && depth <= 0) ||
		(face.depth < 0 && depth >= 0)
		{
			continue;
		}
		if face.pair.polyhedral == .Present && depth > 0 &&
			(boundary_line(face.a, pb, {}, boundary_error(face.a, pb)).lo > 0 ||
			 boundary_line(face.b, pa, {}, boundary_error(face.b, pa)).lo > 0)
		{
			continue;
		}
		boundary_add_contact(set, {normal=boundary_f32(row_normal), offset=boundary_f32(pb), depth=f32(depth),
			feature_id=collision_child_feature_id(int(face.a.feature_part), int(face.b.feature_part), row.feature_id)});
		accepted = .Present;
	}
	return accepted, .Ok;
}

boundary_face_entered_obstacle :: proc "contextless" (face: ^Boundary_Face_Contact) -> (Reference_State, Physics_Status)
{
	if face.depth <= 0
	{
		return .Missing, .Ok;
	}
	pair := face.pair;
	d := face.outward if face.side == .Expected else -face.outward;
	ca: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&ca, pair.a, pair);
	if status != .Ok
	{
		return .Missing, status;
	}
	for
	{
		a, fa, sa := collision_boundary_next(&ca, pair);
		if sa != .Ok || fa == .Missing
		{
			return .Missing, sa;
		}
		cb: Compound_Boundary_Cursor;
		status = collision_boundary_cursor(&cb, pair.b, pair);
		if status != .Ok
		{
			return .Missing, status;
		}
		for
		{
			b, fb, sb := collision_boundary_next(&cb, pair);
			if sb != .Ok
			{
				return .Missing, sb;
			}
			if fb == .Missing
			{
				break;
			}
			if a.view.shape == face.a.view.shape && b.view.shape == face.b.view.shape &&
			a.view.pose == face.a.view.pose && b.view.pose == face.b.view.pose
			{
				continue;
			}
			_, end, s := boundary_extension(pair, a, b, d, face.depth, .Relation);
			if s != .Ok
			{
				return .Missing, s;
			}
			if end == .Positive || end == .Unresolved
			{
				_, initial, start_status := boundary_extension(pair, a, b, d, 0, .Relation);
				if start_status != .Ok
				{
					return .Missing, start_status;
				}
				if initial != .Positive
				{
					return .Present, .Ok;
				}
			}
		}
	}
}

boundary_patch_sample :: proc "contextless" (face: ^Boundary_Face_Contact, p: [3]f64,
	set: ^Compound_Boundary_Contacts) -> Physics_Status
{
	n := face.outward;
	opposite := boundary_line(face.opponent, p, n);
	if opposite.lo > opposite.hi || opposite.lo > f64(face.pair.margin) || opposite.hi < 0
	{
		return .Ok;
	}
	root := face.pair.b if face.side == .Expected else face.pair.a;
	exposed, status := boundary_exposed(face.pair, root, face.source, face.opponent, p, n);
	if status != .Ok || exposed == .Missing
	{
		return status;
	}
	q := p+n*opposite.lo;
	depth := -opposite.lo;
	if depth > 0 && boundary_line(face.source, q, {}, boundary_error(face.source, q)).lo > 0
	{
		return .Ok;
	}
	root = face.pair.a if face.side == .Expected else face.pair.b;
	exposed, status = boundary_exposed(face.pair, root, face.opponent, face.source, q, -n);
	if exposed == .Present && status == .Ok
	{
		normal, pb := n, p;
		if face.side == .Flipped
		{
			normal, pb = -n, q;
		}
		boundary_add_contact(set, {normal=boundary_f32(normal), offset=boundary_f32(pb), depth=f32(depth),
			feature_id=collision_child_feature_id(int(face.a.feature_part), int(face.b.feature_part), i32(face.face))});
	}
	return status;
}

boundary_patch_next :: proc "contextless" (face: ^Boundary_Face_Contact, cursor: ^Compound_Boundary_Cursor) -> (Compound_Boundary_Leaf, Reference_State, Physics_Status)
{
	if face.covers_prepared == .Present
	{
		if cursor.next >= len(face.covers)
		{
			return {}, .Missing, .Ok;
		}
		leaf := face.covers[cursor.next].leaf;
		cursor.next += 1;
		return leaf, .Present, .Ok;
	}
	return collision_boundary_next(cursor, face.pair);
}

Boundary_Patch_Endpoints :: struct
{
	values: [64]f64,
	count: int,
	overflow: Reference_State,
}

boundary_patch_endpoint_add :: proc "contextless" (block: ^Boundary_Patch_Endpoints, endpoint: f64)
{
	lo, hi := 0, block.count;
	for lo < hi
	{
		middle := (lo+hi)/2;
		if block.values[middle] < endpoint
		{
			lo = middle+1;
		}
		else
		{
			hi = middle;
		}
	}
	if lo < block.count && block.values[lo] == endpoint
	{
		return;
	}
	if block.count < len(block.values)
	{
		block.count += 1;
	}
	else
	{
		block.overflow = .Present;
	}
	for index := block.count-1; index > lo; index -= 1
	{
		block.values[index] = block.values[index-1];
	}
	if lo < block.count
	{
		block.values[lo] = endpoint;
	}
}

boundary_patch_endpoints :: proc "contextless" (face: ^Boundary_Face_Contact, p, d: [3]f64,
	span: Boundary_Interval, block: ^Boundary_Patch_Endpoints) -> Physics_Status
{
	root := face.pair.b if face.side == .Expected else face.pair.a;
	cursor: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&cursor, root, face.pair);
	if status != .Ok
	{
		return status;
	}
	start_point, end_point := p+d*span.lo, p+d*span.hi;
	for
	{
		cover, found, next_status := boundary_patch_next(face, &cursor);
		if next_status != .Ok || found == .Missing
		{
			return next_status;
		}
		if boundary_same_leaf(cover, face.source) == .Present
		{
			continue;
		}
		if cover.resolved != nil
		{
			error := 2*max(boundary_error(cover, start_point), boundary_error(cover, end_point));
			disjoint: Reference_State;
			for axis in 0..<3
			{
				lo := cover.center[axis]+cover.resolved.minimum[axis];
				hi := cover.center[axis]+cover.resolved.maximum[axis];
				if max(start_point[axis], end_point[axis])+error < lo || hi+error < min(start_point[axis], end_point[axis])
				{
					disjoint = .Present;
					break;
				}
			}
			if disjoint == .Present
			{
				continue;
			}
		}
		section := boundary_line(cover, p, d);
		if section.lo <= section.hi
		{
			if span.lo < section.lo && section.lo < span.hi
			{
				boundary_patch_endpoint_add(block, section.lo);
			}
			if span.lo < section.hi && section.hi < span.hi
			{
				boundary_patch_endpoint_add(block, section.hi);
			}
		}
	}
}

boundary_patch_line :: proc "contextless" (face: ^Boundary_Face_Contact, p, d: [3]f64,
	set: ^Compound_Boundary_Contacts, cross_sections: Reference_State) -> Physics_Status
{
	n := face.outward;
	if linalg.dot(d, d) == 0
	{
		return .Ok;
	}
	// clip against all the other physical face planes. skipping the
	// generating plane avoids a division by its rounding residual
	q := math.quaternion_conjugate(face.source.view.pose.orientation);
	local := boundary_rotate(q, p-face.source.center);
	direction := boundary_rotate(q, d);
	span := boundary_unbounded();
	for i in 0..<boundary_face_count(face.source)
	{
		if i == face.face
		{
			continue;
		}
		axis, h := boundary_local_plane(face.source, i);
		boundary_clip_plane(&span, linalg.dot(axis, local)-h, linalg.dot(axis, direction));
	}
	if span.lo >= span.hi
	{
		return .Ok;
	}
	if count := boundary_face_count(face.opponent); count > 0
	{
		// a convex polyhedron's projected outline consists only of real
		// edges. all edge crossings can be streamed, including stored
		// faces with more vertices than a box
		across := linalg.cross(n, d);
		lo, hi := core_math.inf_f64(1), core_math.inf_f64(-1);
		for f in 0..<count
		{
			size := boundary_face_vertices(face.opponent, f);
			previous := boundary_face_vertex(face.opponent, f, size-1);
			for i in 0..<size
			{
				vertex := boundary_face_vertex(face.opponent, f, i);
				d0, d1 := linalg.dot(across, previous-p), linalg.dot(across, vertex-p);
				if min(d0, d1) <= 0 && max(d0, d1) >= 0
				{
					point := vertex;
					if d0 != d1
					{
						point = previous + (vertex-previous)*(d0/(d0-d1));
					}
					t := linalg.dot(point-p, d)/linalg.dot(d, d);
					lo, hi = min(lo, t), max(hi, t);
				}
				previous = vertex;
			}
		}
		span.lo, span.hi = max(span.lo, lo), min(span.hi, hi);
	}
	start := span.lo;
	for start < span.hi
	{
		block: Boundary_Patch_Endpoints;
		status := boundary_patch_endpoints(face, p, d, {start, span.hi}, &block);
		if status != .Ok
		{
			return status;
		}
		if block.overflow == .Missing
		{
			boundary_patch_endpoint_add(&block, span.hi);
		}
		for next in block.values[:block.count]
		{
			point := p+d*(0.5*(start+next));
			status = boundary_patch_sample(face, point, set);
			if status != .Ok
			{
				return status;
			}
			if cross_sections == .Present
			{
				status = boundary_patch_line(face, point, linalg.cross(n, d), set, .Missing);
				if status != .Ok
				{
					return status;
				}
			}
			start = next;
		}
	}
	return .Ok;
}

// section every covering polyhedron by the producing face. its true boundary
// lines, clipped to the incident footprint, partition the exposed patches.
// no artificial triangulation edge or fixed polygon-vertex buffer is used
boundary_face_patches :: proc "contextless" (face: ^Boundary_Face_Contact, set: ^Compound_Boundary_Contacts) -> Physics_Status
{
	root := face.pair.b if face.side == .Expected else face.pair.a;
	vertex_count := boundary_face_vertices(face.source, face.face);
	first := boundary_face_vertex(face.source, face.face, 0);
	minimum, maximum := first, first;
	for j in 1..<vertex_count
	{
		vertex := boundary_face_vertex(face.source, face.face, j);
		for k in 0..<3
		{
			minimum[k], maximum[k] = min(minimum[k], vertex[k]), max(maximum[k], vertex[k]);
		}
	}
	resolved := face.pair.leaves_b if face.side == .Expected else face.pair.leaves_a;
	local: [32]^Boundary_Resolved_Leaf = ---;
	if len(resolved) > 0
	{
		used: int;
		face.covers_prepared = .Present;
		for &cover in resolved
		{
			if boundary_same_leaf(cover.leaf, face.source) == .Present
			{
				continue;
			}
			error: f64;
			for k in 0..<3
			{
				error += max(abs(minimum[k]), abs(maximum[k]))+max(abs(minimum[k]-cover.leaf.center[k]), abs(maximum[k]-cover.leaf.center[k]));
			}
			error = error*24*f64(core_math.F32_EPSILON)+2*f64(core_math.F32_MIN);
			disjoint: Reference_State;
			for k in 0..<3
			{
				if minimum[k] > cover.leaf.center[k]+cover.maximum[k]+error || maximum[k]+error < cover.leaf.center[k]+cover.minimum[k]
				{
					disjoint = .Present;
					break;
				}
			}
			if disjoint == .Present
			{
				continue;
			}
			if used == len(local)
			{
				face.covers_prepared = .Missing;
				break;
			}
			local[used] = &cover;
			used += 1;
		}
		face.covers = local[:used];
	}
	defer face.covers = nil;
	defer face.covers_prepared = .Missing;
	cursor: Compound_Boundary_Cursor;
	status := collision_boundary_cursor(&cursor, root, face.pair);
	if status != .Ok
	{
		return status;
	}
	for
	{
		cover, found, s := boundary_patch_next(face, &cursor);
		if s != .Ok || found == .Missing
		{
			return s;
		}
		if boundary_same_leaf(cover, face.source) == .Present || boundary_face_count(cover) == 0
		{
			continue;
		}
		near := boundary_error(face.source, cover.center)+boundary_error(cover, face.source.center);
		lo_plane, hi_plane := boundary_projection(cover, face.outward);
		if face.height < lo_plane-near || face.height > hi_plane+near
		{
			continue;
		}
		disjoint: Reference_State;
		for k in 0..<3
		{
			axis: [3]f64;
			axis[k] = 1;
			lo, hi := boundary_projection(cover, axis);
			if minimum[k] > hi+near || maximum[k] < lo-near
			{
				disjoint = .Present;
				break;
			}
		}
		if disjoint == .Present
		{
			continue;
		}
		for i in 0..<boundary_face_count(cover)
		{
			axis, h := boundary_local_plane(cover, i);
			axis = boundary_rotate(cover.view.pose.orientation, axis);
			h += linalg.dot(axis, cover.center);
			line := linalg.cross(face.outward, axis);
			len2 := linalg.dot(line, line);
			if len2 == 0
			{
				continue;
			}
			lo, hi := core_math.inf_f64(1), core_math.inf_f64(-1);
			for j in 0..<vertex_count
			{
				value := linalg.dot(axis, boundary_face_vertex(face.source, face.face, j))-h;
				lo, hi = min(lo, value), max(hi, value);
			}
			if lo >= 0 || hi <= 0
			{
				continue;
			}
			point := (linalg.cross(axis, line)*face.height + linalg.cross(line, face.outward)*h)/len2;
			direction := line/core_math.sqrt(len2);
			// infinite supporting planes can intersect far from both finite
			// polygons. only a physical section can cut this producing face
			source_span := boundary_line(face.source, point, direction, near);
			cover_span := boundary_line(cover, point, direction, near);
			if max(source_span.lo, cover_span.lo) > min(source_span.hi, cover_span.hi)
			{
				continue;
			}
			status = boundary_patch_line(face, point, direction, set, .Present);
			if status != .Ok
			{
				return status;
			}
		}
	}
}


Boundary_Patch_Vertex :: struct
{
	p: [3]f64,
	limits: [2]Boundary_Patch_Limit,
}

Boundary_Patch_Vertices :: struct
{
	buffer: engine_memory.Buffer(Boundary_Patch_Vertex),
	count: int,
}

Boundary_Patch_Cell :: struct
{
	start, count: int,
}

Boundary_Patch_Cells :: struct
{
	vertices: Boundary_Patch_Vertices,
	buffer: engine_memory.Buffer(Boundary_Patch_Cell),
	count: int,
}

Boundary_Patch_Workspace :: struct
{
	pool: ^engine_memory.Buffer_Pool,
	work: [2]Boundary_Patch_Vertices,
	cells: [2]Boundary_Patch_Cells,
}

Boundary_Patch_Frame :: struct
{
	pair: ^Compound_Boundary_Pair,
	source, incident: Compound_Boundary_Leaf,
	group: ^Boundary_Hull_Closure,
	side: Collision_Task_Route_Order,
	source_face, incident_face: int,
	source_n, incident_n, ray: [3]f64,
	source_h, incident_h, source_divisor, incident_divisor: f64,
	positive, closure: Reference_State,
	region: Contact_Region_Key,
}

boundary_patch_reset :: proc "contextless" (workspace: ^Boundary_Patch_Workspace)
{
	context = runtime.default_context();
	for &vertices in workspace.work
	{
		if vertices.buffer.memory != nil
		{
			_ = engine_memory.buffer_pool_return(workspace.pool, &vertices.buffer);
		}
	}
	for &cells in workspace.cells
	{
		if cells.vertices.buffer.memory != nil
		{
			_ = engine_memory.buffer_pool_return(workspace.pool, &cells.vertices.buffer);
		}
		if cells.buffer.memory != nil
		{
			_ = engine_memory.buffer_pool_return(workspace.pool, &cells.buffer);
		}
	}
}

boundary_patch_view :: #force_inline proc "contextless" (vertices: ^Boundary_Patch_Vertices) -> []Boundary_Patch_Vertex
{
	return vertices.buffer.memory[:vertices.count];
}

boundary_patch_append :: proc "contextless" (
	pool: ^engine_memory.Buffer_Pool, destination: ^Boundary_Patch_Vertices, vertices: []Boundary_Patch_Vertex,
) -> Physics_Status
{
	if len(vertices) == 0
	{
		return .Ok;
	}
	next := destination.count+len(vertices);
	if next > int(destination.buffer.length)
	{
		if pool == nil
		{
			return .Capacity_Missing;
		}
		context = runtime.default_context();
		status := engine_memory.buffer_pool_resize_to_at_least(pool, &destination.buffer, next, destination.count);
		if status != .Ok
		{
			return physics_memory_status(status);
		}
	}
	copy(destination.buffer.memory[destination.count:next], vertices);
	destination.count = next;
	return .Ok;
}

boundary_patch_begin_cell :: proc "contextless" (
	pool: ^engine_memory.Buffer_Pool, cells: ^Boundary_Patch_Cells, start: int,
) -> Physics_Status
{
	count := cells.vertices.count-start;
	if count == 0
	{
		return .Ok;
	}
	if cells.count == int(cells.buffer.length)
	{
		if pool == nil
		{
			return .Capacity_Missing;
		}
		context = runtime.default_context();
		status := engine_memory.buffer_pool_resize_to_at_least(pool, &cells.buffer, cells.count+1, cells.count);
		if status != .Ok
		{
			return physics_memory_status(status);
		}
	}
	cells.buffer.memory[cells.count] = {start, count};
	cells.count += 1;
	return .Ok;
}

boundary_patch_clip :: proc "contextless" (
	pool: ^engine_memory.Buffer_Pool, input: []Boundary_Patch_Vertex, output: ^Boundary_Patch_Vertices,
	n: [3]f64, h: f64, limit: Boundary_Patch_Limit,
) -> Physics_Status
{
	if len(input) == 0
	{
		return .Ok;
	}
	start := output.count;
	a := input[len(input)-1];
	da := linalg.dot(n, a.p)-h;
	for b in input
	{
		db := linalg.dot(n, b.p)-h;
		if (da < 0 && db > 0) || (da > 0 && db < 0)
		{
			p := a.p+(b.p-a.p)*(da/(da-db));
			vertex := Boundary_Patch_Vertex{p, {b.limits[0], limit}};
			if da > 0
			{
				vertex.limits = {limit, b.limits[0]};
			}
			status := boundary_patch_append(pool, output, ([^]Boundary_Patch_Vertex)(&vertex)[:1]);
			if status != .Ok
			{
				return status;
			}
		}
		if db <= 0
		{
			vertex := b;
			if db == 0 && da > 0
			{
				vertex.limits[0] = limit;
			}
			if output.count == start || vertex.p != output.buffer.memory[output.count-1].p
			{
				status := boundary_patch_append(pool, output, ([^]Boundary_Patch_Vertex)(&vertex)[:1]);
				if status != .Ok
				{
					return status;
				}
			}
		}
		a, da = b, db;
	}
	if output.count > start+1 && output.buffer.memory[start].p == output.buffer.memory[output.count-1].p
	{
		output.count -= 1;
	}
	return .Ok;
}

boundary_patch_project_plane :: #force_inline proc "contextless" (
	frame: ^Boundary_Patch_Frame, normal: [3]f64, height: f64,
) -> ([3]f64, f64)
{
	ratio := linalg.dot(normal, frame.ray)/frame.incident_divisor;
	return normal-frame.incident_n*ratio, height-frame.incident_h*ratio;
}

boundary_patch_seed :: proc "contextless" (
	frame: ^Boundary_Patch_Frame, workspace: ^Boundary_Patch_Workspace,
) -> Physics_Status
{
	workspace.work[0].count = 0;
	workspace.cells[0].count = 0;
	workspace.cells[0].vertices.count = 0;
	for i in 0..<boundary_face_vertices(frame.incident, frame.incident_face)
	{
		q := boundary_face_vertex(frame.incident, frame.incident_face, i);
		p := q+frame.ray*((frame.source_h-linalg.dot(frame.source_n, q))/frame.source_divisor);
		ordinal := boundary_face_vertex_ordinal(frame.incident, frame.incident_face, i);
		edge := Boundary_Patch_Limit{.Incident_Ring, frame.incident.ordinal, frame.incident_face, i};
		vertex := Boundary_Patch_Vertex{p, {edge, {.Incident_Vertex, frame.incident.ordinal, frame.incident_face, ordinal}}};
		status := boundary_patch_append(workspace.pool, &workspace.work[0], ([^]Boundary_Patch_Vertex)(&vertex)[:1]);
		if status != .Ok
		{
			return status;
		}
	}
	// the incident ring projects to a polygon in the source plane. clip it
	// to the true source footprint and the common material column
	current: int;
	for leaf, side in ([2]Compound_Boundary_Leaf{frame.source, frame.incident})
	{
		for f in 0..<boundary_face_count(leaf)
		{
			n, h := boundary_common_plane(leaf, f);
			if side == 0 && f != frame.source_face
			{
				next := 1-current;
				workspace.work[next].count = 0;
				status := boundary_patch_clip(workspace.pool, boundary_patch_view(&workspace.work[current]),
					&workspace.work[next], n, h, {.Source_Ring, leaf.ordinal, f, 0});
				if status != .Ok
				{
					return status;
				}
				current = next;
			}
			if frame.positive == .Missing || side == 0 && f == frame.source_face || side == 1 && f == frame.incident_face
			{
				continue;
			}
			kind := Boundary_Patch_Limit_Kind.Incident_Column;
			if side == 0
			{
				n, h = boundary_patch_project_plane(frame, n, h);
				kind = .Source_Column;
			}
			next := 1-current;
			workspace.work[next].count = 0;
			status := boundary_patch_clip(workspace.pool, boundary_patch_view(&workspace.work[current]),
				&workspace.work[next], n, h, {kind, leaf.ordinal, f, 0});
			if status != .Ok
			{
				return status;
			}
			current = next;
		}
	}
	// the depth is affine across the projected ring, including every
	// incident edge. clip against the original margin before choosing points
	depth_n := -frame.incident_n/frame.incident_divisor;
	depth_h := -frame.incident_h/frame.incident_divisor;
	lower := f64(0) if frame.positive == .Present && frame.closure == .Missing else -f64(frame.pair.margin);
	next := 1-current;
	workspace.work[next].count = 0;
	status := boundary_patch_clip(workspace.pool, boundary_patch_view(&workspace.work[current]),
		&workspace.work[next], depth_n, depth_h-lower, {.Depth, 0, 0, 0});
	if status != .Ok
	{
		return status;
	}
	output := &workspace.cells[0];
	if frame.positive == .Missing
	{
		error := boundary_error(frame.source, frame.incident.center)+boundary_error(frame.incident, frame.source.center);
		status = boundary_patch_clip(workspace.pool, boundary_patch_view(&workspace.work[next]),
			&output.vertices, -depth_n, -depth_h+error, {.Depth, 0, 1, 0});
	}
	else
	{
		status = boundary_patch_append(workspace.pool, &output.vertices, boundary_patch_view(&workspace.work[next]));
	}
	if status != .Ok
	{
		return status;
	}
	return boundary_patch_begin_cell(workspace.pool, output, 0);
}

boundary_patch_section :: proc "contextless" (
	frame: ^Boundary_Patch_Frame, workspace: ^Boundary_Patch_Workspace, input, output: ^Boundary_Patch_Cells,
	cover: Compound_Boundary_Leaf, side: int,
) -> Physics_Status
{
	output.count, output.vertices.count = 0, 0;
	for cell in input.buffer.memory[:input.count]
	{
		vertices := input.vertices.buffer.memory[cell.start:cell.start+cell.count];
		start, cell_start := output.vertices.count, output.count;
		workspace.work[0].count = 0;
		status := boundary_patch_append(workspace.pool, &workspace.work[0], vertices);
		if status != .Ok
		{
			return status;
		}
		current: int;
		for f in 0..<boundary_face_count(cover)
		{
			n, h := boundary_common_plane(cover, f);
			kind := Boundary_Patch_Limit_Kind.Source_Section;
			if side == 1
			{
				n, h = boundary_patch_project_plane(frame, n, h);
				kind = .Incident_Section;
			}
			work := boundary_patch_view(&workspace.work[current]);
			lo, hi := core_math.F64_MAX, -core_math.F64_MAX;
			for vertex in work
			{
				d := linalg.dot(n, vertex.p)-h;
				lo, hi = min(lo, d), max(hi, d);
			}
			if hi <= 0
			{
				continue;
			}
			if lo >= 0
			{
				workspace.work[current].count = 0;
				break;
			}
			limit := Boundary_Patch_Limit{kind, cover.ordinal, f, 0};
			outside := output.vertices.count;
			status = boundary_patch_clip(workspace.pool, work, &output.vertices, -n, -h, limit);
			if status != .Ok
			{
				return status;
			}
			status = boundary_patch_begin_cell(workspace.pool, output, outside);
			if status != .Ok
			{
				return status;
			}
			next := 1-current;
			workspace.work[next].count = 0;
			status = boundary_patch_clip(workspace.pool, work, &workspace.work[next], n, h, limit);
			if status != .Ok
			{
				return status;
			}
			current = next;
		}
		if workspace.work[current].count == 0 || output.count == cell_start
		{
			// a plane of a disjoint finite sibling cannot split the patch
			output.vertices.count, output.count = start, cell_start;
		}
		else
		{
			vertices = boundary_patch_view(&workspace.work[current]);
		}
		start = output.vertices.count;
		status = boundary_patch_append(workspace.pool, &output.vertices, vertices);
		if status != .Ok
		{
			return status;
		}
		status = boundary_patch_begin_cell(workspace.pool, output, start);
		if status != .Ok
		{
			return status;
		}
	}
	return .Ok;
}

boundary_patch_contact :: proc "contextless" (
	frame: ^Boundary_Patch_Frame, p: [3]f64, key: Contact_Region_Point_Key,
) -> (row: Contact, point: Contact_Region_Point, found: Reference_State, status: Physics_Status)
{
	group := frame.group;
	affine_entry := (frame.incident_h-linalg.dot(frame.incident_n, p))/frame.incident_divisor;
	source_error := boundary_error(frame.source, p);
	incident_error := boundary_error(frame.incident, p);
	interval := boundary_line(frame.incident, p, frame.ray);
	allowed := incident_error/abs(frame.incident_divisor)+source_error;
	entry := affine_entry;
	if interval.lo <= interval.hi
	{
		if abs(affine_entry-interval.lo) > allowed
		{
			return;
		}
		entry = interval.lo;
	}
	else
	{
		// an edge can round outside the exact local half-space by its own
		// reconstruction error. retain the affine witness on its real face
		interval = boundary_line(frame.incident, p, frame.ray, incident_error);
		if interval.lo > interval.hi || abs(affine_entry-interval.lo) > allowed
		{
			return;
		}
	}
	// both endpoints are on the original axis between real finite faces.
	// the allowance only certifies reconstruction and does not move a witness
	q := p+frame.ray*entry;
	depth := -entry;
	pa, pb := p, q;
	if frame.side == .Flipped
	{
		pa, pb = q, p;
	}
	point = boundary_contact_region_point(group.a, group.b, pa, pb, key);
	if boundary_line(group.a, pa, {}, point.error_a).lo > 0 ||
		boundary_line(group.b, pb, {}, point.error_b).lo > 0 || depth < -f64(frame.pair.margin)
	{
		return;
	}
	if depth > 0
	{
		if frame.positive == .Missing && (frame.closure == .Missing || depth > point.error_a+point.error_b)
		{
			return;
		}
		if boundary_line(group.a, pb, {}, boundary_error(group.a, pb)).lo > 0 ||
			boundary_line(group.b, pa, {}, boundary_error(group.b, pa)).lo > 0
		{
			return;
		}
	}
	ea, sa := boundary_exposed(frame.pair, frame.pair.a, group.a, group.b, pa, -group.n);
	eb, sb := boundary_exposed(frame.pair, frame.pair.b, group.b, group.a, pb, group.n);
	if sa != .Ok || sb != .Ok
	{
		return {}, {}, .Missing, sa if sa != .Ok else sb;
	}
	if ea == .Missing || eb == .Missing
	{
		return;
	}
	feature := collision_hull_pair_edge_feature_base(key.limits[0].edge, key.limits[1].edge)+key.limits[1].edge;
	row = {offset=boundary_f32(pb), normal=boundary_f32(group.n), depth=f32(depth),
		feature_id=collision_child_feature_id(int(group.a.feature_part), int(group.b.feature_part), i32(feature))};
	found = .Present;
	return;
}

boundary_patch_emit_cells :: proc "contextless" (
	frame: ^Boundary_Patch_Frame, cells: ^Boundary_Patch_Cells, output: ^Compound_Boundary_Contacts,
	origins: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference,
	origin: Collision_Reduction_Candidate_Reference, regions: ^Contact_Region_Output, accepted: ^Reference_State,
	support: ^Compound_Boundary_Contacts,
) -> Physics_Status
{
	for cell in cells.buffer.memory[:cells.count]
	{
		vertices := cells.vertices.buffer.memory[cell.start:cell.start+cell.count];
		center: [3]f64;
		for vertex in vertices
		{
			center += vertex.p;
		}
		center /= f64(len(vertices));
		key := Contact_Region_Point_Key{kind=.Interior_Section, side=frame.side, source_face=frame.source_face, incident_face=frame.incident_face,
			limits=vertices[0].limits};
		_, _, interior, status := boundary_patch_contact(frame, center, key);
		if status != .Ok
		{
			return status;
		}
		for vertex, i in vertices
		{
			key.kind, key.limits, key.section = .Clipped, vertex.limits, {};
			row, point, found, sample_status := boundary_patch_contact(frame, vertex.p, key);
			if sample_status != .Ok
			{
				return sample_status;
			}
			if found == .Missing && interior == .Present
			{
				key.kind = .Interior_Section;
				key.section = vertices[(i+1)%len(vertices)].limits[0];
				lo, hi := f64(0), f64(1);
				delta := center-vertex.p;
				reach := linalg.length(delta);
				error := boundary_error(frame.source, vertex.p)+boundary_error(frame.incident, vertex.p);
				row, point, found, _ = boundary_patch_contact(frame, center, key);
				for (hi-lo)*reach > error
				{
					mid := lo+(hi-lo)*0.5;
					if mid == lo || mid == hi
					{
						break;
					}
					next_row, next_point, next_found, next_status := boundary_patch_contact(frame, vertex.p+delta*mid, key);
					if next_status != .Ok
					{
						return next_status;
					}
					if next_found == .Present
					{
						hi, row, point = mid, next_row, next_point;
					}
					else
					{
						lo = mid;
					}
				}
			}
			if found == .Present
			{
				source: i32;
				if regions != nil
				{
					status = collision_region_append(regions, frame.region, point, row);
					if status != .Ok
					{
						return status;
					}
					source = i32(regions.count);
				}
				boundary_add_patch(output, origins, row, origin, source);
				if support != nil
				{
					boundary_add_contact(support, row, source=source);
				}
				if row.depth > 0 || frame.positive == .Missing
				{
					accepted^ = .Present;
				}
			}
		}
	}
	return .Ok;
}

boundary_patch_face_pair :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, group: ^Boundary_Hull_Closure, side: Collision_Task_Route_Order,
	positive, closure: Reference_State, workspace: ^Boundary_Patch_Workspace,
	output: ^Compound_Boundary_Contacts, origins: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference,
	origin: Collision_Reduction_Candidate_Reference, regions: ^Contact_Region_Output, accepted: ^Reference_State,
	support: ^Compound_Boundary_Contacts = nil,
	require_section: Reference_State = .Missing,
) -> Physics_Status
{
	axis := linalg.normalize(group.n);
	frame := Boundary_Patch_Frame{pair=pair, group=group, side=side, positive=positive, closure=closure,
		source=group.a, incident=group.b, source_face=group.face_a, incident_face=group.face_b,
		source_n=group.na, incident_n=group.nb, source_h=group.ha, incident_h=group.hb, ray=-axis};
	if side == .Flipped
	{
		frame.source, frame.incident = group.b, group.a;
		frame.source_face, frame.incident_face = group.face_b, group.face_a;
		frame.source_n, frame.incident_n, frame.source_h, frame.incident_h = group.nb, group.na, group.hb, group.ha;
		frame.ray = axis;
	}
	frame.source_divisor = linalg.dot(frame.source_n, frame.ray);
	frame.incident_divisor = linalg.dot(frame.incident_n, frame.ray);
	if frame.source_divisor <= 0 || frame.incident_divisor >= 0
	{
		return .Ok;
	}
	status := boundary_patch_seed(&frame, workspace);
	if status != .Ok || workspace.cells[0].count == 0
	{
		return status;
	}
	if regions != nil
	{
		frame.region = boundary_contact_region_key(group.a, group.b, group.n);
	}
	roots := [2]Compound_Boundary_Root{pair.a, pair.b};
	if side == .Flipped
	{
		roots = {pair.b, pair.a};
	}
	minimum: [2][3]f64 = {{core_math.F64_MAX, core_math.F64_MAX, core_math.F64_MAX}, {core_math.F64_MAX, core_math.F64_MAX, core_math.F64_MAX}};
	maximum := -minimum;
	for vertex in boundary_patch_view(&workspace.cells[0].vertices)
	{
		p := vertex.p;
		q := p+frame.ray*((frame.incident_h-linalg.dot(frame.incident_n, p))/frame.incident_divisor);
		for endpoint, owner in ([2][3]f64{p, q})
		{
			for k in 0..<3
			{
				minimum[owner][k] = min(minimum[owner][k], endpoint[k]);
				maximum[owner][k] = max(maximum[owner][k], endpoint[k]);
			}
		}
	}
	current: int;
	partitioned: Reference_State;
	for root, owner in roots
	{
		if root.type_id < COMPOUND_TYPE_ID
		{
			continue;
		}
		leaf := frame.source if owner == 0 else frame.incident;
		cursor: Compound_Boundary_Cursor;
		status = collision_boundary_cursor(&cursor, root, pair);
		if status != .Ok
		{
			return status;
		}
		for
		{
			cover, found, cover_status := collision_boundary_next(&cursor, pair);
			if cover_status != .Ok
			{
				return cover_status;
			}
			if found == .Missing
			{
				break;
			}
			if boundary_same_leaf(cover, leaf) == .Present || boundary_face_count(cover) == 0
			{
				continue;
			}
			if cover.resolved != nil
			{
				lo, hi := minimum[owner], maximum[owner];
				error := boundary_exposure_error(leaf.center, lo, hi)+boundary_exposure_error(cover.center, lo, hi);
				disjoint: Reference_State;
				for k in 0..<3
				{
					if hi[k]+error < cover.center[k]+cover.resolved.minimum[k] ||
						lo[k]-error > cover.center[k]+cover.resolved.maximum[k]
					{
						disjoint = .Present;
						break;
					}
				}
				if disjoint == .Present
				{
					continue;
				}
			}
			next := 1-current;
			status = boundary_patch_section(&frame, workspace, &workspace.cells[current], &workspace.cells[next], cover, owner);
			if status != .Ok
			{
				return status;
			}
			if workspace.cells[next].count > workspace.cells[current].count
			{
				partitioned = .Present;
			}
			current = next;
		}
	}
	if require_section == .Present && partitioned == .Missing
	{
		return .Ok;
	}
	return boundary_patch_emit_cells(&frame, &workspace.cells[current], output, origins, origin, regions, accepted, support);
}

boundary_patch_may_have_section :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf,
) -> (Reference_State, Physics_Status)
{
	for root, i in ([2]Compound_Boundary_Root{pair.a, pair.b})
	{
		if root.type_id < COMPOUND_TYPE_ID
		{
			continue;
		}
		source := a if i == 0 else b;
		cursor: Compound_Boundary_Cursor;
		status := collision_boundary_cursor(&cursor, root, pair);
		if status != .Ok
		{
			return .Missing, status;
		}
		boundary_exposure_candidates(&cursor, pair, source, source.center);
		// an incomplete sibling range cannot prove that the finite ring is
		// clear. the patch producer retains its full traversal in this case
		if cursor.selection == .Missing || len(cursor.ordinals) > 0
		{
			return .Present, .Ok;
		}
	}
	return .Missing, .Ok;
}

boundary_patch_native_axis :: proc "contextless" (
	pair: ^Compound_Boundary_Pair, a, b: Compound_Boundary_Leaf, n: [3]f64,
	positive, closure: Reference_State, joined: ^Boundary_Hull_Closure, workspace: ^Boundary_Patch_Workspace,
	output: ^Compound_Boundary_Contacts, origins: ^[MAXIMUM_MANIFOLD_CONTACT_COUNT]Collision_Reduction_Candidate_Reference,
	origin: Collision_Reduction_Candidate_Reference, regions: ^Contact_Region_Output, support: ^Compound_Boundary_Contacts = nil,
	require_section: Reference_State = .Missing,
) -> (Reference_State, Physics_Status)
{
	if boundary_face_count(a) == 0 || boundary_face_count(b) == 0 || n == {}
	{
		return .Missing, .Ok;
	}
	if require_section == .Present
	{
		possible, status := boundary_patch_may_have_section(pair, a, b);
		if status != .Ok || possible == .Missing
		{
			return .Missing, status;
		}
	}
	group: Boundary_Hull_Closure;
	if closure == .Present
	{
		group = joined^;
	}
	else
	{
		group = {pair=pair, a=a, b=b, face_a=boundary_hull_facing(a, -n), face_b=boundary_hull_facing(b, n)};
		group.na, group.ha = boundary_common_plane(a, group.face_a);
		group.nb, group.hb = boundary_common_plane(b, group.face_b);
	}
	group.n = n;
	// use the incident rings facing the admitted axis. a tangentially
	// adjacent face can form a spurious column along a buried seam
	side := Collision_Task_Route_Order.Expected if -linalg.dot(group.na, n) >= linalg.dot(group.nb, n) else .Flipped;
	accepted: Reference_State;
	status := boundary_patch_face_pair(pair, &group, side, positive, closure, workspace, output, origins,
		origin, regions, &accepted, support, require_section);
	return accepted, status;
}
