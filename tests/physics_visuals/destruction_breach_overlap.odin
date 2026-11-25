package physics_visuals

import "core:fmt"
import math "core:math"
import "core:testing"
import sim "entasis:internal/simulation"
import vectors "entasis:math"
import physics "entasis:physics"
import threading "entasis:threading"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"

Visual_Breach_Contact_Observation :: struct
{
	simulation: ^sim.Simulation,
	certified, ambiguous: int,
	buried: sim.Reference_State,
	tick: u64,
	pair: sim.Collidable_Pair,
	contact: physics.Solver_Contact_Point,
	a, b: Visual_Breach_Contact_Side,
}

Visual_Breach_Contact_Side :: struct
{
	shape: rawptr,
	type_id, count: int,
	pose: physics.Rigid_Pose,
}

Visual_Breach_Contact_Read :: struct
{
	observation: ^Visual_Breach_Contact_Observation,
	a, b: Visual_Breach_Contact_Side,
	pair: sim.Collidable_Pair,
	features: [physics.MAXIMUM_SOLVER_CONTACT_COUNT]i32,
	provenance: ^sim.Contact_Region_Provenance,
}

visual_breach_contact_bind :: proc(t: ^testing.T, c: ^precision_breach.Case,
	observation: ^Visual_Breach_Contact_Observation,
) -> physics.Status
{
	native, status := physics.world_borrow_simulation(&c.world);
	if !testing.expect_value(t, status, physics.Status.Ok) ||
		!testing.expect(t, native.timestep_callbacks.stage_completed == nil)
	{
		return .Invalid_Description;
	}
	observation.simulation = native;
	native.timestep_callbacks = physics.timestep_callbacks(visual_breach_contact_stage, observation);
	return .Ok;
}

visual_breach_contact_check :: proc(t: ^testing.T, observation: ^Visual_Breach_Contact_Observation, input: int) -> physics.Status
{
	if observation.buried == .Missing
	{
		return .Ok;
	}
	shapes := sim.simulation_shape_registry(observation.simulation);
	for side, index in ([2]Visual_Breach_Contact_Side{observation.a, observation.b})
	{
		for ordinal in 0 ..< side.count
		{
			child, status := visual_breach_contact_child(shapes, side, ordinal);
			if status != .Ok || child.type_id != sim.CONVEX_HULL_TYPE_ID
			{
				continue;
			}
			hull := (^physics.Convex_Hull)(child.shape);
			fmt.eprintfln("Breach solver operand=%d child=%d pose=%v", index, ordinal, child.pose);
			for vertex in 0 ..< int(hull.point_count)
			{
				fmt.eprintfln("Breach solver operand=%d child=%d vertex=%d position=%v", index, ordinal, vertex,
					physics.convex_hull_get_point(hull, vertex));
			}
		}
	}
	testing.expectf(t, observation.buried == .Missing,
		"Breach input=%d tick=%d buried contact pair=%v actual solver contact=%v",
		input, observation.tick, observation.pair, observation.contact);
	return .Invalid_Description;
}

visual_breach_contact_side :: proc "contextless" (native: ^sim.Simulation,
	reference: physics.Collidable_Reference,
) -> (Visual_Breach_Contact_Side, sim.Reference_State)
{
	body, routed := physics.collidable_body_handle(reference);
	if routed != .Ok
	{
		return {}, .Missing;
	}
	state, status := sim.bodies_get_description(&native.bodies, body);
	if status != .Ok
	{
		return {}, .Missing;
	}
	shapes := sim.simulation_shape_registry(native);
	type_id := int(sim.typed_index_type(state.collidable.shape));
	if type_id != sim.CONVEX_HULL_TYPE_ID && type_id != sim.COMPOUND_TYPE_ID && type_id != sim.BIG_COMPOUND_TYPE_ID
	{
		return {}, .Missing;
	}
	shape, _, resolved := sim.shape_registry_resolve(shapes, state.collidable.shape);
	if resolved != .Ok
	{
		return {}, .Missing;
	}
	if type_id == sim.CONVEX_HULL_TYPE_ID
	{
		return {shape=shape, type_id=type_id, count=1, pose=state.pose}, .Present;
	}
	count, counted := sim.collision_compound_child_count(shape, type_id);
	return {shape=shape, type_id=type_id, count=count, pose=state.pose}, .Present if counted == .Ok else .Missing;
}

visual_breach_contact_stage :: proc "contextless" (user: rawptr, stage: physics.Timestep_Completion_Stage,
	_: f32, _: ^threading.Thread_Dispatcher_Boundary,
) -> physics.Status
{
	if stage != .Collisions_Detected
	{
		return .Ok;
	}
	observation := (^Visual_Breach_Contact_Observation)(user);
	native := observation.simulation;
	// the active pair cache names the exact rows just installed in the solver,
	// while poses and penetration depths still belong to narrow phase
	cache := &native.narrow_phase.pair_cache;
	for index in 0 ..< cache.mapping.count
	{
		pair := cache.mapping.keys.memory[index];
		primary := cache.mapping.values.memory[index];
		a, hull_a := visual_breach_contact_side(native, pair.a);
		b, hull_b := visual_breach_contact_side(native, pair.b);
		if hull_a == .Missing || hull_b == .Missing || (a.count == 1 && b.count == 1)
		{
			continue;
		}
		for ordinal in 0 ..< sim.pair_cache_constraint_count(cache, pair)
		{
			value, found := sim.pair_cache_constraint_at(cache, pair, primary, ordinal);
			if found == .Missing
			{
				return .Invalid_Description;
			}
			source: Visual_Breach_Contact_Read = {observation=observation, a=a, b=b, pair=pair, features=value.feature_ids};
			source.provenance = sim.pair_cache_constraint_region_provenance(cache, pair, primary, value.constraint_handle);
			status := sim.narrow_phase_try_extract_solver_contact_data(&native.narrow_phase, value.constraint_handle,
				visual_breach_contact_read, &source);
			if status != .Ok
			{
				return status;
			}
			if observation.buried == .Present
			{
				return .Invalid_Description;
			}
		}
	}
	return .Ok;
}

visual_breach_contact_read :: proc "contextless" (user: rawptr, view: ^sim.Contact_Constraint_Data_View)
{
	source := (^Visual_Breach_Contact_Read)(user);
	if view.body_count != 2
	{
		return;
	}
	data: rawptr = raw_data(view.prestep[:]);
	if view.kind == .Convex
	{
		points := ([^]sim.Constraint_Contact_Data)(data);
		normal: physics.Vector3 = (^physics.Vector3)(rawptr(uintptr(data)+
			uintptr(view.contact_count)*size_of(sim.Constraint_Contact_Data)+size_of(physics.Vector3)))^;
		for index in 0 ..< int(view.contact_count)
		{
			point := points[index];
			visual_breach_contact_verify(source, index, {offset_a=point.offset_a, normal=normal, depth=point.penetration_depth,
				feature_id=source.features[index], normal_impulse=view.impulses[2+index]});
		}
	}
	else
	{
		points := ([^]sim.Nonconvex_Constraint_Contact_Data)(rawptr(uintptr(data)+size_of(sim.Nonconvex_Two_Body_Properties)));
		for index in 0 ..< int(view.contact_count)
		{
			point := points[index];
			visual_breach_contact_verify(source, index, {offset_a=point.offset_a, normal=point.normal, depth=point.penetration_depth,
				feature_id=source.features[index], normal_impulse=view.impulses[3*index+2]});
		}
	}
}

visual_breach_contact_line :: proc "contextless" (child: sim.Collision_Child,
	point, direction: Visual_Material_Vector, allowance: f64,
) -> (lo, hi: f64, intersects: sim.Reference_State)
{
	hull := (^physics.Convex_Hull)(child.shape);
	orientation: physics.Quaternion = vectors.quaternion_conjugate(child.pose.orientation);
	local_point: Visual_Material_Vector = visual_material_rotate(point-visual_material_vector(child.pose.position), orientation);
	local_direction: Visual_Material_Vector = visual_material_rotate(direction, orientation);
	lo, hi = -max(f64), max(f64);
	for face in 0 ..< int(hull.face_start_indices.length)
	{
		normal, offset := physics.convex_hull_get_face_plane(hull, face);
		axis: Visual_Material_Vector = visual_material_vector(normal);
		gap: f64 = f64(offset)+allowance-visual_material_dot(axis, local_point);
		slope: f64 = visual_material_dot(axis, local_direction);
		if slope > 0
		{
			hi = min(hi, gap/slope);
		}
		else if slope < 0
		{
			lo = max(lo, gap/slope);
		}
		else if gap < 0
		{
			return 0, 0, .Missing;
		}
		if lo > hi
		{
			return 0, 0, .Missing;
		}
	}
	return lo, hi, .Present;
}

Visual_Breach_Exposure :: enum u8
{
	Ambiguous, Exterior, Buried,
}

visual_breach_contact_child :: proc "contextless" (shapes: ^sim.Shape_Registry, side: Visual_Breach_Contact_Side,
	ordinal: int,
) -> (sim.Collision_Child, physics.Status)
{
	if side.type_id == sim.CONVEX_HULL_TYPE_ID
	{
		return {shape=side.shape, type_id=side.type_id, pose=side.pose}, .Ok;
	}
	return sim.collision_compound_child(side.shape, side.type_id, ordinal, side.pose, shapes);
}

visual_breach_witness_exposure :: proc "contextless" (shapes: ^sim.Shape_Registry, side: Visual_Breach_Contact_Side,
	source: int, witness, direction: Visual_Material_Vector, error: f64,
) -> Visual_Breach_Exposure
{
	for ordinal in 0 ..< side.count
	{
		if ordinal == source
		{
			continue;
		}
		child, status := visual_breach_contact_child(shapes, side, ordinal);
		if status != .Ok || child.type_id != sim.CONVEX_HULL_TYPE_ID
		{
			return .Ambiguous;
		}
		// contract each sibling halfspace by its reconstruction error. a
		// substantial interior interval just beyond the witness proves burial
		entry, exit, intersects := visual_breach_contact_line(child, witness, direction, -error);
		if intersects == .Present && entry <= 0 && exit >= 8*error
		{
			return .Buried;
		}
	}
	return .Exterior;
}

visual_breach_contact_anchor_exposure :: proc "contextless" (
	shapes: ^sim.Shape_Registry, side: Visual_Breach_Contact_Side, point, outward: Visual_Material_Vector, error: f64,
	source: int = -1,
) -> Visual_Breach_Exposure
{
	observed: Visual_Breach_Exposure;
	first, end := 0, side.count;
	if source >= 0
	{
		if source >= end
		{
			return .Ambiguous;
		}
		first, end = source, source+1;
	}
	for ordinal in first ..< end
	{
		child, status := visual_breach_contact_child(shapes, side, ordinal);
		if status != .Ok || child.type_id != sim.CONVEX_HULL_TYPE_ID
		{
			return .Ambiguous;
		}
		_, exit, found := visual_breach_contact_line(child, point, outward, error);
		if found == .Missing || abs(exit) > 8*error
		{
			continue;
		}
		exposure := visual_breach_witness_exposure(shapes, side, ordinal, point, outward, error);
		if exposure == .Exterior
		{
			return .Exterior;
		}
		if exposure == .Buried
		{
			observed = .Buried;
		}
	}
	return observed;
}

visual_breach_contact_verify :: proc "contextless" (source: ^Visual_Breach_Contact_Read, index: int, row: physics.Solver_Contact_Point)
{
	observation := source.observation;
	point: Visual_Material_Vector = visual_material_vector(source.a.pose.position)+visual_material_vector(row.offset_a);
	normal: Visual_Material_Vector = visual_material_vector(row.normal);
	error: f64 = 8*math.F32_EPSILON*(1+abs(point[0])+abs(point[1])+abs(point[2]));
	if row.normal_impulse <= 0 && f64(row.depth) <= error
	{
		return;
	}
	shapes := sim.simulation_shape_registry(observation.simulation);
	exposure: Visual_Breach_Exposure = .Ambiguous;
	provenance := source.provenance;
	if provenance != nil && (provenance.points[index].kind == .Clipped || provenance.points[index].kind == .Interior_Section)
	{
		witness_a := point-f64(row.depth)*normal;
		a := visual_breach_contact_anchor_exposure(shapes, source.a, witness_a, -normal, error, provenance.key.leaf_a);
		b := visual_breach_contact_anchor_exposure(shapes, source.b, point, normal, error, provenance.key.leaf_b);
		if a == .Buried || b == .Buried
		{
			exposure = .Buried;
		}
		else if a == .Exterior && b == .Exterior
		{
			exposure = .Exterior;
		}
	}
	else
	{
		// union recovery can move the other witness tangentially. certify
		// the stored anchor where its directed surface is observable
		a := visual_breach_contact_anchor_exposure(shapes, source.a, point, -normal, error);
		b := visual_breach_contact_anchor_exposure(shapes, source.b, point, normal, error);
		if a == .Exterior || b == .Exterior
		{
			exposure = .Exterior;
		}
		else if a == .Buried || b == .Buried
		{
			exposure = .Buried;
		}
	}
	switch exposure
	{
	case .Ambiguous:
		observation.ambiguous += 1;
	case .Exterior:
		observation.certified += 1;
	case .Buried:
		if observation.buried == .Missing
		{
			observation.buried = .Present;
			observation.tick = observation.simulation.step_index;
			observation.pair, observation.contact = source.pair, row;
			observation.a, observation.b = source.a, source.b;
		}
	}
}
