package simulation_stage_work

import "core:mem"
import collections "entasis:collections"
import math "entasis:math"
import memory "entasis:memory"
import physics "entasis:physics"
import sim "entasis:internal/simulation"
import wide "entasis:internal/wide"

Breach_Hull :: struct
{
	point_count: i32,
	points: []wide.Vector3_Wide,
	planes: []sim.Hull_Bounding_Plane_Bundle,
	starts, indices: []i32,
}
Breach_Shape :: struct
{
	source: sim.Typed_Index,
	dimensions: math.Vector3,
	hull: Breach_Hull,
	children: []sim.Compound_Child,
}
Breach_Body :: struct
{
	handle: physics.Body_Handle,
	set: int,
	state: physics.Body_State,
	margin: f32,
	bounds: sim.Tree_Bounds,
}
Breach_Static :: struct
{
	handle: physics.Static_Handle,
	state: physics.Static_State,
	bounds: sim.Tree_Bounds,
}
Breach_Input :: struct
{
	source_step: u64,
	shapes: []Breach_Shape,
	bodies: []Breach_Body,
	statics: []Breach_Static,
	pairs: []u64,
}
Breach_Loaded_Shape :: struct
{
	source: ^Breach_Shape,
	handle: physics.Shape_Handle,
}
Breach_Plane :: struct
{
	normal: [3]f64, offset: f64,
}
Breach_Leaf :: struct
{
	shape: physics.Shape_Handle,
	pose: physics.Rigid_Pose,
	minimum, maximum: [3]f64,
	planes: []Breach_Plane,
	vertices: [][3]f64,
	radius: f64,
}
Breach_Parent :: struct
{
	reference: sim.Collidable_Reference,
	pose: physics.Rigid_Pose,
	leaves: []Breach_Leaf,
}
Breach_Region_Record :: struct
{
	leaves: [2]int,
	clipped: u8,
	count: int,
	points: [sim.MAXIMUM_MANIFOLD_CONTACT_COUNT]physics.Solver_Contact_Point,
	buried_points, outside_points, unresolved_points: int,
}
Breach_Contact_Record :: struct
{
	pair: sim.Collidable_Pair,
	using primary: Breach_Region_Record,
	extra: []Breach_Region_Record,
	extra_count: int,
}
Breach_Owner :: struct
{
	world: physics.World,
	input: ^Breach_Input,
	shapes: map[u32]Breach_Loaded_Shape,
	parents: []Breach_Parent,
	records: []Breach_Contact_Record,
	static_offset, awake, sleeping, unpruned_child_products: int,
	changed_manifolds, checked_compound_points, unresolved_compound_points, buried_points, outside_points: int,
	max_unresolved_compound_points, first_unresolved_call: int,
	seam_contacts, seam_buried, last_points, last_regions: int,
}

breach_buffer :: proc "contextless" (values: []$T) -> memory.Buffer(T)
{
	return {memory=raw_data(values), length=i32(len(values)), id=memory.BUFFER_CALLER_OWNED_ID};
}

breach_load_shape :: proc(owner: ^Breach_Owner, shape: ^Breach_Shape) -> physics.Status
{
	handle: physics.Shape_Handle;
	status: physics.Status;
	switch sim.typed_index_type(shape.source)
	{
	case sim.SPHERE_TYPE_ID:
		handle, status = physics.shape_add(&owner.world, physics.Sphere{radius=shape.dimensions.x});
	case sim.BOX_TYPE_ID:
		d := shape.dimensions;
		handle, status = physics.shape_add(&owner.world, physics.Box{d.x, d.y, d.z});
	case sim.CONVEX_HULL_TYPE_ID:
		h := &shape.hull;
		source := sim.Convex_Hull{
			points=breach_buffer(h.points), bounding_planes=breach_buffer(h.planes),
			face_start_indices=breach_buffer(h.starts), face_vertex_indices=breach_buffer(h.indices),
			point_count=h.point_count,
		};
		handle, status = physics.shape_import_convex_hull(&owner.world, &source);
	case sim.COMPOUND_TYPE_ID:
		children := make([]sim.Compound_Child, len(shape.children));
		defer delete(children);
		for child, index in shape.children
		{
			loaded, present := owner.shapes[child.shape_index.packed];
			if !present
			{
				return .Invalid_Description;
			}
			children[index] = child;
			children[index].shape_index = loaded.handle;
		}
		handle, status = physics.shape_import_compound(&owner.world, children);
	case:
		return .Invalid_Description;
	}
	if status == .Ok
	{
		owner.shapes[shape.source.packed] = {source=shape, handle=handle};
	}
	return status;
}

breach_create :: proc(run: ^Run) -> physics.Status
{
	owner := &run.breach;
	owner.input = &breach_seam_input if run.options.fixture == .Breach_Seam else &breach_rubble_input;
	data := owner.input;
	d := physics.world_description_default();
	d.threading.worker_count = i32(run.options.workers);
	d.solve.substeps = 4;
	d.capacity.pending_pairs_per_worker = 8;
	d.timestepper = {step=stage_timestep, user_context=run};
	if status := physics.world_init_with_pool(&owner.world, d, &run.pool); status != .Ok
	{
		return status;
	}
	owner.shapes = make(map[u32]Breach_Loaded_Shape);
	for &shape in data.shapes
	{
		if status := breach_load_shape(owner, &shape); status != .Ok
		{
			return status;
		}
	}
	owner.static_offset = int(data.bodies[len(data.bodies)-1].handle.value)+1;
	parent_capacity := owner.static_offset+len(data.statics);
	owner.parents = make([]Breach_Parent, parent_capacity);
	owner.records = make([]Breach_Contact_Record, len(data.pairs));
	// preserve the captured native handles, including the slot retired by fracture
	gaps := make([dynamic]physics.Body_Handle);
	defer delete(gaps);
	next_handle: i32;
	for body in data.bodies
	{
		for next_handle < body.handle.value
		{
			gap, status := physics.body_add(&owner.world, physics.body_shapeless({}, physics.pose()));
			if status != .Ok
			{
				return status;
			}
			append(&gaps, gap);
			next_handle += 1;
		}
		description := body.state;
		shape := owner.shapes[description.collidable.shape.packed];
		description.collidable.shape = shape.handle;
		handle, status := physics.body_add(&owner.world, description);
		if status != .Ok || handle != body.handle
		{
			return .Invalid_Description;
		}
		next_handle += 1;
		ref, ref_status := sim.collidable_reference_body(sim.body_inertia_mobility(description.local_inertia), handle);
		if ref_status != .Ok
		{
			return ref_status;
		}
		parent := &owner.parents[handle.value];
		parent.reference, parent.pose = ref, description.pose;
		breach_prepare_leaves(owner, parent, shape);
	}
	for gap in gaps
	{
		if status := physics.body_remove(&owner.world, gap); status != .Ok
		{
			return status;
		}
	}
	for item in data.statics
	{
		description := item.state;
		shape := owner.shapes[description.shape.packed];
		description.shape = shape.handle;
		handle, status := physics.static_add(&owner.world, description, .None);
		if status != .Ok || handle != item.handle
		{
			return .Invalid_Description;
		}
		ref, ref_status := sim.collidable_reference_static(handle);
		if ref_status != .Ok
		{
			return ref_status;
		}
		parent := &owner.parents[owner.static_offset+int(handle.value)];
		parent.reference, parent.pose = ref, description.pose;
		breach_prepare_leaves(owner, parent, shape);
	}
	groups := make([dynamic]physics.Body_Handle);
	defer delete(groups);
	max_set: int;
	for body in data.bodies
	{
		max_set = max(max_set, body.set);
		if body.set == 0
		{
			owner.awake += 1;
		}
		else
		{
			owner.sleeping += 1;
		}
	}
	for set in 1 ..= max_set
	{
		clear(&groups);
		for body in data.bodies
		{
			if body.set == set
			{
				append(&groups, body.handle);
			}
		}
		if len(groups) != 0
		{
			if status := physics.bodies_sleep_group(&owner.world, groups[:]); status != .Ok
			{
				return status;
			}
		}
	}
	for key in data.pairs
	{
		a := breach_parent(owner, {u32(key>>32)});
		b := breach_parent(owner, {u32(key)});
		if a == nil || b == nil
		{
			return .Invalid_Description;
		}
		if (sim.collidable_reference_mobility(a.reference) == .Dynamic || sim.collidable_reference_mobility(b.reference) == .Dynamic) &&
			(len(a.leaves) > 1 || len(b.leaves) > 1)
		{
			owner.unpruned_child_products += len(a.leaves)*len(b.leaves);
		}
	}
	run.pairs.capacity = len(data.pairs);
	run.pairs.keys = make([]u64, run.pairs.capacity*run.options.workers);
	run.pairs.counts = make([]int, run.options.workers);
	run.seen = make([]u8, len(data.pairs));
	return .Ok;
}

breach_destroy :: proc(owner: ^Breach_Owner)
{
	if owner.world != nil
	{
		_ = physics.world_destroy(&owner.world);
	}
	for parent in owner.parents
	{
		for leaf in parent.leaves
		{
			delete(leaf.planes);
			delete(leaf.vertices);
		}
		delete(parent.leaves);
	}
	delete(owner.parents);
	for record in owner.records
	{
		delete(record.extra);
	}
	delete(owner.records);
	delete(owner.shapes);
}

@(private)
breach_parent :: proc "contextless" (owner: ^Breach_Owner, reference: sim.Collidable_Reference) -> ^Breach_Parent
{
	index := int(sim.collidable_reference_raw_handle(reference));
	if sim.collidable_reference_mobility(reference) == .Static
	{
		index += owner.static_offset;
	}
	if index < 0 || index >= len(owner.parents)
	{
		return nil;
	}
	parent := &owner.parents[index];
	return parent if len(parent.leaves) != 0 && parent.reference == reference else nil;
}

breach_prescribe :: proc(run: ^Run, simulation: ^sim.Simulation) -> sim.Physics_Status
{
	for body in run.breach.input.bodies
	{
		location, status := sim.bodies_resolve(&simulation.bodies, body.handle);
		if status != .Ok || (location.set_index == sim.BODIES_ACTIVE_SET_INDEX) != (body.set == 0)
		{
			return .Invalid_Description;
		}
		set := &simulation.bodies.sets.memory[location.set_index];
		set.dynamics_state.memory[location.index].motion = {pose=body.state.pose, velocity=body.state.velocity};
		if run.frame_index == 0 && body.set != 0
		{
			collidable := &set.collidables.memory[location.index];
			collidable.speculative_margin = body.margin;
			status = sim.broad_phase_update_leaf_bounds(&simulation.broad_phase, .Static, int(collidable.broad_phase_index), body.bounds);
			if status != .Ok
			{
				return status;
			}
		}
	}
	return .Ok;
}

breach_buffer_matches :: proc "contextless" (buffer: memory.Buffer($T), values: []T) -> collections.Comparison_Status
{
	return .Equal if int(buffer.length) == len(values) &&
		mem.compare_ptrs(buffer.memory, raw_data(values), len(values)*size_of(T)) == 0 else .Different;
}

breach_import_matches :: proc(run: ^Run) -> collections.Comparison_Status
{
	s := run.simulation;
	owner := &run.breach;
	if s.narrow_phase.callbacks != sim.narrow_phase_default_callbacks()
	{
		return .Different;
	}
	for _, shape in owner.shapes
	{
		raw, registration, status := sim.shape_registry_resolve(s.bodies.shapes, shape.handle);
		if status != .Ok || raw == nil || registration == nil ||
			sim.typed_index_type(shape.handle) != sim.typed_index_type(shape.source.source)
		{
			return .Different;
		}
		switch sim.typed_index_type(shape.handle)
		{
		case sim.SPHERE_TYPE_ID:
			if (^sim.Sphere)(raw).radius != shape.source.dimensions.x
			{
				return .Different;
			}
		case sim.BOX_TYPE_ID:
			box := (^sim.Box)(raw);
			if (math.Vector3{box.half_width, box.half_height, box.half_length}) != shape.source.dimensions
			{
				return .Different;
			}
		case sim.CONVEX_HULL_TYPE_ID:
			h := (^sim.Convex_Hull)(raw);
			input := &shape.source.hull;
			if h.point_count != input.point_count || breach_buffer_matches(h.points, input.points) == .Different ||
				breach_buffer_matches(h.bounding_planes, input.planes) == .Different || breach_buffer_matches(h.face_start_indices, input.starts) == .Different ||
				breach_buffer_matches(h.face_vertex_indices, input.indices) == .Different
			{
				return .Different;
			}
		case sim.COMPOUND_TYPE_ID:
			children := (^sim.Compound)(raw).children;
			if int(children.length) != len(shape.source.children)
			{
				return .Different;
			}
			for child, index in shape.source.children
			{
				expected := child;
				expected.shape_index = owner.shapes[child.shape_index.packed].handle;
				if children.memory[index] != expected
				{
					return .Different;
				}
			}
		case: return .Different;
		}
	}
	for item in owner.input.statics
	{
		actual, status := physics.static_get(&owner.world, item.handle);
		expected := item.state;
		expected.shape = owner.shapes[item.state.shape.packed].handle;
		if status != .Ok || actual != expected
		{
			return .Different;
		}
		index, found := sim.statics_resolve(&s.statics, item.handle);
		if found != .Ok
		{
			return .Different;
		}
		leaf := s.statics.statics.memory[index].broad_phase_index;
		bounds, bounded := sim.tree_get_leaf_bounds(&s.broad_phase.static_tree, int(leaf));
		if bounded != .Ok || bounds.min != item.bounds.min || bounds.max != item.bounds.max
		{
			return .Different;
		}
	}
	return .Equal;
}

breach_double :: proc "contextless" (v: math.Vector3) -> [3]f64
{
	return {f64(v.x), f64(v.y), f64(v.z)};
}

breach_dot :: proc "contextless" (a, b: [3]f64) -> f64
{
	return (a.x*b.x+a.y*b.y)+a.z*b.z;
}

breach_rotated :: proc "contextless" (v: [3]f64, rotation: math.Quaternion) -> [3]f64
{
	q: [3]f64 = {f64(rotation.x), f64(rotation.y), f64(rotation.z)};
	u: [3]f64 = {q.y*v.z-q.z*v.y, q.z*v.x-q.x*v.z, q.x*v.y-q.y*v.x};
	t: [3]f64 = {q.y*u.z-q.z*u.y, q.z*u.x-q.x*u.z, q.x*u.y-q.y*u.x};
	return v+2*(f64(rotation.w)*u+t);
}

breach_prepare_leaf :: proc(loaded: Breach_Loaded_Shape, pose: physics.Rigid_Pose) -> Breach_Leaf
{
	l: Breach_Leaf = {shape=loaded.handle, pose=pose};
	center := breach_double(pose.position);
	d := loaded.source.dimensions;
	switch sim.typed_index_type(loaded.handle)
	{
	case sim.SPHERE_TYPE_ID:
		l.radius = f64(d.x);
		l.minimum, l.maximum = center-l.radius, center+l.radius;
		return l;
	case sim.BOX_TYPE_ID:
		sizes := breach_double(d);
		l.vertices = make([][3]f64, 8);
		for &v, index in l.vertices
		{
			signs: [3]f64 = {1 if index&1 == 0 else -1, 1 if index&2 == 0 else -1, 1 if index&4 == 0 else -1};
			v = center+breach_rotated(sizes*signs, pose.orientation);
		}
		l.planes = make([]Breach_Plane, 6);
		for &plane, index in l.planes
		{
			axis := index/2;
			local: [3]f64;
			local[axis] = 1 if index%2 == 0 else -1;
			plane.normal = breach_rotated(local, pose.orientation);
			plane.offset = sizes[axis]+breach_dot(plane.normal, center);
		}
	case sim.CONVEX_HULL_TYPE_ID:
		h := &loaded.source.hull;
		source := sim.Convex_Hull{points=breach_buffer(h.points), bounding_planes=breach_buffer(h.planes)};
		l.vertices = make([][3]f64, int(h.point_count));
		for &v, index in l.vertices
		{
			v = center+breach_rotated(breach_double(sim.convex_hull_get_point(&source, index)), pose.orientation);
		}
		l.planes = make([]Breach_Plane, len(h.starts));
		for &plane, index in l.planes
		{
			normal, distance := sim.convex_hull_get_face_plane(&source, index);
			plane.normal = breach_rotated(breach_double(normal), pose.orientation);
			plane.offset = f64(distance)+breach_dot(plane.normal, center);
		}
	}
	l.minimum, l.maximum = l.vertices[0], l.vertices[0];
	for v in l.vertices[1:]
	{
		for axis in 0 ..< 3
		{
			l.minimum[axis], l.maximum[axis] = min(l.minimum[axis], v[axis]), max(l.maximum[axis], v[axis]);
		}
	}
	return l;
}

breach_prepare_leaves :: proc(owner: ^Breach_Owner, parent: ^Breach_Parent, loaded: Breach_Loaded_Shape)
{
	children := loaded.source.children;
	parent.leaves = make([]Breach_Leaf, max(1, len(children)));
	if len(children) == 0
	{
		parent.leaves[0] = breach_prepare_leaf(loaded, parent.pose);
		return;
	}
	for child, index in children
	{
		pose := sim.rigid_pose_concatenate({position=child.local_position, orientation=child.local_orientation}, parent.pose);
		parent.leaves[index] = breach_prepare_leaf(owner.shapes[child.shape_index.packed], pose);
	}
}
