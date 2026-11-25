package physics_visuals

import "core:testing"
import "core:math"
import "core:mem"
import citadel "entasis_examples:showcases/destruction_citadel"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

visual_citadel_generated_cut :: proc (t: ^testing.T, job: ^destruction.Fracture_Job, source_points: []physics.Vector3, source_faces: int)
{
	testing.expect_value(t, job.result.kind, cooking.Cooked_Cut_Kind.Complete);
	if !testing.expect(t, len(job.result.provenance.cap) >= 3)
	{
		return;
	}
	normal: [3]f64 = {f64(job.request.plane.normal.x), f64(job.request.plane.normal.y), f64(job.request.plane.normal.z)};
	axes: int;
	for component in normal
	{
		if abs(component) > 1e-4
		{
			axes += 1;
		}
	}
	testing.expect(t, axes >= 2);
	length: f64 = math.sqrt(normal.x*normal.x+normal.y*normal.y+normal.z*normal.z);
	scale: f64 = 1;
	for index: int = 0; index < len(source_points); index += 1
	{
		point: physics.Vector3 = source_points[index];
		scale = max(scale, f64(max(abs(point.x), abs(point.y), abs(point.z))));
	}
	tolerance: f64 = 1e-4*scale;
	new_vertices: int;
	for vertex in job.result.provenance.cap
	{
		distance: f64 = (normal.x*f64(vertex.position.x)+normal.y*f64(vertex.position.y)+normal.z*f64(vertex.position.z)-job.request.plane.offset)/length;
		testing.expect(t, abs(distance) <= tolerance);
		if vertex.source_id >= i32(len(source_points))
		{
			nearest: f64 = math.F64_MAX;
			for index: int = 0; index < len(source_points); index += 1
			{
				point: physics.Vector3 = source_points[index];
				nearest = min(nearest, f64(max(abs(point.x-vertex.position.x), abs(point.y-vertex.position.y), abs(point.z-vertex.position.z))));
			}
			testing.expect(t, nearest > tolerance);
			new_vertices += 1;
		}
		for side: int = 0; side < 2; side += 1
		{
			half: ^cooking.Cooked_Cut_Half = &job.result.front if side == 0 else &job.result.back;
			found: scene.Availability;
			for id, index in job.result.provenance.vertex_ids[side]
			{
				if id == vertex.source_id
				{
					point: physics.Vector3 = simulation.convex_hull_get_point(&half.cooked.hull, index);
					testing.expect(t, f64(abs(point.x+half.cooked.center.x-vertex.position.x)) <= tolerance);
					testing.expect(t, f64(abs(point.y+half.cooked.center.y-vertex.position.y)) <= tolerance);
					testing.expect(t, f64(abs(point.z+half.cooked.center.z-vertex.position.z)) <= tolerance);
					found = .Available;
					break;
				}
			}
			testing.expect_value(t, found, scene.Availability.Available);
		}
	}
	testing.expect(t, new_vertices >= 3);
	for faces in job.result.provenance.faces
	{
		caps: int;
		for face in faces
		{
			if face.source_face == -1
			{
				caps += 1;
				testing.expect_value(t, face.cut_plane_id, job.request.plane_id);
				testing.expect_value(t, int(face.count), len(job.result.provenance.cap));
			}
			else
			{
				testing.expect(t, face.source_face >= 0 && face.source_face < i32(source_faces));
			}
		}
		testing.expect_value(t, caps, 1);
	}
}

visual_citadel_observed_hulls :: proc (t: ^testing.T, owner: ^citadel.Case, packet: ^scene.Scene_Packet)
{
	live: int;
	for &node in owner.nodes[:owner.node_count]
	{
		if node.state == .Retired
		{
			continue;
		}
		live += 1;
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&owner.world, node.body);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		hull: ^simulation.Convex_Hull;
		hull, status = physics.shape_borrow_typed(&owner.world, body.collidable.shape, simulation.Convex_Hull);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		geometry: ^scene.Geometry;
		for id in packet.frame.ids
		{
			entity: scene.Entity = packet.entities[id];
			if entity.kind == .Body && entity.source_handle == node.body.value
			{
				testing.expect_value(t, entity.group, u32(3) if node.root == 7 else u32(0));
				geometry = &packet.geometries[entity.geometry];
				break;
			}
		}
		if !testing.expect(t, geometry != nil)
		{
			return;
		}
		if !testing.expect_value(t, hull.point_count, node.source.hull.point_count)
		{
			return;
		}
		parts: [2]^scene.Geometry;
		if geometry.kind == .Compound
		{
			for child in geometry.children
			{
				if !testing.expect(t, child.part < 2)
				{
					return;
				}
				testing.expect_value(t, child.pose, scene.IDENTITY);
				testing.expect(t, parts[child.part] == nil);
				parts[child.part] = &packet.geometries[child.geometry];
			}
		}
		else
		{
			testing.expect_value(t, geometry.kind, scene.Geometry_Kind.Triangles);
			parts[0] = geometry;
		}
		counts: [2]int;
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			start: int = int(hull.face_start_indices.memory[face]);
			end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
			part: int = 1 if node.face_kinds[face] == .Fracture else 0;
			counts[part] += (end-start-2)*3;
		}
		for count, part in counts
		{
			if count == 0
			{
				testing.expect(t, parts[part] == nil);
				continue;
			}
			if !testing.expect(t, parts[part] != nil)
			{
				return;
			}
			mesh: ^scene.Geometry = parts[part];
			testing.expect_value(t, mesh.kind, scene.Geometry_Kind.Triangles);
			if !testing.expect_value(t, len(mesh.vertices), int(hull.point_count)) ||
				!testing.expect_value(t, len(mesh.indices), count)
			{
				return;
			}
			for vertex, index in mesh.vertices
			{
				actual: physics.Vector3 = simulation.convex_hull_get_point(hull, index);
				expected: physics.Vector3 = simulation.convex_hull_get_point(&node.source.hull, index);
				testing.expect_value(t, actual, expected);
				testing.expect_value(t, vertex, scene.Vec3{actual.x, actual.y, actual.z});
			}
		}
		cursor: [2]int;
		for face: int = 0; face < int(hull.face_start_indices.length); face += 1
		{
			start: int = int(hull.face_start_indices.memory[face]);
			end: int = int(hull.face_start_indices.memory[face+1]) if face+1 < int(hull.face_start_indices.length) else int(hull.face_vertex_indices.length);
			part: int = 1 if node.face_kinds[face] == .Fracture else 0;
			mesh: ^scene.Geometry = parts[part];
			for vertex: int = start+1; vertex < end-1; vertex += 1
			{
				testing.expect_value(t, mesh.indices[cursor[part]], u32(hull.face_vertex_indices.memory[start]));
				testing.expect_value(t, mesh.indices[cursor[part]+1], u32(hull.face_vertex_indices.memory[vertex]));
				testing.expect_value(t, mesh.indices[cursor[part]+2], u32(hull.face_vertex_indices.memory[vertex+1]));
				cursor[part] += 3;
			}
		}
	}
	testing.expect_value(t, live, owner.current_leaf_count);
}

@(test)
visual_citadel_impact_replaces_structure_without_pausing :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	context.allocator = mem.tracking_allocator(&tracker);
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Citadel, nil);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	session: scenarios.Session;
	defer scenarios.session_destroy(&session);
	if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, session.state, scenarios.Session_State.Paused);
	owner: ^citadel.Case;
	#partial switch value in session.owner
	{
	case ^citadel.Case: owner = value;
	}
	if !testing.expect(t, owner != nil)
	{
		return;
	}
	parents: [citadel.ROOT_COUNT]physics.Body_Handle = owner.parents;
	shapes: [citadel.ROOT_COUNT]physics.Shape_Handle = owner.original_shapes;
	testing.expect_value(t, session.step_timing.availability, scene.Availability.Available);
	testing.expect_value(t, session.step_timing.physics_ns, i64(0));
	testing.expect_value(t, session.step_timing.cut_ns, i64(0));
	testing.expect_value(t, session.step_timing.workers, i32(1));
	testing.expect_value(t, session.step_timing.iterations, i32(1));
	testing.expect_value(t, session.step_timing.substeps, i32(4));
	testing.expect_value(t, owner.description.threading.external_dispatcher, nil);
	testing.expect_value(t, owner.session.description.dispatcher, nil);
	testing.expect_value(t, owner.description.allocator, context.allocator);
	testing.expect_value(t, owner.physics_ns, i64(0));
	testing.expect_value(t, owner.cut_ns, i64(0));
	testing.expect_value(t, owner.current_leaf_count, citadel.ROOT_COUNT);
	visual_citadel_observed_hulls(t, owner, &session.observation.packet);
	previous_revision: u32;
	previous_cuts, publications: int;
	previous_publication_tick: u64;
	retired_shapes: [citadel.MAX_CUTS]physics.Shape_Handle;
	reused_shapes: int;
	// preserve source observations independently of the retired job scratch
	source_points: [][256]physics.Vector3 = make([][256]physics.Vector3, citadel.MAX_NODES);
	defer if source_points != nil
	{
		delete(source_points);
	}
	source_counts, source_faces: [citadel.MAX_NODES]int;
	for tick: int = 0; tick < session.extent; tick += 1
	{
		previous_ids: [citadel.MAX_BODIES+1]u32;
		previous_entities: [citadel.MAX_BODIES+1]scene.Entity;
		previous_shapes: [citadel.MAX_BODIES+1]physics.Shape_Handle;
		previous_count: int = len(session.observation.packet.frame.ids);
		entity_count: int = len(session.observation.packet.entities);
		geometry_count: int = len(session.observation.packet.geometries);
		cut_count: int = owner.cut_count;
		for id, index in session.observation.packet.frame.ids
		{
			previous_ids[index] = id;
			previous_entities[index] = session.observation.packet.entities[id];
			for binding in session.observation.shapes
			{
				if binding.geometry == previous_entities[index].geometry
				{
					previous_shapes[index] = binding.handle;
					break;
				}
			}
		}
		for node, index in owner.nodes[:owner.node_count]
		{
			if node.state == .Retired
			{
				continue;
			}
			source_counts[index], source_faces[index] = int(node.source.hull.point_count), int(node.source.hull.face_start_indices.length);
			for vertex: int = 0; vertex < source_counts[index]; vertex += 1
			{
				source_points[index][vertex] = simulation.convex_hull_get_point(&node.source.hull, vertex);
			}
		}
		if !testing.expect_value(t, scenarios.session_step(&session), scene.Status.Ok)
		{
			return;
		}
		frame: ^scene.Frame = &session.observation.packet.frame;
		testing.expect_value(t, session.step_timing.availability, scene.Availability.Available);
		testing.expect(t, session.step_timing.physics_ns > 0);
		testing.expect_value(t, session.step_timing.physics_ns, owner.physics_ns);
		testing.expect_value(t, session.step_timing.cut_ns, owner.cut_ns);
		testing.expect_value(t, session.step_timing.tick, owner.tick);
		testing.expect_value(t, session.step_timing.impact_tick, owner.impact_tick);
		testing.expect_value(t, session.step_timing.cut_count, owner.cut_count);
		testing.expect_value(t, session.step_timing.workers, owner.description.threading.worker_count);
		testing.expect_value(t, session.step_timing.iterations, owner.description.solve.velocity_iterations);
		testing.expect_value(t, session.step_timing.substeps, owner.description.solve.substeps);
		if owner.cut_count > cut_count
		{
			testing.expect(t, session.step_timing.cut_ns > 0);
		}
		else
		{
			testing.expect_value(t, session.step_timing.cut_ns, i64(0));
		}
		testing.expect_value(t, frame.phase, scene.Phase.Completed if tick+1 == session.extent else scene.Phase.Active);
		testing.expect_value(t, len(frame.ids), owner.current_leaf_count+2);
		testing.expect_value(t, len(session.observation.packet.entities), citadel.ROOT_COUNT+2+2*owner.cut_count);
		testing.expect_value(t, len(frame.metrics), 7);
		testing.expect_value(t, session.observation.pending_bytes, u64(0));
		testing.expect(t, observation.observation_bytes(&session.observation) <= session.observation.budget);
		testing.expect(t, scenarios.session_bytes(&session) <= scene.DEFAULT_BUDGET);
		testing.expect_value(t, scene.frame_admit(frame, session.observation.packet.entities[:],
			session.observation.packet.geometries[:]), scene.Status.Ok);
		leaves, cut_metrics, impact_metrics, impact_overlays: int;
		for id in frame.ids
		{
			group: u32 = session.observation.packet.entities[id].group;
			if group == 0 || group == 3
			{
				leaves += 1;
			}
		}
		testing.expect_value(t, leaves, owner.current_leaf_count);
		floors, projectiles: int;
		for entity in session.observation.packet.entities
		{
			if entity.kind == .Static
			{
				floors += 1;
				testing.expect_value(t, entity.source_handle, owner.floor.value);
			}
			else if entity.kind == .Body && entity.source_handle == owner.projectile.value
			{
				projectiles += 1;
				testing.expect_value(t, entity.group, u32(1));
			}
		}
		testing.expect_value(t, floors, 1);
		testing.expect_value(t, projectiles, 1);
		for metric in frame.metrics
		{
			#partial switch metric.kind
			{
			case .Operation_Index:
				cut_metrics += 1;
				testing.expect_value(t, metric.value, f64(owner.cut_count));
			case .Impact_Tick:
				impact_metrics += 1;
				testing.expect_value(t, metric.value, f64(owner.impact_tick) if owner.impact_tick > 0 else f64(-1));
			}
		}
		testing.expect_value(t, cut_metrics, 1);
		testing.expect_value(t, impact_metrics, 1);
		visual_expect_frame_metrics(t, frame, {{.Destruction_Pieces, f64(owner.current_leaf_count)}});
		for overlay in frame.overlays
		{
			if overlay.kind == .Contact_Impulse
			{
				impact_overlays += 1;
				testing.expect(t, overlay.value > 0);
				testing.expect_value(t, overlay.value, owner.impact_impulse);
				testing.expect_value(t, overlay.a, scene.Vec3{owner.impact_position.x, owner.impact_position.y, owner.impact_position.z});
				testing.expect_value(t, overlay.b, overlay.a+scene.Vec3{owner.impact_normal.x, owner.impact_normal.y, owner.impact_normal.z}*owner.impact_impulse);
			}
		}
		testing.expect_value(t, impact_overlays, 1 if owner.impact_tick > 0 else 0);
		if owner.topology_revision != previous_revision
		{
			testing.expect_value(t, frame.phase, scene.Phase.Active);
			testing.expect(t, frame.tick > previous_publication_tick);
			testing.expect_value(t, owner.cut_count, previous_cuts+1);
			testing.expect_value(t, owner.topology_revision, previous_revision+1);
			testing.expect_value(t, owner.latest_cut_tick, int(frame.tick));
			testing.expect_value(t, len(session.observation.packet.entities), entity_count+2);
			testing.expect(t, len(session.observation.packet.geometries) >= geometry_count+4 &&
				len(session.observation.packet.geometries) <= geometry_count+6);
			record: citadel.Cut_Record = owner.cut_records[owner.cut_count-1];
			retired: int;
			for index: int = 0; index < previous_count; index += 1
			{
				id: u32 = previous_ids[index];
				entity: scene.Entity = previous_entities[index];
				if entity.kind == .Body && entity.source_handle == record.parent_body.value
				{
					retired += 1;
					retired_shapes[previous_cuts] = previous_shapes[index];
					testing.expect_value(t, session.observation.lifetimes[id], scene.Availability.Unavailable);
					for live_id in frame.ids
					{
						testing.expect(t, live_id != id);
					}
					for binding in session.observation.shapes
					{
						testing.expect(t, binding.geometry != entity.geometry);
					}
					continue;
				}
				testing.expect_value(t, session.observation.lifetimes[id], scene.Availability.Available);
				testing.expect_value(t, session.observation.packet.entities[id], entity);
				instances, bindings: int;
				for live_id in frame.ids
				{
					if live_id == id
					{
						instances += 1;
					}
				}
				for binding in session.observation.shapes
				{
					if binding.geometry == entity.geometry
					{
						bindings += 1;
						testing.expect_value(t, binding.handle, previous_shapes[index]);
					}
				}
				testing.expect_value(t, instances, 1);
				testing.expect_value(t, bindings, 1);
			}
			testing.expect_value(t, retired, 1);
			parent: ^citadel.Fracture_Node = &owner.nodes[owner.latest_cut_parent];
			testing.expect(t, parent.state == .Retired);
			native_status: physics.Status;
			_, native_status = physics.body_get(&owner.world, parent.body);
			testing.expect_value(t, native_status, physics.Status.Not_Found);
			job: ^destruction.Fracture_Job = &destruction.session_object_at(&owner.session, record.parent).job;
			visual_citadel_generated_cut(t, job, source_points[record.parent][:source_counts[record.parent]], source_faces[record.parent]);
			for child, side in owner.latest_cut_children
			{
				node: ^citadel.Fracture_Node = &owner.nodes[child];
				entity: scene.Entity = session.observation.packet.entities[entity_count+side];
				testing.expect_value(t, entity.kind, scene.Object_Kind.Body);
				testing.expect_value(t, entity.source_handle, node.body.value);
				testing.expect(t, int(entity.geometry) >= geometry_count);
				body: physics.Body_State;
				body, native_status = physics.body_get(&owner.world, node.body);
				testing.expect_value(t, native_status, physics.Status.Ok);
				bindings: int;
				for binding in session.observation.shapes
				{
					if binding.geometry == entity.geometry
					{
						bindings += 1;
						testing.expect_value(t, binding.handle, body.collidable.shape);
					}
				}
				testing.expect_value(t, bindings, 1);
				for shape in retired_shapes[:previous_cuts]
				{
					if shape == body.collidable.shape
					{
						reused_shapes += 1;
					}
				}
				testing.expect_value(t, node.parent, owner.latest_cut_parent);
				testing.expect_value(t, node.root, parent.root);
				testing.expect_value(t, node.depth, parent.depth+1);
				testing.expect_value(t, node.source, &job.result.front.cooked if side == 0 else &job.result.back.cooked);
				for face, index in job.result.provenance.faces[side]
				{
					if face.source_face == -1
					{
						testing.expect(t, node.face_kinds[index] == .Fracture);
					}
					else
					{
						testing.expect_value(t, node.face_kinds[index], parent.face_kinds[face.source_face]);
					}
				}
			}
			if publications == 0
			{
				testing.expect_value(t, parent.root, 0);
				testing.expect(t, owner.impact_tick > 0);
				for root: int = 1; root < citadel.ROOT_COUNT; root += 1
				{
					body: physics.Body_State;
					body, native_status = physics.body_get(&owner.world, parents[root]);
					testing.expect_value(t, native_status, physics.Status.Ok);
					testing.expect_value(t, body.collidable.shape, shapes[root]);
					testing.expect(t, owner.nodes[root].state == .Whole);
				}
			}
			visual_citadel_observed_hulls(t, owner, &session.observation.packet);
			publications += 1;
			previous_revision, previous_cuts, previous_publication_tick = owner.topology_revision, owner.cut_count, frame.tick;
		}
	}
	testing.expect_value(t, session.state, scenarios.Session_State.Completed);
	testing.expect(t, publications > 1 && owner.impacted_root_count > 1);
	testing.expect(t, reused_shapes > 0);
	testing.expect(t, owner.cut_count <= citadel.MAX_CUTS && owner.current_leaf_count <= citadel.MAX_LEAVES);
	testing.expect_value(t, owner.current_leaf_count, citadel.ROOT_COUNT+owner.cut_count);
	testing.expect_value(t, citadel.case_check(owner), physics.Status.Ok);
	visual_citadel_nonfinite_motion(t, owner);
	delete(source_points);
	source_points = nil;
	scenarios.session_destroy(&session);
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.allocation_map), 0);
	if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, session.tick, 0);
	testing.expect_value(t, session.state, scenarios.Session_State.Paused);
	testing.expect_value(t, session.step_timing.availability, scene.Availability.Available);
	testing.expect_value(t, session.step_timing.physics_ns, i64(0));
	testing.expect_value(t, session.step_timing.cut_ns, i64(0));
	testing.expect_value(t, session.step_timing.tick, 0);
	testing.expect_value(t, session.step_timing.impact_tick, 0);
	testing.expect_value(t, session.step_timing.cut_count, 0);
	testing.expect_value(t, session.step_timing.workers, i32(1));
	testing.expect_value(t, session.step_timing.iterations, i32(1));
	testing.expect_value(t, session.step_timing.substeps, i32(4));
	for metric in session.observation.packet.frame.metrics
	{
		#partial switch metric.kind
		{
		case .Impact_Tick: testing.expect_value(t, metric.value, f64(-1));
		case .Operation_Index: testing.expect_value(t, metric.value, f64(0));
		}
	}
	for overlay in session.observation.packet.frame.overlays
	{
		testing.expect(t, overlay.kind != .Contact_Impulse);
	}
	scenarios.session_destroy(&session);
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.allocation_map), 0);
}

visual_citadel_nonfinite_motion :: proc(t: ^testing.T, owner: ^citadel.Case)
{
	handle: physics.Body_Handle = physics.body_handle_invalid();
	for node in owner.nodes[:owner.node_count]
	{
		if node.state != .Retired
		{
			handle = node.body;
			break;
		}
	}
	if !testing.expect_value(t, physics.body_awaken(&owner.world, handle), physics.Status.Ok)
	{
		return;
	}
	view: physics.Active_Body_View;
	status: physics.Status;
	view, status = physics.active_body_view(&owner.world);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	for index in 0 ..< view.count
	{
		if view.handles[index] != handle
		{
			continue;
		}
		linear: ^physics.Vector3 = &view.dynamics[index].motion.velocity.linear;
		velocity: physics.Vector3 = linear^;
		linear.x = math.nan_f32();
		testing.expect_value(t, citadel.case_check(owner), physics.Status.Invalid_Description);
		linear^ = velocity;
		testing.expect_value(t, citadel.case_check(owner), physics.Status.Ok);
		return;
	}
	testing.expectf(t, false, "awakened Citadel body %v is missing", handle);
}
