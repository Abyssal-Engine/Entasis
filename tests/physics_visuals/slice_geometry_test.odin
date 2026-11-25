package physics_visuals

import math "entasis:math"

import core_math "core:math"
import "core:mem"
import "core:testing"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

@(test)
visual_slice_arbitrary_cuts_preserve_siblings_and_retire_sources :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	context.allocator = mem.tracking_allocator(&tracker);
	recipe: scenarios.Recipe;
	status: scene.Status;
	recipe, status = scenarios.recipe_admit(.Destruction_Slice, nil, frames=3, input=.Live);
	if !testing.expect_value(t, status, scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, scenarios.CATALOG[.Destruction_Slice].id, "example/destruction_slice");
	testing.expect(t, .Physics in scenarios.CATALOG[.Destruction_Slice].capabilities);
	testing.expect(t, .Input in scenarios.CATALOG[.Destruction_Slice].capabilities);
	session: scenarios.Session;
	defer scenarios.session_destroy(&session);
	if !testing.expect_value(t, scenarios.session_create(&session, recipe), scene.Status.Ok)
	{
		return;
	}
	owner: ^slice_lab.Case;
	#partial switch value in session.owner
	{
	case ^slice_lab.Case: owner = value;
	}
	if !testing.expect(t, owner != nil)
	{
		return;
	}
	testing.expect_value(t, session.axis, scene.Time_Axis.Physics);
	testing.expect_value(t, session.extent, 0);
	testing.expect_value(t, scenarios.session_frame_count(&session), 3);
	testing.expect_value(t, session.state, scenarios.Session_State.Paused);
	testing.expect_value(t, session.step_timing.workers, i32(1));
	testing.expect_value(t, session.step_timing.iterations, i32(1));
	testing.expect_value(t, session.step_timing.substeps, i32(4));
	initial_entities: int = len(session.observation.packet.entities);
	initial_geometries: int = len(session.observation.packet.geometries);
	testing.expect_value(t, scenarios.session_slice(&session, {0, 1, 0}, 2.9, {1, 0, 0}, -2.3, -2.15), scene.Status.End);
	testing.expect_value(t, owner.pending_count, 0);
	testing.expect_value(t, owner.cut_count, 0);
	testing.expect_value(t, owner.tick, 0);
	normal: scene.Vec3 = scene.Vec3{0.2, 1, 0.3}/core_math.sqrt(f32(1.13));
	tangent: scene.Vec3 = scene.Vec3{1, -0.2, 0}/core_math.sqrt(f32(1.04));
	offset: f64 = -3*f64(normal.x)+2*f64(normal.y);
	projection: f32 = -3*tangent.x+2*tangent.y;
	for invalid: int = 0; invalid < 9; invalid += 1
	{
		n: scene.Vec3 = normal;
		d: f64 = offset;
		u: scene.Vec3 = tangent;
		minimum, maximum: f32 = projection-1.2, projection+1.2;
		switch invalid
		{
		case 0: n = {};
		case 1: n *= 2;
		case 2: n.x = core_math.nan_f32();
		case 3: d = core_math.inf_f64(1);
		case 4: u = {};
		case 5: u *= 2;
		case 6: u = normal;
		case 7: minimum = core_math.nan_f32();
		case 8: maximum = minimum-1;
		}
		testing.expect_value(t, scenarios.session_slice(&session, n, d, u, minimum, maximum), scene.Status.Invalid_Data);
		testing.expect_value(t, owner.tick, 0);
		testing.expect_value(t, owner.cut_count, 0);
		testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
		testing.expect_value(t, owner.topology_revision, u32(0));
		testing.expect_value(t, owner.pending_count, 0);
		testing.expect_value(t, len(session.observation.packet.entities), initial_entities);
		testing.expect_value(t, len(session.observation.packet.geometries), initial_geometries);
	}
	target: int = 0;
	sibling_body: physics.Body_Handle = slice_lab.case_node(owner, 1).body;
	for cut: int = 0; cut < 2; cut += 1
	{
		parent_body: physics.Body_Handle = slice_lab.case_node(owner, target).body;
		body: physics.Body_State;
		native_status: physics.Status;
		body, native_status = physics.body_get(&owner.world, parent_body);
		if !testing.expect_value(t, native_status, physics.Status.Ok)
		{
			return;
		}
		offset = f64(normal.x)*f64(body.pose.position.x)+f64(normal.y)*f64(body.pose.position.y)+f64(normal.z)*f64(body.pose.position.z);
		projection = tangent.x*body.pose.position.x+tangent.y*body.pose.position.y+tangent.z*body.pose.position.z;
		parent_id, sibling_id: u32 = scene.NO_ENTITY, scene.NO_ENTITY;
		for id in session.observation.packet.frame.ids
		{
			entity: scene.Entity = session.observation.packet.entities[id];
			if entity.source_handle == parent_body.value
			{
				parent_id = id;
			}
			if entity.source_handle == sibling_body.value
			{
				sibling_id = id;
			}
		}
		if !testing.expect(t, parent_id != scene.NO_ENTITY && sibling_id != scene.NO_ENTITY)
		{
			return;
		}
		parent: scene.Entity = session.observation.packet.entities[parent_id];
		sibling: scene.Entity = session.observation.packet.entities[sibling_id];
		before_entities: int = len(session.observation.packet.entities);
		before_geometries: int = len(session.observation.packet.geometries);
		if !testing.expect_value(t, scenarios.session_slice(&session, normal, offset, tangent, projection-1.2, projection+1.2), scene.Status.Ok)
		{
			return;
		}
		queued: int = owner.pending_count;
		testing.expect_value(t, scenarios.session_slice(&session, normal, offset, tangent, projection-1.2, projection+1.2), scene.Status.Budget_Exceeded);
		testing.expect_value(t, owner.pending_count, queued);
		if !testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.cut_count, cut+1);
		testing.expect_value(t, owner.latest_cut_parent, target);
		testing.expect_value(t, slice_lab.case_node(owner, target).state, slice_lab.Node_State.Retired);
		testing.expect_value(t, session.state, scenarios.Session_State.Paused);
		testing.expect_value(t, session.observation.lifetimes[parent_id], scene.Availability.Unavailable);
		testing.expect_value(t, session.observation.packet.entities[parent_id], parent);
		testing.expect_value(t, session.observation.packet.entities[sibling_id], sibling);
		testing.expect_value(t, session.observation.lifetimes[sibling_id], scene.Availability.Available);
		testing.expect_value(t, len(session.observation.packet.entities), before_entities+2);
		testing.expect(t, len(session.observation.packet.geometries) >= before_geometries+4 && len(session.observation.packet.geometries) <= before_geometries+6);
		for id in session.observation.packet.frame.ids
		{
			testing.expect(t, id != parent_id);
		}
		for binding in session.observation.shapes
		{
			testing.expect(t, binding.geometry != parent.geometry);
		}
		_, native_status = physics.body_get(&owner.world, parent_body);
		testing.expect_value(t, native_status, physics.Status.Not_Found);
		testing.expect_value(t, session.step_timing.physics_ns, owner.physics_ns);
		testing.expect_value(t, session.step_timing.cut_ns, owner.cut_ns);
		testing.expect_value(t, session.step_timing.cut_count, owner.cut_count);
		testing.expect_value(t, session.observation.packet.frame.phase, scene.Phase.Active);
		testing.expect_value(t, session.observation.pending_bytes, u64(0));
		if !testing.expect_value(t, scene.frame_admit(&session.observation.packet.frame, session.observation.packet.entities[:], session.observation.packet.geometries[:]), scene.Status.Ok)
		{
			return;
		}
		for &geometry, index in session.observation.packet.geometries
		{
			if !testing.expect_value(t, scene.geometry_admit(&geometry, index), scene.Status.Ok)
			{
				return;
			}
		}
		cut_metrics: int;
		for metric in session.observation.packet.frame.metrics
		{
			if metric.kind == .Operation_Index
			{
				cut_metrics += 1;
				testing.expect_value(t, metric.value, f64(owner.cut_count));
			}
			testing.expect(t, metric.kind != .Impact_Tick);
		}
		testing.expect_value(t, cut_metrics, 1);
		visual_slice_surfaces(t, owner, &session.observation.packet);
		target = owner.latest_cut_children[0];
		sibling_body = slice_lab.case_node(owner, owner.latest_cut_children[1]).body;
	}
	testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
	scenarios.session_destroy(&session);
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

@(test)
visual_slice_perspective_endpoints_match_near_far_and_reverse :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	for reverse: int = 0; reverse < 2; reverse += 1
	{
		context.allocator = mem.tracking_allocator(&tracker);
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(.Destruction_Slice, nil, input=.Live);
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
		owner: ^slice_lab.Case;
		#partial switch value in session.owner
		{
		case ^slice_lab.Case: owner = value;
		}
		if !testing.expect(t, owner != nil)
		{
			return;
		}
		// the cone spans x +/-2 at depth15. it widens with distance, and its two
		// halfspaces must meet at one actual section point, including behind the eye
		positions: [5]physics.Vector3 = {{3, 5, 15}, {2, 5, -10}, {0, 5, -20}, {0, 5, -8}, {5.2, 5, 15}};
		for index: int = 0; index < owner.node_count; index += 1
		{
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, index);
			position: physics.Vector3 = {f32(index)*3, 30, 0};
			if index < len(positions)
			{
				position = positions[index];
			}
			if !testing.expect_value(t, physics.body_set_pose(&owner.world, node.body, physics.pose(position)), physics.Status.Ok)
			{
				return;
			}
		}
		normal: scene.Vec3 = {0, 1, 0};
		tangent: scene.Vec3 = {1, 0, 0};
		origin: scene.Vec3 = {0, 5, -15};
		boundaries: [2]scene.Vec3 = {scene.Vec3{15, 0, 2}/core_math.sqrt(f32(229)), scene.Vec3{-15, 0, 2}/core_math.sqrt(f32(229))};
		if reverse != 0
		{
			normal, tangent = -normal, -tangent;
			boundaries[0], boundaries[1] = boundaries[1], boundaries[0];
		}
		support: [2]f64 = {-core_math.F64_MAX, -core_math.F64_MAX};
		for vertex: int = 0; vertex < int(slice_lab.case_node(owner, 2).source.hull.point_count); vertex += 1
		{
			point: physics.Vector3 = simulation.convex_hull_get_point(&slice_lab.case_node(owner, 2).source.hull, vertex);
			for boundary, side in boundaries
			{
				support[side] = max(support[side], f64(boundary.x)*f64(point.x)+f64(boundary.z)*(f64(point.z)-5));
			}
		}
		testing.expect(t, support[0] > 0 && support[1] > 0);
		for invalid: int = 0; invalid < 10; invalid += 1
		{
			request: slice_lab.Slice_Request = {normal={normal.x, normal.y, normal.z},
				tangent={tangent.x, tangent.y, tangent.z}, offset=f64(normal.y)*5, extent=.Perspective,
				origin={origin.x, origin.y, origin.z}, boundaries={{boundaries[0].x, boundaries[0].y, boundaries[0].z},
					{boundaries[1].x, boundaries[1].y, boundaries[1].z}}};
			switch invalid
			{
			case 0: request.origin.x = core_math.nan_f32();
			case 1: request.boundaries[0].x = core_math.inf_f32(1);
			case 2: request.boundaries[0] = {};
			case 3: request.boundaries[0] = math.vector3_scale(request.boundaries[0], 2);
			case 4: request.boundaries[0] = request.normal;
			case 5: request.boundaries[1] = request.boundaries[0];
			case 6: request.boundaries[1] = math.vector3_negate(request.boundaries[0]);
			case 7: request.offset += 1;
			case 8: request.extent = slice_lab.Slice_Extent(255);
			case 9: request.tangent = {};
			}
			testing.expect_value(t, slice_lab.case_request_slice(owner, &request), physics.Status.Invalid_Argument);
			testing.expect_value(t, owner.pending_count, 0);
			testing.expect_value(t, owner.tick, 0);
			testing.expect_value(t, owner.cut_count, 0);
			testing.expect_value(t, owner.node_count, slice_lab.ROOT_COUNT);
			testing.expect_value(t, owner.topology_revision, u32(0));
		}
		testing.expect_value(t, scenarios.session_slice_perspective(&session, normal, tangent, {100, 5, -15}, boundaries), scene.Status.End);
		testing.expect_value(t, owner.pending_count, 0);
		if !testing.expect_value(t, scenarios.session_slice_perspective(&session, normal, tangent, origin, boundaries), scene.Status.Ok) ||
			!testing.expect_value(t, owner.pending_count, 2)
		{
			return;
		}
		testing.expect_value(t, owner.pending_node, 0);
		testing.expect_value(t, slice_lab.case_node(owner, owner.pending_node).pending_next, 3);
		for cut: int = 0; cut < 2; cut += 1
		{
			if !testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, owner.cut_count, cut+1);
			testing.expect_value(t, owner.latest_cut_parent, 0 if cut == 0 else 3);
			testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
			visual_slice_surfaces(t, owner, &session.observation.packet);
		}
		for index in ([3]int{1, 2, 4})
		{
			testing.expect_value(t, slice_lab.case_node(owner, index).state, slice_lab.Node_State.Live);
			testing.expect_value(t, slice_lab.case_node(owner, index).body, owner.parents[index]);
		}
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

@(test)
visual_slice_perspective_queued_drift_preserves_uncut_targets :: proc (t: ^testing.T)
{
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	{
		context.allocator = mem.tracking_allocator(&tracker);
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(.Destruction_Slice, nil, input=.Live);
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
		owner: ^slice_lab.Case;
		#partial switch value in session.owner
		{
		case ^slice_lab.Case: owner = value;
		}
		if !testing.expect(t, owner != nil)
		{
			return;
		}
		for index: int = 0; index < owner.node_count; index += 1
		{
			node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, index);
			position: physics.Vector3 = {f32(index)*3, 30, 0};
			if index < 2
			{
				position = {0, 5, -8 if index == 0 else 0};
			}
			if !testing.expect_value(t, physics.body_set_pose(&owner.world, node.body, physics.pose(position)), physics.Status.Ok)
			{
				return;
			}
		}
		boundaries: [2]scene.Vec3 = {scene.Vec3{15, 0, 2}/core_math.sqrt(f32(229)), scene.Vec3{-15, 0, 2}/core_math.sqrt(f32(229))};
		if !testing.expect_value(t, scenarios.session_slice_perspective(&session, {0, 1, 0}, {1, 0, 0}, {0, 5, -15}, boundaries), scene.Status.Ok) ||
			!testing.expect_value(t, owner.pending_count, 2) ||
			!testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.cut_count, 1);
		target: physics.Body_Handle = slice_lab.case_node(owner, 1).body;
		if !testing.expect_value(t, physics.body_set_pose(&owner.world, target, physics.pose({10, 5, 0})), physics.Status.Ok)
		{
			return;
		}
		before_entities: int = len(session.observation.packet.entities);
		before_geometries: int = len(session.observation.packet.geometries);
		if !testing.expect_value(t, scenarios.session_step(&session, {mode=.Live}), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.pending_head, owner.pending_count);
		testing.expect_value(t, owner.cut_count, 1);
		testing.expect_value(t, owner.topology_revision, u32(1));
		testing.expect_value(t, slice_lab.case_node(owner, 1).state, slice_lab.Node_State.Live);
		testing.expect_value(t, slice_lab.case_node(owner, 1).body, target);
		testing.expect_value(t, owner.session.workers.memory[0].fracture.job_count, 1);
		testing.expect_value(t, owner.operation, "perspective target miss");
		testing.expect_value(t, len(session.observation.packet.entities), before_entities);
		testing.expect_value(t, len(session.observation.packet.geometries), before_geometries);
		testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
		visual_slice_surfaces(t, owner, &session.observation.packet);
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}
