#+test
package physics_viewer

import "core:fmt"
import "core:mem"
import "core:testing"
import "core:time"
import rl "vendor:raylib"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"
import slice_lab "entasis_examples:showcases/destruction_slice"
import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Slice_Spam_Mode :: enum
{
	Fresh_Straight,
	Curve_Then_Straight,
	Curved_Spam,
	Seeded,
}

Slice_Spam_Target_Policy :: enum
{
	Selected_Root,
	Registered_Root,
}

Slice_Spam_Snapshot_Mode :: enum
{
	Capture,
	Verify,
}

Slice_Spam_Target_Snapshot :: struct
{
	target: int,
	counts: [7]int,
	children: [2]int,
	assets: int,
	body_shape: physics.Shape_Handle,
	material: [dynamic]u8,
	offset: int,
}

Slice_Spam_Observation :: struct
{
	started: time.Tick,
	wall_limit: time.Duration,
	mode: Slice_Spam_Mode,
	target_root: int,
	target_policy: Slice_Spam_Target_Policy,
	stroke, sample, frame: int,
	request_target, request_root: int,
	request_route: slice_lab.Node_Geometry,
	path_after_step: slice_lab.Path_Cut_State,
	hull_two_ray, hull_curved, mesh_two_ray, mesh_curved: int,
	hull_publications, mesh_publications, convex_publications: int,
	target_mesh_recuts: int,
	convex_two_ray, convex_curved: int,
	root_admissions, root_publications: [slice_lab.ROOT_COUNT]int,
	first_decline_tick, continued_ticks, publications_after_decline: int,
	first_root_decline_tick, publications_after_root_decline: int,
	first_recenter_decline_tick, recenter_continued_ticks, publications_after_recenter_decline: int,
	first_inverse_decline_tick, inverse_continued_ticks: int,
	target_snapshot: Slice_Spam_Target_Snapshot,
	steps, refusals, descendant_publications: int,
	seed: u32,
}

slice_spam_seeded_frame :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture) -> scene.Status
{
	packet: ^scene.Scene_Packet = &f.session.observation.packet;
	if !testing.expect_value(t, scene.frame_admit(&packet.frame, packet.entities[:], packet.geometries[:]), scene.Status.Ok) ||
		!testing.expect_value(t, packet.frame.tick, u64(f.owner.tick)) ||
		!testing.expect_value(t, len(packet.frame.ids), f.owner.body_count) ||
		!testing.expect_value(t, slice_lab.case_check(f.owner), physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	for &geometry, index in packet.geometries
	{
		if !testing.expect_value(t, scene.geometry_admit(&geometry, index), scene.Status.Ok)
		{
			return .Invalid_Data;
		}
	}
	for id, index in packet.frame.ids
	{
		entity: scene.Entity = packet.entities[id];
		if !testing.expect(t, int(entity.geometry) < len(packet.geometries)) ||
			!testing.expect_value(t, entity.kind, scene.Object_Kind.Body)
		{
			return .Invalid_Data;
		}
		handle: physics.Body_Handle = {entity.source_handle};
		body, status := physics.body_get(&f.owner.world, handle);
		if !testing.expect_value(t, status, physics.Status.Ok) ||
			!testing.expect_value(t, packet.frame.poses[index], observation.copy_pose(body.pose)) ||
			!testing.expect(t, handle == f.owner.floor || slice_lab.case_body_node(f.owner, handle) >= 0)
		{
			return .Invalid_Data;
		}
		for previous in packet.frame.ids[:index]
		{
			if !testing.expect(t, packet.entities[previous].source_handle != handle.value)
			{
				return .Invalid_Data;
			}
		}
	}
	return .Ok;
}

slice_spam_snapshot_span :: proc(t: ^testing.T, snapshot: ^Slice_Spam_Target_Snapshot,
	bytes: []u8, mode: Slice_Spam_Snapshot_Mode) -> scene.Status
{
	if mode == .Capture
	{
		_, error := append(&snapshot.material, ..bytes);
		if error != nil
		{
			return .Out_Of_Memory;
		}
	}
	else if !testing.expect(t, len(bytes) <= len(snapshot.material)-snapshot.offset) ||
		(len(bytes) > 0 && !testing.expect_value(t,
		mem.compare_ptrs(raw_data(bytes), &snapshot.material[snapshot.offset], len(bytes)), 0))
	{
		return .Invalid_Data;
	}
	snapshot.offset += len(bytes);
	return .Ok;
}

// one current target owns this reused test snapshot. the fixture omits physics state
slice_spam_target_snapshot :: proc(t: ^testing.T, owner: ^slice_lab.Case, target: int,
	snapshot: ^Slice_Spam_Target_Snapshot, mode: Slice_Spam_Snapshot_Mode) -> scene.Status
{
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, target);
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	counts: [7]int = {owner.node_count, owner.cut_count, int(owner.topology_revision), owner.body_count,
		owner.mesh_body_count, owner.convex_body_count, owner.latest_cut_parent};
	if mode == .Capture
	{
		clear(&snapshot.material);
		snapshot.target, snapshot.counts, snapshot.children = target, counts, owner.latest_cut_children;
		snapshot.assets, snapshot.body_shape = owner.source_context.live_assets, body.collidable.shape;
	}
	else if !testing.expect_value(t, snapshot.target, target) ||
		!testing.expect_value(t, counts, snapshot.counts) ||
		!testing.expect_value(t, owner.latest_cut_children, snapshot.children) ||
		!testing.expect_value(t, owner.source_context.live_assets, snapshot.assets) ||
		!testing.expect_value(t, body.collidable.shape, snapshot.body_shape)
	{
		return .Invalid_Data;
	}
	snapshot.offset = 0;
	// consuming a target clears only its pending link. every material/owner field stays exact
	header: []u8 = mem.slice_to_bytes((cast([^]slice_lab.Fracture_Node)node)[:1]);
	link: int = int(offset_of(slice_lab.Fracture_Node, pending_next));
	for bytes in ([13][]u8{header[:link], header[link+size_of(int):],
		mem.slice_to_bytes(node.face_kinds), mem.slice_to_bytes(node.visual.vertices),
		mem.slice_to_bytes(node.visual.parts), mem.slice_to_bytes(node.visual.exterior), mem.slice_to_bytes(node.visual.interior),
		mem.slice_to_bytes(node.proxy.vertices), mem.slice_to_bytes(node.proxy.parts),
		mem.slice_to_bytes(node.proxy.exterior), mem.slice_to_bytes(node.proxy.interior),
		mem.slice_to_bytes(node.cells.memory[:node.cell_count]), mem.slice_to_bytes(node.native_leaves.memory[:node.leaf_count])})
	{
		result: scene.Status = slice_spam_snapshot_span(t, snapshot, bytes, mode);
		if result != .Ok
		{
			return result;
		}
	}
	for index: int = -1; index < node.cell_count; index += 1
	{
		cooked: ^cooking.Cooked_Hull = node.source;
		if index >= 0
		{
			cooked = &node.cells.memory[index].cooked;
		}
		if cooked == nil
		{
			continue;
		}
		hull: ^physics.Convex_Hull = &cooked.hull;
		for bytes in ([5][]u8{mem.slice_to_bytes((cast([^]cooking.Cooked_Hull)cooked)[:1]),
			mem.slice_to_bytes(hull.points.memory[:hull.points.length]),
			mem.slice_to_bytes(hull.bounding_planes.memory[:hull.bounding_planes.length]),
			mem.slice_to_bytes(hull.face_start_indices.memory[:hull.face_start_indices.length]),
			mem.slice_to_bytes(hull.face_vertex_indices.memory[:hull.face_vertex_indices.length])})
		{
			result: scene.Status = slice_spam_snapshot_span(t, snapshot, bytes, mode);
			if result != .Ok
			{
				return result;
			}
		}
	}
	native: ^physics.Simulation;
	native, status = physics.world_borrow_simulation(&owner.world);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	registry: ^simulation.Shape_Registry = simulation.simulation_shape_registry(native);
	for &batch in registry.batches[:registry.registered_type_count]
	{
		counts: [2]int = {batch.active_count, batch.slot_count};
		for bytes in ([2][]u8{mem.slice_to_bytes(counts[:]), mem.slice_to_bytes(batch.references.memory[:batch.slot_count])})
		{
			result: scene.Status = slice_spam_snapshot_span(t, snapshot, bytes, mode);
			if result != .Ok
			{
				return result;
			}
		}
	}
	if mode == .Verify && !testing.expect_value(t, snapshot.offset, len(snapshot.material))
	{
		return .Invalid_Data;
	}
	return .Ok;
}

// inspect the copied, normalized request at native admission, before stepping
slice_spam_classify_request :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture,
	observation: ^Slice_Spam_Observation) -> scene.Status
{
	owner: ^slice_lab.Case = f.owner;
	if owner.path.state != .Requested || owner.path.ray_count == 0 ||
		(observation.path_after_step != .Empty && observation.request_target == owner.pending_node)
	{
		return .Ok;
	}
	if observation.target_policy == .Registered_Root &&
		!testing.expect(t, owner.pending_node >= 0 && owner.pending_node < owner.node_count)
	{
		return .Invalid_Data;
	}
	node: ^slice_lab.Fracture_Node = slice_lab.case_node(owner, owner.pending_node);
	fragment: slice_lab.Node_Geometry = .Convex_Compound if owner.fragment_collider == .Convex_Compound else .Mesh;
	if observation.target_policy == .Registered_Root &&
		(!testing.expect(t, node.root >= 0 && node.root < slice_lab.ROOT_COUNT) ||
		!testing.expect_value(t, node.state, slice_lab.Node_State.Live) ||
		!testing.expect(t, node.geometry == .Hull || node.geometry == fragment))
	{
		return .Invalid_Data;
	}
	body: physics.Body_State;
	info: physics.Shape_Info;
	status: physics.Status;
	body, status = physics.body_get(&owner.world, node.body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	info, status = physics.shape_inspect(&owner.world, body.collidable.shape);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return .Invalid_Data;
	}
	rays: int = owner.path.ray_count;
	route: slice_lab.Node_Geometry = .Hull;
	if rays > 2 || node.geometry != .Hull
	{
		route = fragment;
	}
	expected_type: physics.Shape_Type_ID = physics.SHAPE_TYPE_CONVEX_HULL;
	#partial switch node.geometry
	{
	case .Mesh: expected_type = physics.SHAPE_TYPE_MESH;
	case .Convex_Compound:
		expected_type = physics.SHAPE_TYPE_CONVEX_HULL if node.cell_count == 1 else physics.SHAPE_TYPE_BIG_COMPOUND;
	}
	if (observation.target_policy == .Selected_Root && !testing.expect_value(t, node.root, observation.target_root)) ||
		!testing.expect_value(t, info.type_id, expected_type)
	{
		return .Invalid_Data;
	}
	if observation.mode == .Fresh_Straight ||
		(observation.mode == .Curve_Then_Straight && observation.stroke > 0)
	{
		if !testing.expect_value(t, rays, 2) ||
			!testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Hull if observation.mode == .Fresh_Straight else route)
		{
			return .Invalid_Data;
		}
	}
	else if observation.mode == .Curve_Then_Straight
	{
		if !testing.expect(t, rays > 2) || !testing.expect_value(t, node.geometry, slice_lab.Node_Geometry.Hull)
		{
			return .Invalid_Data;
		}
	}
	if node.geometry == .Hull
	{
		if rays == 2
		{
			observation.hull_two_ray += 1;
		}
		else
		{
			observation.hull_curved += 1;
		}
	}
	else if node.geometry == .Mesh
	{
		if rays == 2
		{
			observation.mesh_two_ray += 1;
		}
		else
		{
			observation.mesh_curved += 1;
		}
	}
	else if rays == 2
	{
		observation.convex_two_ray += 1;
	}
	else
	{
		observation.convex_curved += 1;
	}
	if observation.target_policy == .Registered_Root
	{
		observation.root_admissions[node.root] += 1;
	}
	observation.request_target, observation.request_root = owner.pending_node, node.root;
	observation.request_route = route;
	return .Ok;
}

// collider inspection proves the selected route was actually published
slice_spam_verify_publication :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture,
	observation: ^Slice_Spam_Observation) -> scene.Status
{
	if !testing.expect_value(t, f.owner.latest_cut_parent, observation.request_target)
	{
		return .Invalid_Data;
	}
	for child in f.owner.latest_cut_children
	{
		node: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, child);
		if observation.target_policy == .Registered_Root &&
			!testing.expect_value(t, node.root, observation.request_root)
		{
			return .Invalid_Data;
		}
		body: physics.Body_State;
		info: physics.Shape_Info;
		status: physics.Status;
		body, status = physics.body_get(&f.owner.world, node.body);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return .Invalid_Data;
		}
		info, status = physics.shape_inspect(&f.owner.world, body.collidable.shape);
		expected_type: physics.Shape_Type_ID = physics.SHAPE_TYPE_CONVEX_HULL;
		#partial switch observation.request_route
		{
		case .Mesh: expected_type = physics.SHAPE_TYPE_MESH;
		case .Convex_Compound:
			if !testing.expect(t, node.cell_count > 0) || !testing.expect_value(t, node.leaf_count, node.cell_count)
			{
				return .Invalid_Data;
			}
			expected_type = physics.SHAPE_TYPE_CONVEX_HULL if node.cell_count == 1 else physics.SHAPE_TYPE_BIG_COMPOUND;
		}
		if !testing.expect_value(t, status, physics.Status.Ok) ||
			!testing.expect_value(t, node.geometry, observation.request_route) ||
			!testing.expect_value(t, info.type_id, expected_type)
		{
			return .Invalid_Data;
		}
	}
	if observation.request_route == .Hull
	{
		observation.hull_publications += 1;
	}
	else if observation.request_route == .Mesh
	{
		observation.mesh_publications += 1;
		if observation.request_root == observation.target_root &&
			slice_lab.case_node(f.owner, observation.request_target).geometry == .Mesh
		{
			observation.target_mesh_recuts += 1;
		}
	}
	else
	{
		observation.convex_publications += 1;
	}
	if observation.target_policy == .Registered_Root
	{
		observation.root_publications[observation.request_root] += 1;
	}
	if observation.mode == .Seeded
	{
		parent: ^slice_lab.Fracture_Node = slice_lab.case_node(f.owner, observation.request_target);
		_, body_status := physics.body_get(&f.owner.world, parent.body);
		if !testing.expect_value(t, parent.state, slice_lab.Node_State.Retired) ||
			!testing.expect_value(t, body_status, physics.Status.Not_Found)
		{
			return .Invalid_Data;
		}
		if parent.parent >= 0
		{
			observation.descendant_publications += 1;
		}
	}
	return .Ok;
}

// sample the real gesture before each fixed physics tick, including busy queue flushing
slice_spam_sample_step :: proc(t: ^testing.T, f: ^Slice_Crossing_Test_Fixture, action: Slice_Pointer_Action,
	point: rl.Vector2, observation: ^Slice_Spam_Observation) -> (status: scene.Status)
{
	previous_target: int = f.owner.pending_node;
	stage: string = "wall limit";
	defer if status != .Ok
	{
		fmt.eprintfln("Slice stress failed during %s at tick %d with status %v (scenario=%v root=%d mode=%v stroke=%d sample=%d frame=%d action=%v point=%v target=%d)",
			stage, f.owner.tick, status, f.session.recipe.scenario,
			observation.target_root, observation.mode, observation.stroke, observation.sample, observation.frame,
			action, point, previous_target);
		fmt.eprintfln("Case operation=%q session=%v phase=%v gesture=%v result=%v cuts=%d cut_status=%v clip_status=%v path=%v native_pending=%d/%d viewer_pending=%d",
			f.owner.operation, f.session.state, f.session.phase, f.viewer.slice.state, f.viewer.slice.result,
			f.owner.cut_count, f.owner.last_cut_status, f.owner.last_clip_status, f.owner.path.state,
			f.owner.pending_head, f.owner.pending_count, f.viewer.slice.stroke.pending_count);
		if observation.mode == .Seeded
		{
			projection: slice_lab.Slice_Crossing_Projection = slice_crossing_projection(f.camera, f.bounds);
			ray: physics.Vector3 = slice_lab.slice_stroke_ray(&projection, point);
			fmt.eprintfln("SLICE_SEEDED_FAILURE seed=%#x origin=%v ray=%v cooking=%v placement=%v",
				observation.seed, projection.origin, ray, f.owner.convex.last_cooking_rejection, f.owner.convex.last_rejection);
			for change in destruction.session_changes(&f.owner.session)
			{
				fmt.eprintfln("Slice Session outcome=%v cut=%v cooking=%v reason=%v bonds=%v placement=%v",
					destruction.session_change_outcome(change), change.cut_status, change.cook_status,
					change.cook_rejection, change.bond_status, change.asset_update_status);
			}
		}
	}
	if time.tick_since(observation.started) > observation.wall_limit
	{
		return .Budget_Exceeded;
	}
	stage = "gesture submission";
	slice_crossing_test_sample(f, action, point);
	previous_target = f.owner.pending_node;
	gesture_status: scene.Status = f.viewer.slice.result;
	if gesture_status != .Ok && gesture_status != .End &&
		(gesture_status != .Budget_Exceeded || (observation.mode == .Seeded && f.viewer.slice.submission != .Waiting_For_Case))
	{
		return gesture_status;
	}
	stage = "request classification";
	classification: scene.Status = slice_spam_classify_request(t, f, observation);
	if classification != .Ok
	{
		return classification;
	}
	previous_cuts: int = f.owner.cut_count;
	previous_head: int = f.owner.pending_head;
	previous_tick: int = f.owner.tick;
	observation.target_snapshot.target = -1;
	if observation.target_policy == .Registered_Root && f.owner.pending_head < f.owner.pending_count &&
		f.owner.path.state == .Requested && (observation.mode == .Seeded || observation.request_route == .Convex_Compound)
	{
		stage = "rollback snapshot capture";
		result: scene.Status = slice_spam_target_snapshot(t, f.owner, previous_target, &observation.target_snapshot, .Capture);
		if result != .Ok
		{
			return result;
		}
	}
	stage = "Session step";
	status = scenarios.session_step(&f.session, {mode=.Live});
	if status != .Ok
	{
		return status;
	}
	stage = "step verification";
	observation.steps += 1;
	observation.path_after_step = f.owner.path.state;
	if observation.mode == .Seeded
	{
		stage = "seeded frame";
		if !testing.expect_value(t, f.owner.tick, previous_tick+1) ||
			slice_spam_seeded_frame(t, f) != .Ok
		{
			return .Invalid_Data;
		}
		if f.owner.pending_head > previous_head && f.owner.cut_count == previous_cuts
		{
			stage = "seeded refusal preservation";
			if slice_spam_target_snapshot(t, f.owner, previous_target, &observation.target_snapshot, .Verify) != .Ok ||
				!testing.expect_value(t, f.owner.path.state, slice_lab.Path_Cut_State.Empty) ||
				!testing.expect_value(t, slice_lab.case_node(f.owner, previous_target).pending_next, -1)
			{
				return .Invalid_Data;
			}
			observation.refusals += 1;
		}
	}
	if observation.target_policy == .Registered_Root &&
		observation.first_decline_tick > 0 && f.owner.tick > observation.first_decline_tick
	{
		if !testing.expect_value(t, f.session.phase, scene.Phase.Active) ||
			!testing.expect(t, f.session.state == .Paused || f.session.state == .Running)
		{
			return .Invalid_Data;
		}
		observation.continued_ticks += 1;
		if observation.first_recenter_decline_tick > 0 && f.owner.tick > observation.first_recenter_decline_tick
		{
			observation.recenter_continued_ticks += 1;
		}
		if observation.first_inverse_decline_tick > 0 && f.owner.tick > observation.first_inverse_decline_tick
		{
			observation.inverse_continued_ticks += 1;
		}
	}
	if f.owner.pending_head > previous_head && f.owner.cut_count == previous_cuts &&
		observation.target_policy == .Registered_Root && observation.request_route == .Convex_Compound
	{
		reason: cooking.Cooked_Cut_Rejection_Reason = f.owner.convex.last_cooking_rejection;
		root_reason: slice_lab.Convex_Partition_Rejection_Reason = f.owner.convex.last_rejection;
		if reason != .None || root_reason != .None
		{
			if !testing.expect(t, reason == .None || root_reason == .None)
			{
				return .Invalid_Data;
			}
			if observation.first_decline_tick == 0
			{
				observation.first_decline_tick = f.owner.tick;
			}
			if root_reason == .Root_Center_Not_Representable && observation.first_root_decline_tick == 0
			{
				observation.first_root_decline_tick = f.owner.tick;
			}
			if reason == .Recentered_Volume_Not_Preserved || reason == .Inverse_Product_Not_Preserved
			{
				if slice_spam_target_snapshot(t, f.owner, previous_target, &observation.target_snapshot, .Verify) != .Ok ||
					!testing.expect_value(t, f.owner.convex.row_count, 0) ||
					!testing.expect_value(t, f.owner.convex.output_count, 0) ||
					!testing.expect_value(t, f.owner.convex.op_count, 0) ||
					!testing.expect_value(t, f.owner.convex_publication.cell_count, [2]int{}) ||
					!testing.expect_value(t, f.owner.convex_publication.leaf_count, [2]int{}) ||
					!testing.expect_value(t, f.owner.path.ray_count, 0) ||
					!testing.expect_value(t, f.owner.path.scratch_byte_limit, u64(0)) ||
					!testing.expect_value(t, f.owner.path.added, 0) ||
					!testing.expect_value(t, slice_lab.case_node(f.owner, previous_target).pending_next, -1)
				{
					return .Invalid_Data;
				}
				for side: int = 0; side < 2; side += 1
				{
					if !testing.expect(t, f.owner.pending_visual[side].ownership == .Empty) ||
						!testing.expect(t, f.owner.path.proxies[side].ownership == .Empty) ||
						!testing.expect(t, f.owner.path.cooked[side].state != .Ready) ||
						!testing.expect_value(t, f.owner.path.shapes[side], physics.shape_handle_invalid()) ||
						!testing.expect_value(t, f.owner.path.bodies[side], physics.body_handle_invalid())
					{
						return .Invalid_Data;
					}
				}
				if reason == .Recentered_Volume_Not_Preserved && observation.first_recenter_decline_tick == 0
				{
					observation.first_recenter_decline_tick = f.owner.tick;
				}
				if reason == .Inverse_Product_Not_Preserved && observation.first_inverse_decline_tick == 0
				{
					observation.first_inverse_decline_tick = f.owner.tick;
				}
			}
			if !testing.expect_value(t, f.owner.path.state, slice_lab.Path_Cut_State.Empty) ||
				!testing.expect_value(t, f.session.phase, scene.Phase.Active) ||
				!testing.expect(t, f.session.state == .Paused || f.session.state == .Running)
			{
				return .Invalid_Data;
			}
		}
	}
	if f.owner.cut_count > previous_cuts
	{
		if slice_spam_verify_publication(t, f, observation) != .Ok
		{
			return .Invalid_Data;
		}
		if observation.target_policy == .Registered_Root && observation.first_decline_tick > 0 &&
			f.owner.tick > observation.first_decline_tick
		{
			observation.publications_after_decline += 1;
		}
		if observation.target_policy == .Registered_Root && observation.first_root_decline_tick > 0 &&
			f.owner.tick > observation.first_root_decline_tick
		{
			observation.publications_after_root_decline += 1;
		}
		if observation.target_policy == .Registered_Root && observation.first_recenter_decline_tick > 0 &&
			f.owner.tick > observation.first_recenter_decline_tick
		{
			observation.publications_after_recenter_decline += 1;
		}
	}
	return .Ok;
}
