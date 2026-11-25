#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "base:intrinsics"
import "core:math"
import "core:mem"
import "core:slice"
import "core:testing"
import rl "vendor:raylib"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import bridge_art "entasis_examples:showcases/destruction_connectivity/presentation"
import assets "entasis_examples:showcases/destruction_assets"
import observation "entasis_tools:physics/observation"
import scenarios "entasis_tools:physics/scenarios"
import scene "entasis_tools:physics/scene"

@(test)
destruction_showcase_paused_actions_respect_current_observation_budget :: proc(t: ^testing.T)
{
	for phase in 0 ..< 4
	{
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(.Destruction_Connectivity, nil, input=.Live);
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		s: scenarios.Session;
		if !testing.expect_value(t, scenarios.session_create(&s, recipe, scene.DEFAULT_BUDGET, .Current), scene.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
		owner: ^connectivity.Case = s.owner.(^connectivity.Case);
		v: Viewer = {mode=.Live, count=1, live=&s, budget=scene.DEFAULT_BUDGET,
			cursor={count=scenarios.session_frame_count(&s), playback=.Paused}};
		// retained resource identities are accounted for but never submitted to GL
		v.panes[0] = {renderer={presentation=.Connectivity, bytes=1<<20, shader={id=42},
			geometry_count=len(s.observation.packet.geometries), entity_count=len(s.observation.packet.entities)},
			policy=showcase_policy(.Connectivity),
			camera={distance=8, yaw=-f32(math.PI/2)},
			texture={id=53, texture={id=54, width=8, height=8}, depth={id=55, width=8, height=8}}, cached=.Available};
		showcase_test_display(t, &v.panes[0], &s.observation.packet, v.budget);
		defer scene.packet_destroy(&v.panes[0].live_display);
		initial_bytes: u64 = observation.observation_bytes(&s.observation);
		ray: physics.Ray = connectivity.case_target_ray(assets.BRIDGE_DEMO_TARGETS[0]);
		if phase == 0
		{
			connectivity_test_parked_projectile_reuse(t, &v, owner);
			// startup is still paused with the allowance cached before resource admission
			v.budget = viewer_content_bytes(&v);
		}
		else if phase == 1
		{
			// this budget admits the old and replacement target concurrently. once
			// replacement completes, only the old 512-byte target allowance is spare
			v.budget = viewer_content_bytes(&v)+u64(1280*800*8);
			testing.expect_value(t, viewer_live_observation_budget(&v), scene.Status.Ok);
			v.panes[0].texture.texture.width, v.panes[0].texture.depth.width = 1280, 1280;
			v.panes[0].texture.texture.height, v.panes[0].texture.depth.height = 800, 800;
		}
		else
		{
			total: u64 = viewer_content_bytes(&v);
			v.budget = total-initial_bytes-1 if phase == 2 else total-1;
			retained: Pane = v.panes[0];
			frame: scene.Frame = s.observation.packet.frame;
			cursor: scene.Cursor = v.cursor;
			allowance: u64 = s.observation.budget;
			testing.expect_value(t, destruction_showcase_pick(&v, ray, v.panes[0].camera), scene.Status.Budget_Exceeded);
			testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &retained, size_of(Pane)), 0);
			testing.expect_value(t, mem.compare_ptrs(&s.observation.packet.frame, &frame, size_of(scene.Frame)), 0);
			testing.expect_value(t, v.cursor, cursor);
			testing.expect_value(t, s.state, scenarios.Session_State.Paused);
			testing.expect_value(t, s.tick, 0);
			testing.expect_value(t, s.observation.budget, allowance);
			for projectile in owner.projectiles
			{
				testing.expect_value(t, projectile.state, connectivity.Shot_State.Idle);
			}
			testing.expect_value(t, owner.launch_count, 0);
			testing.expect_value(t, v.required_bytes, total);
			testing.expect_value(t, v.available_bytes, v.budget);
			continue;
		}
		testing.expect_value(t, owner.projectiles[0].state, connectivity.Shot_State.Idle);
		before: [assets.BRIDGE_BOND_COUNT]f32;
		object: ^destruction.Session_Object;
		native: destruction.Session_Status;
		object, native = destruction.session_resolve(&owner.session, owner.root);
		if !testing.expect_value(t, native, destruction.Session_Status.Ok)
		{
			return;
		}
		intrinsics.mem_copy_non_overlapping(raw_data(before[:]), raw_data(object.cluster.instances[0].bond_health), size_of(before));
		launch_tick: int = s.tick;
		launch_count: int = owner.launch_count;
		launch_bytes: u64 = connectivity.case_storage_bytes(owner);
		status = destruction_showcase_pick(&v, ray, v.panes[0].camera);
		if phase == 1 && status == .Budget_Exceeded
		{
			if !testing.expect_value(t, v.budget_scope, scenarios.Step_Budget_Scope.Shared) ||
				!testing.expectf(t, s.state == .Paused && owner.launch_count == launch_count,
					"cold launch status=%v state=%v launched=%d native bytes=%d -> %d", status, s.state,
					owner.launch_count-launch_count, launch_bytes, connectivity.case_storage_bytes(owner))
			{
				return;
			}
			testing.expect(t, v.required_bytes > v.available_bytes);
			v.budget = scene.DEFAULT_BUDGET;
			if !testing.expect_value(t, destruction_showcase_clear(&v), scene.Status.Ok)
			{
				return;
			}
			status = destruction_showcase_pick(&v, ray, v.panes[0].camera);
		}
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, owner.launch_count, launch_count+1);
		testing.expect_value(t, s.tick, launch_tick);
		testing.expect_value(t, owner.tick, u64(launch_tick));
		testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
		testing.expect_value(t, owner.projectiles[0].state, connectivity.Shot_State.Flight);
		object, native = destruction.session_resolve(&owner.session, owner.root);
		if !testing.expect_value(t, native, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect(t, slice.equal(before[:], object.cluster.instances[0].bond_health));
		connectivity_test_visible_projectile(t, &s, owner, 0);
		v.budget = viewer_content_bytes(&v)+u64(512*phase);
		testing.expect_value(t, viewer_live_observation_budget(&v), scene.Status.Ok);
		testing.expect_value(t, s.observation.budget, observation.observation_bytes(&s.observation)+u64(512*phase));
		connectivity_test_stepped_split_admission(t, &v, owner);
	}
}

connectivity_test_frame_stats :: proc(t: ^testing.T, frame: ^scene.Frame, shots, contacts, flying, cuts: f64)
{
	expected: [5]scene.Metric = {{.Bridge_Shots_Fired, shots}, {.Bridge_Ball_Contacts, contacts},
		{.Bridge_Balls_In_Flight, flying}, {.Bridge_Runtime_Cuts, cuts}, {.Bridge_Span_Released, 0}};
	for value in expected
	{
		matches: int;
		for actual in frame.metrics
		{
			if actual.kind == value.kind
			{
				testing.expect_value(t, actual, value);
				matches += 1;
			}
		}
		testing.expect_value(t, matches, 1);
	}
}

connectivity_test_visible_projectile :: proc(t: ^testing.T, s: ^scenarios.Session, owner: ^connectivity.Case, slot: int)
{
	packet: ^scene.Scene_Packet = &s.observation.packet;
	entity: u32 = s.bridge_projectile_entities[slot];
	handle: physics.Body_Handle = owner.projectiles[slot].body;
	testing.expect_value(t, packet.geometries[packet.entities[entity].geometry].kind, scene.Geometry_Kind.Sphere);
	testing.expect_value(t, packet.entities[entity].source_handle, handle.value);
	body: physics.Body_State;
	status: physics.Status;
	body, status = physics.body_get(&owner.world, handle);
	testing.expect_value(t, status, physics.Status.Ok);
	index: int;
	index, _ = slice.linear_search(packet.frame.ids[:], entity);
	if testing.expect(t, index >= 0)
	{
		testing.expect_value(t, packet.frame.poses[index], observation.copy_pose(body.pose));
	}
}

connectivity_test_parked_projectile_reuse :: proc(t: ^testing.T, v: ^Viewer, owner: ^connectivity.Case)
{
	s: ^scenarios.Session = v.live;
	packet: ^scene.Scene_Packet = &s.observation.packet;
	entities: [connectivity.PROJECTILE_COUNT]u32 = s.bridge_projectile_entities;
	geometry_count, entity_count: int = len(packet.geometries), len(packet.entities);
	rays: [2]physics.Ray = {
		physics.ray({0, 4, -6}, {0, -.6, .8}, 12),
		physics.ray({0, 14, -18}, {0, 0, 1}, 1000),
	};
	before: u32 = owner.topology_revision;
	reserved_sphere: u32 = packet.entities[entities[0]].geometry;
	for entity in entities
	{
		testing.expect_value(t, s.observation.lifetimes[entity], scene.Availability.Unavailable);
		testing.expect_value(t, packet.entities[entity].geometry, reserved_sphere);
	}
	launch_tick: int = s.tick;
	launch_count: int = owner.launch_count;
	for ray, slot in rays
	{
		if slot == 1
		{
			pane: ^Pane = &v.panes[0];
			pane.cached_camera = {target={0, 14, 0}, distance=18, yaw=-f32(math.PI/2)};
			pane.data_dirty = .Unavailable;
			v.ui.image_count = 1;
			v.ui.images[0] = {0, 0, 8, 8};
			pointer: rl.Vector2 = {4, 4};
			testing.expect_value(t, viewport_positional_ready(v), scene.Availability.Unavailable);
			testing.expect_value(t, viewport_positional_ready(v, .Displayed), scene.Availability.Available);
			{
				retained: Pane = pane^;
				budget: u64 = v.budget;
				plan: rendering.Renderer_Resource_Plan;
				empty: rendering.Renderer;
				defer rendering.renderer_resources_discard(&plan, &empty);
				pane.renderer = {presentation=.Connectivity, bridge_style=bridge_art.packet_style(packet)};
				if !testing.expect_value(t, rendering.renderer_resources_plan(&plan, &pane.renderer, packet, scene.DEFAULT_BUDGET, 0), scene.Status.Ok)
				{
					return;
				}
				rendering.renderer_resources_commit(&plan, &pane.renderer, packet);
				pane.camera = {target={0, 4.8, 0}, distance=36, yaw=-f32(math.PI/2), pitch=0.17, control=.Free};
				v.budget = viewer_content_bytes(v);
				// the new view needs first-use style storage and rejects before GL
				testing.expect_value(t, viewport_render(v), scene.Status.Ok);
				testing.expect_value(t, pane.prepare_status, scene.Status.Budget_Exceeded);
				required, available: u64 = v.required_bytes, v.available_bytes;
				v.ui.input = .Scene;
				destruction_showcase_press(v, pointer);
				testing.expect_value(t, destruction_showcase_pick(v, ray, pane.cached_camera), scene.Status.Budget_Exceeded);
				testing.expect_value(t, owner.launch_count, launch_count+slot);
				testing.expect_value(t, v.ui.status, scene.Status.Budget_Exceeded);
				testing.expect_value(t, v.ui.viewport_status_owner, &pane.prepare_status);
				testing.expect_value(t, v.required_bytes, required);
				testing.expect_value(t, v.available_bytes, available);
				pane.camera = pane.cached_camera;
				testing.expect_value(t, viewport_render(v), scene.Status.Ok);
				testing.expect_value(t, pane.prepare_status, scene.Status.Ok);
				testing.expect_value(t, v.ui.status, scene.Status.Ok);
				pane^ = retained;
				v.budget = budget;
			}
			v.ui.input = .Form;
			destruction_showcase_press(v, pointer);
			testing.expect_value(t, owner.launch_count, launch_count+slot);
			v.ui.input = .Scene;
			destruction_showcase_press(v, pointer);
			if !testing.expect_value(t, owner.launch_count, launch_count+slot+1) ||
				!testing.expect_value(t, v.ui.status, scene.Status.Ok)
			{
				return;
			}
			v.ui.image_count = 0;
		}
		else if !testing.expect_value(t, destruction_showcase_pick(v, ray, v.panes[0].camera), scene.Status.Ok)
		{
			return;
		}
		connectivity_test_visible_projectile(t, s, owner, slot);
		body: physics.Body_State;
		status: physics.Status;
		body, status = physics.body_get(&owner.world, owner.projectiles[slot].body);
		if !testing.expect_value(t, status, physics.Status.Ok)
		{
			return;
		}
		muzzle: physics.Vector3 = vectors.vector3_scale(vectors.vector3_normalize(ray.direction), connectivity.PROJECTILE_MUZZLE_OFFSET);
		expected: physics.Vector3 = vectors.vector3_add(ray.origin, muzzle);
		testing.expect(t, vectors.vector3_length(vectors.vector3_subtract(body.pose.position, expected)) < 0.0001);
	}
	testing.expect(t, entities[0] != entities[1]);
	testing.expect(t, owner.projectiles[0].body != owner.projectiles[1].body);
	testing.expect_value(t, s.tick, launch_tick);
	testing.expect_value(t, owner.launch_count, launch_count+len(rays));
	if !testing.expect_value(t, select_frame(v, s.tick+1), scene.Status.Ok)
	{
		return;
	}
	for slot in 0 ..< len(rays)
	{
		testing.expect_value(t, owner.projectiles[slot].state, connectivity.Shot_State.Flight);
		connectivity_test_visible_projectile(t, s, owner, slot);
	}
	for _ in 0 ..< connectivity.PROJECTILE_LIFETIME
	{
		if owner.projectiles[0].state == .Idle && owner.projectiles[1].state == .Idle
		{
			break;
		}
		if !testing.expect_value(t, select_frame(v, s.tick+1), scene.Status.Ok)
		{
			return;
		}
	}
	testing.expect_value(t, owner.shot_damage_count, 0);
	testing.expect_value(t, owner.topology_revision, before);
	for entity, slot in entities
	{
		testing.expect_value(t, owner.projectiles[slot].state, connectivity.Shot_State.Idle);
		testing.expect_value(t, s.observation.lifetimes[entity], scene.Availability.Unavailable);
		index: int;
		index, _ = slice.linear_search(packet.frame.ids[:], entity);
		testing.expect(t, index < 0);
	}
	testing.expect_value(t, len(packet.geometries), geometry_count);
	testing.expect_value(t, len(packet.entities), entity_count);
}

connectivity_test_stepped_split_admission :: proc(t: ^testing.T, v: ^Viewer, owner: ^connectivity.Case)
{
	status: scene.Status;
	for _ in 0 ..< connectivity.PROJECTILE_LIFETIME+1
	{
		retained: Pane = v.panes[0];
		display: ^scene.Scene_Packet = packet(v, 0);
		retained_frame: scene.Frame = display.frame;
		presented_tick: int = v.cursor.index;
		native_tick: u64 = owner.tick;
		status = select_frame(v, v.live.tick+1);
		if status == .Budget_Exceeded
		{
			testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &retained, size_of(Pane)), 0);
			testing.expect_value(t, v.cursor.playback, scene.Playback.Paused);
			testing.expect_value(t, v.cursor.index, presented_tick);
			testing.expect_value(t, v.budget_scope, scenarios.Step_Budget_Scope.Shared);
			testing.expect_value(t, v.available_bytes, v.budget);
			testing.expect(t, v.required_bytes > v.available_bytes);
			testing.expect_value(t, mem.compare_ptrs(&display.frame, &retained_frame, size_of(scene.Frame)), 0);
			testing.expect_value(t, v.live.observation.pending_bytes, u64(0));
			if owner.stopped_status != .Ok || owner.tick > native_tick || destruction.session_has_outstanding_requests(&owner.session)
			{
				testing.expect_value(t, v.live.state, scenarios.Session_State.Failed);
				testing.expect_value(t, destruction_showcase_clear(v), scene.Status.Invalid_Data);
				testing.expect_value(t, destruction_showcase_pick(v, physics.ray({0, 14, -18}, {0, 0, 1}, 60),
					v.panes[0].camera), scene.Status.Invalid_Data);
			}
			else
			{
				testing.expect_value(t, v.live.state, scenarios.Session_State.Paused);
				v.budget = scene.DEFAULT_BUDGET;
				testing.expect_value(t, destruction_showcase_clear(v), scene.Status.Ok);
				testing.expect_value(t, destruction_showcase_pick(v, physics.ray({0, 14, -18}, {0, 0, 1}, 60),
					v.panes[0].camera), scene.Status.Ok);
			}
			return;
		}
		if !testing.expect_value(t, status, scene.Status.Ok)
		{
			return;
		}
		if owner.projectiles[0].state != .Flight
		{
			break;
		}
	}
	testing.expect_value(t, status, scene.Status.Budget_Exceeded);
}

connectivity_test_failed_launch_and_reset :: proc(t: ^testing.T, v: ^Viewer, ray: physics.Ray)
{
	s: ^scenarios.Session = v.live;
	if !testing.expect_value(t, s.state, scenarios.Session_State.Failed)
	{
		return;
	}
	owner: ^connectivity.Case = s.owner.(^connectivity.Case);
	shot_count: int = owner.launch_count;
	tick: int = s.tick;
	native_tick: u64 = owner.tick;
	projectiles: [connectivity.PROJECTILE_COUNT]connectivity.Projectile = owner.projectiles;
	retained: Pane = v.panes[0];
	cursor: scene.Cursor = v.cursor;
	frame: scene.Frame = s.observation.packet.frame;
	v.budget = viewer_content_bytes(v);
	testing.expect_value(t, destruction_showcase_pick(v, ray, v.panes[0].camera), scene.Status.Invalid_Data);
	testing.expect_value(t, destruction_showcase_clear(v), scene.Status.Invalid_Data);
	testing.expect_value(t, s.state, scenarios.Session_State.Failed);
	testing.expect_value(t, owner.launch_count, shot_count);
	testing.expect_value(t, owner.projectiles, projectiles);
	testing.expect_value(t, s.tick, tick);
	testing.expect_value(t, owner.tick, native_tick);
	testing.expect_value(t, v.cursor, cursor);
	testing.expect_value(t, mem.compare_ptrs(&v.panes[0], &retained, size_of(Pane)), 0);
	testing.expect_value(t, mem.compare_ptrs(&s.observation.packet.frame, &frame, size_of(scene.Frame)), 0);

	recipe: scenarios.Recipe = s.recipe;
	v.budget = scene.DEFAULT_BUDGET;
	_, status := admit_live(v, recipe, .Reset);
	if !testing.expect_value(t, status, scene.Status.Ok) || !testing.expect(t, v.live == nil && v.admitting_live != nil)
	{
		return;
	}
	s = v.admitting_live;
	showcase_test_headless_pane(t, v, s, .Connectivity);
	v.panes[0].policy = showcase_policy(.Connectivity);
	v.panes[0].camera = {distance=8, yaw=-f32(math.PI/2)};
	v.cursor = {count=scenarios.session_frame_count(s), playback=.Paused};
	owner = s.owner.(^connectivity.Case);
	if !testing.expect_value(t, destruction_showcase_pick(v, ray, v.panes[0].camera), scene.Status.Ok)
	{
		return;
	}
	testing.expect_value(t, s.state, scenarios.Session_State.Paused);
	testing.expect_value(t, s.tick, 0);
	testing.expect_value(t, owner.launch_count, 1);
	testing.expect_value(t, owner.projectiles[0].state, connectivity.Shot_State.Flight);
	connectivity_test_visible_projectile(t, s, owner, 0);
}
