package physics_visuals

import "core:fmt"
import "core:os"
import "core:slice"
import "core:testing"
import "core:time"
import physics "entasis:physics"
import moving_front "entasis_examples:showcases/destruction_moving_front"
import blast_cover "entasis_examples:showcases/destruction_blast_cover"
import connectivity "entasis_examples:showcases/destruction_connectivity"
import bridge_art "entasis_examples:showcases/destruction_connectivity/presentation"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import observation "entasis_tools:physics/observation"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Visual_Fracture_Checkpoint :: struct
{
	tick: u64,
	cycle: u32,
	phase: scene.Phase,
	input: scene.Input,
	ids: []u32,
	poses: []scene.Pose,
	states: []scene.State,
	overlays: []scene.Overlay,
	metrics: []scene.Metric,
}

Visual_Fracture_Moment :: enum
{
	Initial, First_Chip, Consequence, Aftermath, Blocked_Launch, Blocked_Contact, Recut, Open_Launch, Secondary, Settled,
}

visual_fracture_checkpoint :: proc(packet: ^scene.Scene_Packet) -> Visual_Fracture_Checkpoint
{
	source: ^scene.Frame = &packet.frame;
	copy: Visual_Fracture_Checkpoint = {
		tick=source.tick, cycle=source.cycle, phase=source.phase, input=source.input,
		ids=slice.clone(source.ids[:]), poses=slice.clone(source.poses[:]), states=slice.clone(source.states[:]),
		overlays=slice.clone(source.overlays[:]), metrics=slice.clone(source.metrics[:]),
	};
	return copy;
}

visual_showcase_outcome :: proc(s: ^scenarios.Session) -> (int, scene.Availability)
{
	#partial switch owner in s.owner
	{
	case ^connectivity.Case:
		return owner.runtime_cut_count, .Available if owner.released == .Released else .Unavailable;
	case ^blast_cover.Case:
		return int(owner.topology_revision), visual_blast_load_displacement(owner);
	case ^moving_front.Case:
		visible: scene.Availability = .Unavailable;
		if owner.support_release_count > 0 &&
			moving_front.case_deck_drop(owner) >= moving_front.MINIMUM_DECK_DROP
		{
			visible = .Available;
		}
		return int(owner.topology_revision), visible;
	case ^precision_breach.Case:
		return int(owner.topology_revision), .Available if owner.probe_pass_tick > 0 else .Unavailable;
	}
	return 0, .Unavailable;
}

@(test)
visual_destruction_showcase_runtime_fracture_replay_preserves_surfaces :: proc(t: ^testing.T)
{
	temporary, error := os.temp_directory(context.allocator);
	if !testing.expect(t, error == nil)
	{
		return;
	}
	defer delete(temporary);
	ids: []scenarios.Scenario = {.Destruction_Blast_Cover, .Destruction_Moving_Front, .Destruction_Precision_Breach,
		.Destruction_Connectivity};
	for id in ids
	{
		visual_showcase_scripted_replay(t, temporary, id);
	}
}

visual_showcase_scripted_replay :: proc(t: ^testing.T, temporary: string, id: scenarios.Scenario)
{
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	path: string = fmt.aprintf("%s/entasis-showcase-fracture-%d-%v.epr", temporary, time.tick_now(), id);
	partial: string = fmt.aprintf("%s.partial", path);
	defer delete(path);
	defer delete(partial);
	defer os.remove(path);
	defer os.remove(partial);
	recipe, status := scenarios.recipe_admit(id, nil, input=.Scripted);
	session: scenarios.Session;
	defer scenarios.session_destroy(&session);
	if !testing.expect_value(t, status, scene.Status.Ok) ||
		!testing.expect_value(t, scenarios.session_create(&session, recipe, scene.DEFAULT_BUDGET, .Append_Only), scene.Status.Ok)
	{
		return;
	}
	writer: replay.Writer;
	defer replay.writer_close(&writer);
	if !testing.expect_value(t, replay.writer_open(&writer, path,
		{scenario=catalog[id].id, source="test", axis=.Physics, timestep=session.timestep}, .LZ4), scene.Status.Ok)
	{
		return;
	}
	indices: [Visual_Fracture_Moment]int = {
		.Initial=0, .First_Chip=-1, .Consequence=-1, .Aftermath=899,
		.Blocked_Launch=-1, .Blocked_Contact=-1, .Recut=-1, .Open_Launch=-1, .Secondary=-1, .Settled=-1,
	};
	checkpoints: [Visual_Fracture_Moment]Visual_Fracture_Checkpoint;
	defer
	{
		for &checkpoint in checkpoints
		{
			delete(checkpoint.ids);
			delete(checkpoint.poses);
			delete(checkpoint.states);
			delete(checkpoint.overlays);
			delete(checkpoint.metrics);
		}
	}
	packet: ^scene.Scene_Packet = &session.observation.packet;
	intact_materials: []observation.Fracture_Material = slice.clone(session.observation.fracture_materials[:]);
	defer delete(intact_materials);
	previous_secondary: int;
	for index in 0..<900
	{
		if index > 0 && !testing.expect_value(t, scenarios.session_step(&session, {mode=.Scripted}), scene.Status.Ok)
		{
			return;
		}
		revision, outcome := visual_showcase_outcome(&session);
		if indices[.First_Chip] < 0 && revision > 0
		{
			indices[.First_Chip] = index;
		}
		if indices[.Consequence] < 0 && outcome == .Available
		{
			indices[.Consequence] = index;
			if owner, front := session.owner.(^moving_front.Case); front
			{
				fmt.printfln("Moving Front observed deck descent %.3f m at frame %d", moving_front.case_deck_drop(owner), index);
			}
		}
		if owner, breach := session.owner.(^precision_breach.Case); breach && owner.probe_launch_count > 0
		{
			visual_breach_replay_moments(t, owner, packet, index, &indices);
		}
		if owner, bridge := session.owner.(^connectivity.Case); bridge
		{
			if owner.released == .Released && owner.secondary_cut_count > previous_secondary && indices[.Secondary] < 0
			{
				indices[.Secondary] = index;
			}
			previous_secondary = owner.secondary_cut_count;
			if visual_bridge_replay_moments(t, &session, owner, index, &indices) != .Ok
			{
				return;
			}
		}
		for at, slot in indices
		{
			if at == index
			{
				checkpoints[slot] = visual_fracture_checkpoint(packet);
				if id != .Destruction_Connectivity && (slot == .Initial || slot == .First_Chip || slot == .Consequence || slot == .Recut)
				{
					visual_compare_showcase_hulls(t, &session, slot, intact_materials);
				}
			}
		}
		if id == .Destruction_Blast_Cover && index == indices[.First_Chip]
		{
			owner: ^blast_cover.Case = session.owner.(^blast_cover.Case);
			exposed, sheltered := owner.last_exposure[1], owner.last_exposure[2];
			testing.expectf(t, sheltered < exposed, "first fracture exposure: exposed target %f, sheltered target %f", exposed, sheltered);
			visual_expect_frame_metrics(t, &packet.frame, {{.Blast_Target_A_Exposure, f64(exposed)}, {.Blast_Target_B_Exposure, f64(sheltered)}});
		}
		if !testing.expect_value(t, replay.writer_frame(&writer, packet), scene.Status.Ok)
		{
			fmt.printfln("%v writer rejected observation %d", id, index);
			return;
		}
	}
	if owner, front := session.owner.(^moving_front.Case); front
	{
		drop: f32 = moving_front.case_deck_drop(owner);
		fmt.printfln("Moving Front settled deck descent %.3f m at frame 899", drop);
		testing.expect(t, drop >= moving_front.MINIMUM_DECK_DROP);

	}
	first: int = indices[.First_Chip];
	consequence: int = indices[.Consequence];
	if id == .Destruction_Connectivity
	{
		fmt.printfln("Bridge observations intact=%d supported fracture=%d bearing release=%d secondary fracture=%d settled=%d cleared=%d",
			indices[.Initial], first, consequence, indices[.Secondary], indices[.Settled], indices[.Aftermath]);
	}
	else
	{
		fmt.printfln("%v observations intact=%d fracture=%d consequence=%d aftermath=%d", id, indices[.Initial],
			first, consequence, indices[.Aftermath]);
	}
	if !testing.expect(t, first > 0 && (id == .Destruction_Connectivity || f32(first)*session.timestep <= 3)) ||
		!testing.expect(t, consequence >= first && (id == .Destruction_Connectivity || f32(consequence)*session.timestep <= 10)) ||
		!testing.expect_value(t, replay.writer_finish(&writer, .Completed), scene.Status.Ok)
	{
		return;
	}
	reader: replay.Reader;
	defer replay.reader_close(&reader);
	if !testing.expect_value(t, replay.reader_open(&reader, path), scene.Status.Ok)
	{
		return;
	}
	moments: []Visual_Fracture_Moment = {.Consequence, .Initial, .First_Chip, .Aftermath, .First_Chip, .Consequence};
	if id == .Destruction_Connectivity
	{
		if !testing.expect(t, first < consequence && consequence <= indices[.Secondary] &&
			indices[.Secondary] < indices[.Settled] && indices[.Settled] < indices[.Aftermath])
		{
			return;
		}
		moments = {.Initial, .First_Chip, .Consequence, .Secondary, .Settled, .Aftermath,
			.Settled, .Secondary, .Consequence, .First_Chip, .Initial};
	}
	if id == .Destruction_Precision_Breach
	{
		if !testing.expect(t, 0 < indices[.Blocked_Launch] && indices[.Blocked_Launch] < indices[.Blocked_Contact] &&
			indices[.Blocked_Contact] < first && first < indices[.Recut] &&
			indices[.Recut] < indices[.Open_Launch] && indices[.Open_Launch] < consequence)
		{
			return;
		}
		fmt.printfln("Breach probe and recut observations blocked_launch=%d contact=%d recut=%d open_launch=%d passage=%d",
			indices[.Blocked_Launch], indices[.Blocked_Contact], indices[.Recut], indices[.Open_Launch], consequence);
		moments = {.Initial, .Blocked_Launch, .Blocked_Contact, .First_Chip, .Recut, .Open_Launch, .Consequence,
			.Aftermath, .Consequence, .Open_Launch, .Recut, .First_Chip, .Blocked_Contact, .Blocked_Launch, .Initial};
	}
	for moment in moments
	{
		if !testing.expect_value(t, replay.reader_seek(&reader, indices[moment]), scene.Status.Ok)
		{
			return;
		}
		visual_compare_fracture_frame(t, &reader.packet, packet, &checkpoints[moment]);
	}
}

visual_bridge_replay_moments :: proc(t: ^testing.T, session: ^scenarios.Session, owner: ^connectivity.Case,
	index: int, indices: ^[Visual_Fracture_Moment]int) -> scene.Status
{
	packet: ^scene.Scene_Packet = &session.observation.packet;
	frame: ^scene.Frame = &packet.frame;
	events: int = owner.cut_event_count if frame.tick-owner.cut_tick < bridge_art.CUT_OVERLAY_TICKS else 0;
	seen: int;
	for overlay in frame.overlays
	{
		if overlay.kind != .Contact_Impulse || overlay.entity_a != scene.NO_ENTITY || overlay.entity_b != scene.NO_ENTITY
		{
			continue;
		}
		if !testing.expect(t, seen < events)
		{
			return .Invalid_Data;
		}
		event := owner.cut_events[seen];
		start: scene.Vec3 = observation.copy_vector(event.point);
		testing.expect_value(t, overlay.a, start);
		testing.expect_value(t, overlay.b, start+observation.copy_vector(event.normal)*event.impulse);
		testing.expect_value(t, overlay.value, event.impulse);
		seen += 1;
	}
	testing.expect_value(t, seen, events);
	if events > 0
	{
		visual_expect_frame_metrics(t, frame, {{.Impact_Tick, f64(owner.cut_tick)}});
	}
	if index == indices[.First_Chip] || index == indices[.Secondary]
	{
		testing.expect(t, events > 0 && owner.cut_tick == frame.tick);
		if index == indices[.First_Chip]
		{
			testing.expect(t, owner.released == .Attached && owner.supported_payload_members > 0);
		}
		for member in owner.cut_members[:owner.cut_member_count]
		{
			surface: Bridge_Test_Surface = connectivity_test_surface(t, session, owner, member);
			testing.expect(t, surface.cap_count >= 3);
		}
	}
	if index == indices[.Aftermath]-1
	{
		sleeping: int;
		for id, row in frame.ids
		{
			entity: scene.Entity = packet.entities[id];
			if entity.group == u32(bridge_art.Bridge_Art_Group.Masonry) && .Sleeping in frame.states[row] && .Static not_in frame.states[row]
			{
				sleeping += 1;
			}
		}
		if !testing.expect(t, sleeping > 0)
		{
			return .Invalid_Data;
		}
		indices[.Settled] = index;
	}
	if index == indices[.Aftermath]
	{
		before: int = len(frame.ids);
		status: scene.Status = scenarios.session_showcase_clear_rubble(session, max(u64), nil);
		if !testing.expect_value(t, status, scene.Status.Ok) || !testing.expect(t, owner.clear.count > 0)
		{
			return .Invalid_Data;
		}
		testing.expect_value(t, len(frame.ids), before-owner.clear.count);
	}
	return .Ok;
}

visual_breach_replay_moments :: proc(t: ^testing.T, c: ^precision_breach.Case, packet: ^scene.Scene_Packet,
	index: int, indices: ^[Visual_Fracture_Moment]int)
{
	if (c.probe_launch_count == 1 && indices[.Blocked_Contact] >= 0 && indices[.Recut] >= 0) ||
		(c.probe_launch_count == 2 && indices[.Open_Launch] >= 0 && indices[.Consequence] != index)
	{
		return;
	}
	probe, status := physics.body_get(&c.world, c.probe_body);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	moment: Visual_Fracture_Moment;
	if c.probe_launch_count == 1 && indices[.Blocked_Launch] < 0
	{
		moment = .Blocked_Launch;
	}
	else if c.probe_launch_count == 1 && indices[.Blocked_Contact] < 0 && c.operation_count == 0 &&
		probe.pose.position.z > precision_breach.PROBE_ORIGIN.z+1 && probe.velocity.linear.z <= 0
	{
		testing.expect(t, probe.pose.position.z <= -precision_breach.PROBE_REAR_PLANE);
		moment = .Blocked_Contact;
	}
	else if c.probe_launch_count == 1 && indices[.Recut] < 0 && c.operation_count >= 2
	{
		moment = .Recut;
	}
	else if c.probe_launch_count == 2 && indices[.Open_Launch] < 0
	{
		moment = .Open_Launch;
	}
	else if c.probe_launch_count == 2 && indices[.Consequence] == index
	{
		testing.expect(t, probe.pose.position.z-precision_breach.PROBE_RADIUS >= precision_breach.PROBE_REAR_PLANE);
		moment = .Consequence;
	}
	else
	{
		return;
	}
	indices[moment] = index;
	probes: int;
	for id, slot in packet.frame.ids
	{
		entity: scene.Entity = packet.entities[id];
		if entity.kind == .Body && entity.source_handle == c.probe_body.value
		{
			probes += 1;
			testing.expect_value(t, packet.geometries[entity.geometry].kind, scene.Geometry_Kind.Sphere);
			testing.expect_value(t, packet.frame.poses[slot], observation.copy_pose(probe.pose));
		}
	}
	testing.expect_value(t, probes, 1);
}

visual_compare_fracture_frame :: proc(t: ^testing.T, actual, authored: ^scene.Scene_Packet,
	expected: ^Visual_Fracture_Checkpoint)
{
	testing.expect_value(t, actual.frame.tick, expected.tick);
	testing.expect_value(t, actual.frame.cycle, expected.cycle);
	testing.expect_value(t, actual.frame.phase, expected.phase);
	testing.expect_value(t, actual.frame.input, expected.input);
	testing.expect(t, slice.equal(actual.frame.states[:], expected.states));
	testing.expect(t, slice.equal(actual.frame.overlays[:], expected.overlays));
	if !testing.expect_value(t, len(actual.frame.ids), len(expected.ids)) ||
		!testing.expect_value(t, len(actual.frame.metrics), len(expected.metrics))
	{
		return;
	}
	for id, i in actual.frame.ids
	{
		testing.expect_value(t, id, expected.ids[i]);
		testing.expect_value(t, actual.frame.poses[i], expected.poses[i]);
		entity: scene.Entity = actual.entities[id];
		testing.expect_value(t, entity, authored.entities[id]);
		visual_compare_fracture_geometry(t, actual.geometries[:], authored.geometries[:], entity.geometry);
	}
	for metric, i in actual.frame.metrics
	{
		testing.expect_value(t, metric, expected.metrics[i]);
	}
}

visual_compare_fracture_geometry :: proc(t: ^testing.T, actual, expected: []scene.Geometry, id: u32)
{
	a, b: ^scene.Geometry = &actual[id], &expected[id];
	testing.expect_value(t, a.kind, b.kind);
	testing.expect_value(t, a.size, b.size);
	testing.expect_value(t, a.minimum, b.minimum);
	testing.expect_value(t, a.maximum, b.maximum);
	if !testing.expect(t, slice.equal(a.vertices, b.vertices)) ||
		!testing.expect(t, slice.equal(a.indices, b.indices)) ||
		!testing.expect_value(t, len(a.children), len(b.children))
	{
		return;
	}
	for child, i in a.children
	{
		testing.expect_value(t, child, b.children[i]);
		visual_compare_fracture_geometry(t, actual, expected, child.geometry);
	}
}

visual_expect_frame_metrics :: proc(t: ^testing.T, frame: ^scene.Frame, expected: []scene.Metric)
{
	for metric in expected
	{
		matches: int;
		for actual in frame.metrics
		{
			if actual.kind == metric.kind
			{
				testing.expect_value(t, actual.value, metric.value);
				matches += 1;
			}
		}
		testing.expect_value(t, matches, 1);
	}
}
