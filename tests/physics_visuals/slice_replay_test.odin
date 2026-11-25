package physics_visuals

import "core:mem"
import "core:fmt"
import "core:os"
import "core:testing"
import "core:time"
import slice_lab "entasis_examples:showcases/destruction_slice"
import physics "entasis:physics"
import replay "entasis_tools:physics/replay"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Slice_Replay_Checkpoint :: struct
{
	index, count, cuts: int,
	tick: u64,
	ids: []u32,
	poses: []scene.Pose,
	states: []scene.State,
}

visual_slice_checkpoint :: proc (checkpoint: ^Slice_Replay_Checkpoint, frame: ^scene.Frame, index, cuts: int)
{
	checkpoint.index, checkpoint.count, checkpoint.cuts, checkpoint.tick = index, len(frame.ids), cuts, frame.tick;
	checkpoint.ids = make([]u32, len(frame.ids));
	checkpoint.poses = make([]scene.Pose, len(frame.ids));
	checkpoint.states = make([]scene.State, len(frame.ids));
	for id, item in frame.ids
	{
		checkpoint.ids[item], checkpoint.poses[item], checkpoint.states[item] = id, frame.poses[item], frame.states[item];
	}
}

visual_slice_replay_geometry :: proc (t: ^testing.T, actual, expected: ^scene.Scene_Packet)
{
	if !testing.expect_value(t, len(actual.geometries), len(expected.geometries))
	{
		return;
	}
	for geometry, index in actual.geometries
	{
		original: scene.Geometry = expected.geometries[index];
		testing.expect_value(t, geometry.kind, original.kind);
		testing.expect_value(t, geometry.size, original.size);
		testing.expect_value(t, geometry.minimum, original.minimum);
		testing.expect_value(t, geometry.maximum, original.maximum);
		if !testing.expect_value(t, len(geometry.vertices), len(original.vertices)) ||
			!testing.expect_value(t, len(geometry.indices), len(original.indices)) ||
			!testing.expect_value(t, len(geometry.children), len(original.children))
		{
			return;
		}
		for vertex, item in geometry.vertices
		{
			testing.expect_value(t, transmute([3]u32)vertex, transmute([3]u32)original.vertices[item]);
		}
		for vertex_index, item in geometry.indices
		{
			testing.expect_value(t, vertex_index, original.indices[item]);
		}
		for child, item in geometry.children
		{
			testing.expect_value(t, child, original.children[item]);
		}
	}
}

visual_slice_scripted_replay_case :: proc (t: ^testing.T, scenario: scenarios.Scenario)
{
	catalog: [scenarios.Scenario]scenarios.Descriptor = scenarios.CATALOG;
	tracker: mem.Tracking_Allocator;
	mem.tracking_allocator_init(&tracker, context.allocator);
	defer mem.tracking_allocator_destroy(&tracker);
	context.allocator = mem.tracking_allocator(&tracker);
	{
		temporary: string;
		error: os.Error;
		temporary, error = os.temp_directory(context.allocator);
		if !testing.expect(t, error == nil)
		{
			return;
		}
		defer delete(temporary);
		path: string = fmt.aprintf("%s/entasis-slice-%d.replay", temporary, time.tick_now());
		partial: string = fmt.aprintf("%s.partial", path);
		defer delete(path);
		defer delete(partial);
		defer os.remove(path);
		defer os.remove(partial);
		recipe: scenarios.Recipe;
		status: scene.Status;
		recipe, status = scenarios.recipe_admit(scenario, nil, frames=540);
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
		testing.expect_value(t, session.extent, 0);
		count: int = scenarios.session_frame_count(&session);
		testing.expect_value(t, count, 540);
		owner: ^slice_lab.Case;
		#partial switch value in session.owner
		{
		case ^slice_lab.Case: owner = value;
		}
		if !testing.expect(t, owner != nil)
		{
			return;
		}
		expected: scene.Scene_Packet;
		defer scene.packet_destroy(&expected);
		writer: replay.Writer;
		defer replay.writer_close(&writer);
		if !testing.expect_value(t, replay.writer_open(&writer, path,
			{scenario=catalog[scenario].id, source="test", axis=.Physics, timestep=session.timestep}, .LZ4), scene.Status.Ok) ||
			!testing.expect_value(t, replay.writer_frame(&writer, &session.observation.packet), scene.Status.Ok)
		{
			return;
		}
		checkpoints: [4]Slice_Replay_Checkpoint;
		defer
		{
			for &checkpoint in checkpoints
			{
				delete(checkpoint.ids);
				delete(checkpoint.poses);
				delete(checkpoint.states);
			}
		}
		visual_slice_checkpoint(&checkpoints[0], &session.observation.packet.frame, 0, 0);
		recuts: int;
		for index: int = 1; index < count; index += 1
		{
			previous_cuts: int = owner.cut_count;
			if !testing.expect_value(t, scenarios.session_step(&session), scene.Status.Ok) ||
				!testing.expect_value(t, replay.writer_frame(&writer, &session.observation.packet), scene.Status.Ok)
			{
				return;
			}
			testing.expect_value(t, session.observation.packet.frame.input.mode, scene.Input_Mode.Scripted);
			if owner.cut_count != previous_cuts
			{
				testing.expect_value(t, owner.cut_count, previous_cuts+1);
				visual_slice_surfaces(t, owner, &session.observation.packet);
				if previous_cuts == 0
				{
					visual_slice_checkpoint(&checkpoints[1], &session.observation.packet.frame, index, owner.cut_count);
				}
				if slice_lab.case_node(owner, owner.latest_cut_parent).depth > 0
				{
					if recuts == 0
					{
						visual_slice_checkpoint(&checkpoints[2], &session.observation.packet.frame, index, owner.cut_count);
					}
					recuts += 1;
				}
			}
		}
		testing.expect_value(t, owner.scripted_ordinal, 6);
		testing.expect_value(t, session.tick, count-1);
		testing.expect_value(t, session.extent, 0);
		testing.expect_value(t, session.state, scenarios.Session_State.Paused);
		testing.expect_value(t, session.observation.packet.frame.phase, scene.Phase.Active);
		testing.expect(t, owner.cut_count >= slice_lab.ROOT_COUNT);
		if !testing.expect(t, recuts > 0)
		{
			return;
		}
		testing.expect_value(t, len(session.observation.packet.frame.ids), slice_lab.ROOT_COUNT+owner.cut_count+1);
		testing.expect_value(t, slice_lab.case_check(owner), physics.Status.Ok);
		visual_slice_checkpoint(&checkpoints[3], &session.observation.packet.frame, count-1, owner.cut_count);
		if !testing.expect_value(t, replay.writer_finish(&writer, .Prefix), scene.Status.Ok)
		{
			return;
		}
		// the replay must work after every native world, job and cooking owner is gone
		expected = session.observation.packet;
		session.observation.packet = {};
		scenarios.session_destroy(&session);
		testing.expect_value(t, session.step_timing.availability, scene.Availability.Unavailable);
		reader: replay.Reader;
		defer replay.reader_close(&reader);
		if !testing.expect_value(t, replay.reader_open(&reader, path), scene.Status.Ok)
		{
			return;
		}
		testing.expect_value(t, len(reader.index), count);
		testing.expect_value(t, reader.metadata.scenario, catalog[scenario].id);
		testing.expect_value(t, reader.metadata.completion, scene.Completion.Prefix);
		for slot in ([7]int{3, 0, 2, 1, 3, 2, 0})
		{
			checkpoint: ^Slice_Replay_Checkpoint = &checkpoints[slot];
			if !testing.expect_value(t, replay.reader_seek(&reader, checkpoint.index), scene.Status.Ok) ||
				!testing.expect_value(t, len(reader.packet.frame.ids), checkpoint.count)
			{
				return;
			}
			testing.expect_value(t, reader.packet.frame.tick, checkpoint.tick);
			for id, index in reader.packet.frame.ids
			{
				testing.expect_value(t, id, checkpoint.ids[index]);
				testing.expect_value(t, reader.packet.frame.poses[index], checkpoint.poses[index]);
				testing.expect_value(t, reader.packet.frame.states[index], checkpoint.states[index]);
				testing.expect_value(t, reader.packet.entities[id], expected.entities[id]);
			}
			visual_expect_frame_metrics(t, &reader.packet.frame,
				{{.Operation_Index, f64(checkpoint.cuts)}, {.Destruction_Pieces, f64(checkpoint.count-1)}});
			visual_slice_replay_geometry(t, &reader.packet, &expected);
			testing.expect_value(t, scene.frame_admit(&reader.packet.frame, reader.packet.entities[:], reader.packet.geometries[:]), scene.Status.Ok);
		}
	}
	testing.expect_value(t, tracker.current_memory_allocated, i64(0));
	testing.expect_value(t, len(tracker.bad_free_array), 0);
}

@(test)
visual_slice_scripted_replay_preserves_fracture_surfaces_on_backward_seek :: proc (t: ^testing.T)
{
	visual_slice_scripted_replay_case(t, .Destruction_Slice);
	visual_slice_scripted_replay_case(t, .Destruction_Slice_Fruits_Mesh);
	visual_slice_scripted_replay_case(t, .Destruction_Slice_Fruits_Convex_Compound);
}
