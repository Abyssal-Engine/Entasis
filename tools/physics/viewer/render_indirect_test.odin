#+test
package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:testing"
import scene "entasis_tools:physics/scene"

@(test)
renderer_indirect_ranges_preserve_geometry_and_styles :: proc(t: ^testing.T)
{
	geometries: [3]scene.Geometry = {{kind=.Box}, {kind=.Triangles}, {kind=.Box}};
	packet: scene.Scene_Packet;
	append(&packet.geometries, ..geometries[:]);
	defer delete(packet.geometries);
	batches: [3 * rendering.STYLE_COUNT]rendering.Batch;
	batches[0].count = 2;
	batches[rendering.STYLE_COUNT + 3].count = 1;
	batches[2 * rendering.STYLE_COUNT].count = 3;
	ranges: [3]rendering.Renderer_Indirect_Range = {{0, 36}, {36, 18}, {54, 36}};
	inputs: [6]rendering.Renderer_Indirect_Input;
	commands: [3]rendering.Renderer_Indirect_Command;
	changes: [len(geometries)]rendering.Renderer_Resource_Change;
	r: rendering.Renderer = {geometry_count=3, batches=batches[:], resource_changes=changes[:], mode=.Indirect,
		indirect={ranges=ranges[:], inputs=inputs[:], commands=commands[:]}};
	defer
	{
		for batch in batches
		{
			delete(batch.transforms);
		}
	}
	grown, status := rendering.renderer_style_buffers_admit(&r, len(packet.geometries), scene.DEFAULT_BUDGET);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, grown, scene.Availability.Available);
	testing.expect_value(t, rendering.renderer_indirect_ranges(&r, &packet), scene.Status.Ok);
	testing.expect_value(t, r.indirect.groups[0], rendering.Renderer_Indirect_Range{0, 2});
	testing.expect_value(t, r.indirect.groups[3 * 4 + 2], rendering.Renderer_Indirect_Range{2, 1});
	testing.expect_value(t, commands[0], rendering.Renderer_Indirect_Command{36, 0, 0, 0});
	testing.expect_value(t, commands[1], rendering.Renderer_Indirect_Command{36, 0, 54, 2});
	testing.expect_value(t, commands[2], rendering.Renderer_Indirect_Command{18, 0, 36, 5});
	testing.expect_value(t, batches[rendering.STYLE_COUNT + 3].indirect_command, 2);
	testing.expect_value(t, batches[2 * rendering.STYLE_COUNT].indirect_offset, 2);
	r.indirect.inputs = inputs[:5];
	testing.expect_value(t, rendering.renderer_indirect_ranges(&r, &packet), scene.Status.Budget_Exceeded);
	r.indirect.inputs = inputs[:];
	r.indirect.commands = commands[:2];
	testing.expect_value(t, rendering.renderer_indirect_ranges(&r, &packet), scene.Status.Budget_Exceeded);
	// a rejected reservation must precede all GPU calls and keep prepared owners
	r.bytes = 100;
	r.indirect.capabilities = {storage_bytes=1 << 27, groups_x=65535};
	r.indirect.frames[0] = {input=41, output=42, commands=43, instance_capacity=4, command_capacity=4};
	testing.expect_value(t, rendering.renderer_indirect_frame_admit(&r, 128, 32, 100), scene.Status.Budget_Exceeded);
	testing.expect_value(t, r.indirect.frames[0].input, u32(41));
	testing.expect_value(t, r.bytes, u64(100));
	testing.expect_value(t, size_of(rendering.Renderer_Indirect_Input), 112);
	testing.expect_value(t, size_of(rendering.Renderer_Indirect_Instance), 80);
	testing.expect_value(t, size_of(rendering.Renderer_Indirect_Command), 16);
}

@(test)
renderer_indirect_capabilities_and_selector_reject_incomplete_paths :: proc(t: ^testing.T)
{
	c: rendering.Renderer_Capabilities = {major=3, minor=3, storage_bytes=1 << 27, storage_bindings=8, compute_storage_blocks=8, invocations=1024, groups_x=65535, group_size_x=1024, attributes=16};
	testing.expect_value(t, rendering.renderer_capability_contract(c), scene.Availability.Unavailable);
	c.extensions = {0, 1, 2, 3, 4, 5, 6, 7};
	testing.expect_value(t, rendering.renderer_capability_contract(c), scene.Availability.Available);
	for missing: int = 0; missing < 8; missing += 1
	{
		incomplete: rendering.Renderer_Capabilities = c;
		incomplete.extensions -= {missing};
		testing.expect_value(t, rendering.renderer_capability_contract(incomplete), scene.Availability.Unavailable);
	}
	c.extensions = {};
	c.major, c.minor = 4, 3;
	testing.expect_value(t, rendering.renderer_capability_contract(c), scene.Availability.Available);
	c.storage_bindings = 2;
	testing.expect_value(t, rendering.renderer_capability_contract(c), scene.Availability.Unavailable);
	options: Options;
	status: scene.Status;
	options, status = parse_options(nil);
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, options.renderer, rendering.Renderer_Mode.Instanced);
	options, status = parse_options([]string{"--renderer=indirect"});
	testing.expect_value(t, status, scene.Status.Ok);
	testing.expect_value(t, options.renderer, rendering.Renderer_Mode.Indirect);
	invalid: [4][]string = {{"--renderer=auto"}, {"--renderer="}, {"--renderer"}, {"--renderer=instanced", "--renderer=indirect"}};
	for arguments in invalid
	{
		_, status = parse_options(arguments);
		testing.expect_value(t, status, scene.Status.Invalid_Data);
	}
}

renderer_indirect_test_wait :: proc "c" (sync: rawptr, flags: u32, timeout: u64) -> u32
{
	return u32(uintptr(sync));
}

renderer_indirect_test_delete_sync :: proc "c" (sync: rawptr)
{
}

renderer_indirect_test_fence :: proc "c" (condition, flags: u32) -> rawptr
{
	return rawptr(uintptr(0x911A));
}

renderer_indirect_test_draw_error :: proc "c" () -> u32
{
	return 0x0502;
}

renderer_indirect_test_no_error :: proc "c" () -> u32
{
	return 0;
}

@(test)
renderer_indirect_ring_preserves_busy_slots_and_reports_fence_failure :: proc(t: ^testing.T)
{
	r: rendering.Renderer = {indirect={api={wait=renderer_indirect_test_wait, delete_sync=renderer_indirect_test_delete_sync,
		fence=renderer_indirect_test_fence, get_error=renderer_indirect_test_draw_error}}};
	d: ^rendering.Renderer_Indirect = &r.indirect;
	for &frame in d.frames
	{
		frame.fence = rawptr(uintptr(0x911B));
	}
	testing.expect_value(t, rendering.renderer_indirect_acquire(d), scene.Status.Ok);
	testing.expect_value(t, d.phase, rendering.Renderer_Indirect_Phase.Pending);
	testing.expect_value(t, d.pending_frames, u64(1));
	for frame in d.frames
	{
		testing.expect_value(t, frame.fence, rawptr(uintptr(0x911B)));
	}
	d.frames[1].fence = rawptr(uintptr(0x911A));
	testing.expect_value(t, rendering.renderer_indirect_acquire(d), scene.Status.Ok);
	testing.expect_value(t, d.current, 1);
	testing.expect_value(t, d.frames[1].fence, rawptr(nil));
	testing.expect_value(t, d.frames[0].fence, rawptr(uintptr(0x911B)));
	d.frames[2].fence = rawptr(uintptr(0x911D));
	testing.expect_value(t, rendering.renderer_indirect_acquire(d), scene.Status.Unsupported);
	testing.expect_value(t, d.errors, u64(1));
	testing.expect_value(t, d.frames[2].fence, rawptr(uintptr(0x911D)));

	d.frames[2].fence = rawptr(uintptr(0x911A));
	testing.expect_value(t, rendering.renderer_indirect_acquire(d), scene.Status.Ok);
	testing.expect_value(t, rendering.renderer_indirect_draw_end(&r), scene.Status.Unsupported);
	testing.expect_value(t, d.errors, u64(2));
	testing.expect_value(t, d.frames[2].fence, rawptr(uintptr(0x911A)));

	d.api.get_error = renderer_indirect_test_no_error;
	testing.expect_value(t, rendering.renderer_indirect_acquire(d), scene.Status.Ok);
	testing.expect_value(t, d.current, 1);
	testing.expect_value(t, rendering.renderer_indirect_draw_end(&r), scene.Status.Ok);
	testing.expect_value(t, d.errors, u64(2));
	testing.expect_value(t, d.frames[1].fence, rawptr(uintptr(0x911A)));
}
