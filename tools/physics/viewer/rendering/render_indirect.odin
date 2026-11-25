package rendering

import "base:runtime"
import "core:fmt"
import "core:math"
import scene "entasis_tools:physics/scene"

INDIRECT_RING_COUNT :: 3;
INDIRECT_GROUP_COUNT :: STYLE_COUNT * 4;
Renderer_Indirect_Phase :: enum
{
	Count, Fill, Ready, Pending,
}
Renderer_Indirect_Vertex :: struct
{
	position, normal: [3]f32,
	color: [4]u8,
}
Renderer_Indirect_Instance :: struct
{
	transform: [16]f32,
	box_scale: [4]f32,
}
Renderer_Indirect_Input :: struct
{
	value: Renderer_Indirect_Instance,
	sphere: [4]f32,
	command: [4]u32,
}
Renderer_Indirect_Command :: struct
{
	count, instance_count, first, base_instance: u32,
}
Renderer_Indirect_Range :: struct
{
	first, count: u32,
}
Renderer_Indirect_Frame :: struct
{
	input, output, commands: u32,
	fence: rawptr,
	instance_capacity, command_capacity: int,
}
Renderer_Indirect :: struct
{
	api: Renderer_GL,
	capabilities: Renderer_Capabilities,
	compute, vao, vertices: u32,
	count_location, planes_location: i32,
	vertex_capacity, vertex_count, geometry_count: int,
	ranges: []Renderer_Indirect_Range,
	inputs: []Renderer_Indirect_Input,
	commands: []Renderer_Indirect_Command,
	groups: [INDIRECT_GROUP_COUNT]Renderer_Indirect_Range,
	frames: [INDIRECT_RING_COUNT]Renderer_Indirect_Frame,
	current, next, input_count, command_count: int,
	phase: Renderer_Indirect_Phase,
	cpu_bytes: u64,
	pending_frames, dispatches, errors: u64,
}

renderer_indirect_destroy :: proc(d: ^Renderer_Indirect)
{
	api: ^Renderer_GL = &d.api;
	if d.compute != 0
	{
		api.delete_program(d.compute);
	}
	if d.vao != 0
	{
		api.delete_vaos(1, &d.vao);
	}
	if d.vertices != 0
	{
		api.delete_buffers(1, &d.vertices);
	}
	for &frame in d.frames
	{
		if frame.fence != nil
		{
			api.delete_sync(frame.fence);
		}
		buffers: [3]u32 = {frame.input, frame.output, frame.commands};
		if frame.input != 0
		{
			api.delete_buffers(3, raw_data(buffers[:]));
		}
	}
	delete(d.ranges);
	delete(d.inputs);
	delete(d.commands);
	d^ = {};
}

renderer_indirect_category :: proc(kind: scene.Geometry_Kind) -> int
{
	#partial switch kind
	{
	case .Box: return 0;
	case .Marker: return 1;
	case .Triangles: return 2;
	case: return 3;
	}
}

// each admitted batch owns a disjoint visible span as large as its input span
// commands are grouped by state, keeping instance identity independent of MDI order
renderer_indirect_ranges :: proc(r: ^Renderer, p: ^scene.Scene_Packet) -> scene.Status
{
	d: ^Renderer_Indirect = &r.indirect;
	inputs, commands: int;
	for group: int = 0; group < INDIRECT_GROUP_COUNT; group += 1
	{
		first: int = commands;
		for geometry: int = 0; geometry < r.geometry_count; geometry += 1
		{
			if renderer_indirect_category(p.geometries[geometry].kind) != group % 4
			{
				continue;
			}
			batch: ^Batch = &r.batches[geometry * STYLE_COUNT + group / 4];
			if batch.count == 0
			{
				continue;
			}
			if commands >= len(d.commands) || batch.count > len(d.inputs) - inputs
			{
				return .Budget_Exceeded;
			}
			range: Renderer_Indirect_Range = d.ranges[geometry];
			d.commands[commands] = {range.count, 0, range.first, u32(inputs)};
			batch.indirect_offset, batch.indirect_command = inputs, commands;
			inputs += batch.count;
			commands += 1;
		}
		d.groups[group] = {u32(first), u32(commands - first)};
	}
	d.input_count, d.command_count = inputs, commands;
	return .Ok;
}

renderer_indirect_instance :: proc(r: ^Renderer, batch: ^Batch, geometry: ^scene.Geometry, pose: scene.Pose, transform: [16]f32)
{
	if r.indirect.phase != .Fill
	{
		return;
	}
	scale: f32 = max(1, r.marker_scale) if geometry.kind == .Marker else 1;
	box: scene.Vec3 = geometry.size * 0.5 if geometry.kind == .Box else {};
	center: scene.Vec3 = scene.pose_transform(pose, (geometry.minimum + geometry.maximum) * (0.5 * scale));
	extent: scene.Vec3 = (geometry.maximum - geometry.minimum) * (0.5 * scale);
	r.indirect.inputs[batch.indirect_offset + batch.count] = {
		value={transform, {box.x, box.y, box.z, scale}},
		sphere={center.x, center.y, center.z, math.sqrt(extent.x * extent.x + extent.y * extent.y + extent.z * extent.z)},
		command={u32(batch.indirect_command), 0, 0, 0},
	};
}

renderer_indirect_acquire :: proc(d: ^Renderer_Indirect) -> scene.Status
{
	for offset: int = 0; offset < INDIRECT_RING_COUNT; offset += 1
	{
		index: int = (d.next + offset) % INDIRECT_RING_COUNT;
		frame: ^Renderer_Indirect_Frame = &d.frames[index];
		if frame.fence != nil
		{
			result: u32 = d.api.wait(frame.fence, 0, 0);
			if result == 0x911D
			{
				d.errors += 1;
				return .Unsupported;
			}
			if result != 0x911A && result != 0x911C
			{
				continue;
			}
			d.api.delete_sync(frame.fence);
			frame.fence = nil;
		}
		d.current, d.next = index, (index + 1) % INDIRECT_RING_COUNT;
		d.phase = .Count;
		return .Ok;
	}
	d.phase = .Pending;
	d.pending_frames += 1;
	return .Ok;
}

renderer_indirect_frame_bytes :: proc(instances, commands: int) -> u64
{
	return u64(instances) * (size_of(Renderer_Indirect_Input) + size_of(Renderer_Indirect_Instance)) +
		u64(commands) * size_of(Renderer_Indirect_Command);
}

renderer_indirect_frame_admit :: proc(r: ^Renderer, instances, commands: int, budget: u64) -> scene.Status
{
	d: ^Renderer_Indirect = &r.indirect;
	frame: ^Renderer_Indirect_Frame = &d.frames[d.current];
	instance_capacity: int = renderer_resource_capacity(len(d.inputs), instances);
	command_capacity: int = renderer_resource_capacity(len(d.commands), commands);
	gpu_instances: int = renderer_resource_capacity(frame.instance_capacity, instances);
	gpu_commands: int = renderer_resource_capacity(frame.command_capacity, commands);
	if u64(instance_capacity) * size_of(Renderer_Indirect_Input) > u64(d.capabilities.storage_bytes) ||
		u64(command_capacity) * size_of(Renderer_Indirect_Command) > u64(d.capabilities.storage_bytes) ||
		u64(instances) > u64(d.capabilities.groups_x) * 64
	{
		return .Unsupported;
	}
	cpu_add: u64;
	gpu_add: u64;
	if instance_capacity != len(d.inputs)
	{
		cpu_add += u64(instance_capacity) * size_of(Renderer_Indirect_Input);
	}
	if command_capacity != len(d.commands)
	{
		cpu_add += u64(command_capacity) * size_of(Renderer_Indirect_Command);
	}
	if gpu_instances != frame.instance_capacity || gpu_commands != frame.command_capacity
	{
		gpu_add = renderer_indirect_frame_bytes(gpu_instances, gpu_commands);
	}
	r.required_bytes = r.bytes + cpu_add + gpu_add;
	if r.required_bytes > budget
	{
		return .Budget_Exceeded;
	}
	inputs: []Renderer_Indirect_Input;
	command_data: []Renderer_Indirect_Command;
	buffers: [3]u32;
	defer delete(inputs);
	defer delete(command_data);
	defer if buffers[0] != 0
	{
		d.api.delete_buffers(3, raw_data(buffers[:]));
	}
	error: runtime.Allocator_Error;
	if instance_capacity != len(d.inputs)
	{
		inputs, error = make([]Renderer_Indirect_Input, instance_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
	}
	if command_capacity != len(d.commands)
	{
		command_data, error = make([]Renderer_Indirect_Command, command_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
	}
	if gpu_add != 0
	{
		d.api.gen_buffers(3, raw_data(buffers[:]));
		sizes: [3]int = {gpu_instances * size_of(Renderer_Indirect_Input), gpu_instances * size_of(Renderer_Indirect_Instance), gpu_commands * size_of(Renderer_Indirect_Command)};
		for buffer, index in buffers
		{
			d.api.bind_buffer(0x90D2, buffer);
			d.api.buffer_data(0x90D2, sizes[index], nil, 0x88E8);
		}
		if d.api.get_error() != 0 || buffers[0] == 0 || buffers[1] == 0 || buffers[2] == 0
		{
			return .Out_Of_Memory;
		}
		old: [3]u32 = {frame.input, frame.output, frame.commands};
		d.api.delete_buffers(3, raw_data(old[:]));
		growth: u64 = gpu_add - renderer_indirect_frame_bytes(frame.instance_capacity, frame.command_capacity);
		r.gpu_bytes += growth;
		r.bytes += growth;
		frame.input, frame.output, frame.commands = buffers[0], buffers[1], buffers[2];
		frame.instance_capacity, frame.command_capacity = gpu_instances, gpu_commands;
		buffers = {};
		r.buffer_growths += 1;
	}
	if inputs != nil
	{
		growth: u64 = u64(len(inputs) - len(d.inputs)) * size_of(Renderer_Indirect_Input);
		d.cpu_bytes += growth;
		r.bytes += growth;
		delete(d.inputs);
		d.inputs, inputs = inputs, nil;
	}
	if command_data != nil
	{
		growth: u64 = u64(len(command_data) - len(d.commands)) * size_of(Renderer_Indirect_Command);
		d.cpu_bytes += growth;
		r.bytes += growth;
		delete(d.commands);
		d.commands, command_data = command_data, nil;
	}
	return .Ok;
}

renderer_indirect_prepare :: proc(r: ^Renderer, p: ^scene.Scene_Packet, filter: View_Filter, budget: u64) -> scene.Status
{
	d: ^Renderer_Indirect = &r.indirect;
	status: scene.Status = renderer_indirect_acquire(d);
	if status != .Ok || d.phase == .Pending
	{
		return status;
	}
	bindings: Renderer_GL_Bindings = renderer_gl_capture(&d.api);
	defer renderer_gl_restore(&d.api, bindings);
	status = renderer_indirect_geometry_admit(r, budget);
	if status != .Ok || d.phase == .Pending
	{
		return status;
	}
	renderer_fill_instances(r, p, filter);
	_, status = renderer_style_buffers_admit(r, len(p.geometries), budget);
	if status != .Ok
	{
		return status;
	}
	instances, commands: int;
	for batch in r.batches[:r.geometry_count*STYLE_COUNT]
	{
		if batch.count > 0
		{
			if batch.count > int(max(u32)) - instances
			{
				return .Unsupported;
			}
			instances += batch.count;
			commands += 1;
		}
	}
	status = renderer_indirect_frame_admit(r, max(1, instances), max(1, commands), budget);
	if status != .Ok
	{
		return status;
	}
	status = renderer_indirect_ranges(r, p);
	if status != .Ok
	{
		return status;
	}
	d.phase = .Fill;
	renderer_fill_instances(r, p, filter);
	frame: ^Renderer_Indirect_Frame = &d.frames[d.current];
	input_bytes: int = d.input_count * size_of(Renderer_Indirect_Input);
	command_bytes: int = d.command_count * size_of(Renderer_Indirect_Command);
	d.api.bind_buffer(0x90D2, frame.input);
	d.api.buffer_sub_data(0x90D2, 0, input_bytes, raw_data(d.inputs));
	d.api.bind_buffer(0x90D2, frame.commands);
	d.api.buffer_sub_data(0x90D2, 0, command_bytes, raw_data(d.commands));
	r.upload_bytes = u64(input_bytes + command_bytes);
	d.api.bind_base(0x90D2, 0, frame.input);
	d.api.bind_base(0x90D2, 1, frame.output);
	d.api.bind_base(0x90D2, 2, frame.commands);
	d.api.use_program(d.compute);
	d.api.uniform_uint(d.count_location, u32(d.input_count));
	d.api.uniform_vec4(d.planes_location, 6, &r.frustum.planes[0][0]);
	if d.input_count > 0
	{
		d.api.dispatch(u32((d.input_count + 63) / 64), 1, 1);
		d.api.barrier(0x00000040 | 0x00000001 | 0x00002000);
		d.dispatches += 1;
	}
	if d.api.get_error() != 0
	{
		d.errors += 1;
		return .Unsupported;
	}
	d.phase = .Ready;
	return .Ok;
}

renderer_indirect_draw_begin :: proc(r: ^Renderer)
{
	d: ^Renderer_Indirect = &r.indirect;
	api: ^Renderer_GL = &d.api;
	frame: ^Renderer_Indirect_Frame = &d.frames[d.current];
	api.bind_vao(d.vao);
	api.bind_buffer(0x8892, d.vertices);
	api.attribute(0, 3, 0x1406, 0, size_of(Renderer_Indirect_Vertex), nil);
	api.attribute(1, 3, 0x1406, 0, size_of(Renderer_Indirect_Vertex), rawptr(uintptr(12)));
	api.attribute(2, 4, 0x1401, 1, size_of(Renderer_Indirect_Vertex), rawptr(uintptr(24)));
	for index: u32 = 0; index < 3; index += 1
	{
		api.enable_attribute(index);
	}
	api.bind_buffer(0x8892, frame.output);
	for column: u32 = 0; column < 4; column += 1
	{
		api.attribute(4 + column, 4, 0x1406, 0, size_of(Renderer_Indirect_Instance), rawptr(uintptr(column * 16)));
		api.enable_attribute(4 + column);
		api.divisor(4 + column, 1);
	}
	api.attribute(8, 4, 0x1406, 0, size_of(Renderer_Indirect_Instance), rawptr(uintptr(64)));
	api.enable_attribute(8);
	api.divisor(8, 1);
	api.bind_buffer(0x8F3F, frame.commands);
}

renderer_indirect_draw_group :: proc(r: ^Renderer, group: int)
{
	range: Renderer_Indirect_Range = r.indirect.groups[group];
	if range.count > 0
	{
		r.indirect.api.multi_draw(0x0004, rawptr(uintptr(range.first) * size_of(Renderer_Indirect_Command)), i32(range.count), size_of(Renderer_Indirect_Command));
		r.submitted_draws += 1;
	}
}

renderer_indirect_draw_end :: proc(r: ^Renderer) -> scene.Status
{
	d: ^Renderer_Indirect = &r.indirect;
	frame: ^Renderer_Indirect_Frame = &d.frames[d.current];
	frame.fence = d.api.fence(0x9117, 0);
	error: u32 = d.api.get_error();
	if error != 0 || frame.fence == nil
	{
		d.errors += 1;
		fmt.printf("VIEWER_INDIRECT draw=Failed gl_error=0x%x fence=%v\n", error, frame.fence);
		return .Unsupported;
	}
	return .Ok;
}
