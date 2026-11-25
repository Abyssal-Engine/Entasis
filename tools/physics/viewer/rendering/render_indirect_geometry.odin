package rendering

import "base:runtime"
import "base:intrinsics"
import rl "vendor:raylib"
import scene "entasis_tools:physics/scene"

renderer_indirect_vertices :: proc(mesh: rl.Mesh, output: []Renderer_Indirect_Vertex)
{
	for &vertex, index in output
	{
		source: int = int(mesh.indices[index]) if mesh.indices != nil else index;
		vertex = {color={255, 255, 255, 255}};
		for axis: int = 0; axis < 3; axis += 1
		{
			vertex.position[axis] = mesh.vertices[source * 3 + axis];
			vertex.normal[axis] = mesh.normals[source * 3 + axis];
		}
		if mesh.colors != nil
		{
			for channel: int = 0; channel < 4; channel += 1
			{
				vertex.color[channel] = mesh.colors[source * 4 + channel];
			}
		}
	}
}

renderer_indirect_geometry_admit :: proc(r: ^Renderer, budget: u64) -> scene.Status
{
	d: ^Renderer_Indirect = &r.indirect;
	required: int = d.vertex_count;
	scratch_count: int;
	for mesh, index in r.meshes[:r.geometry_count]
	{
		if mesh.vertices == nil || index < len(d.ranges) && d.ranges[index].count != 0
		{
			continue;
		}
		count: int = int(mesh.triangleCount) * 3;
		if count > int(max(i32)) - required
		{
			return .Unsupported;
		}
		required += count;
		scratch_count = max(scratch_count, count);
	}
	if required == d.vertex_count
	{
		return .Ok;
	}
	capacity: int = renderer_resource_capacity(d.vertex_capacity, required);
	range_capacity: int = renderer_resource_capacity(len(d.ranges), r.geometry_count);
	additional: u64 = u64(scratch_count) * size_of(Renderer_Indirect_Vertex);
	if capacity != d.vertex_capacity
	{
		additional += u64(capacity) * size_of(Renderer_Indirect_Vertex);
		// growth replaces the arena only once all submitted users have finished
		// append into unused capacity never modifies a live draw range
		for &frame in d.frames
		{
			if frame.fence == nil
			{
				continue;
			}
			result: u32 = d.api.wait(frame.fence, 0, 0);
			if result == 0x911D
			{
				d.errors += 1;
				return .Unsupported;
			}
			if result != 0x911A && result != 0x911C
			{
				d.phase = .Pending;
				d.pending_frames += 1;
				return .Ok;
			}
			d.api.delete_sync(frame.fence);
			frame.fence = nil;
		}
	}
	if range_capacity != len(d.ranges)
	{
		additional += u64(range_capacity) * size_of(Renderer_Indirect_Range);
	}
	r.required_bytes = r.bytes + additional;
	if r.required_bytes > budget
	{
		return .Budget_Exceeded;
	}
	error: runtime.Allocator_Error;
	vertices: []Renderer_Indirect_Vertex;
	vertices, error = make([]Renderer_Indirect_Vertex, scratch_count);
	if error != nil
	{
		return .Out_Of_Memory;
	}
	defer delete(vertices);
	ranges: []Renderer_Indirect_Range;
	defer delete(ranges);
	if range_capacity != len(d.ranges)
	{
		ranges, error = make([]Renderer_Indirect_Range, range_capacity);
		if error != nil
		{
			return .Out_Of_Memory;
		}
		intrinsics.mem_copy_non_overlapping(raw_data(ranges), raw_data(d.ranges), len(d.ranges) * size_of(Renderer_Indirect_Range));
	}
	buffer: u32;
	defer if buffer != 0
	{
		d.api.delete_buffers(1, &buffer);
	}
	if capacity != d.vertex_capacity
	{
		d.api.gen_buffers(1, &buffer);
		d.api.bind_buffer(0x8F37, buffer);
		d.api.buffer_data(0x8F37, capacity * size_of(Renderer_Indirect_Vertex), nil, 0x88E4);
		if d.api.get_error() != 0 || buffer == 0
		{
			return .Out_Of_Memory;
		}
		if d.vertex_count > 0
		{
			d.api.bind_buffer(0x8F36, d.vertices);
			d.api.copy_buffer(0x8F36, 0x8F37, 0, 0, d.vertex_count * size_of(Renderer_Indirect_Vertex));
		}
		if d.api.get_error() != 0
		{
			return .Unsupported;
		}
		d.api.delete_buffers(1, &d.vertices);
		growth: u64 = u64(capacity - d.vertex_capacity) * size_of(Renderer_Indirect_Vertex);
		r.gpu_bytes += growth;
		r.bytes += growth;
		d.vertices, buffer = buffer, 0;
		d.vertex_capacity = capacity;
	}
	if ranges != nil
	{
		growth: u64 = u64(len(ranges) - len(d.ranges)) * size_of(Renderer_Indirect_Range);
		d.cpu_bytes += growth;
		r.bytes += growth;
		delete(d.ranges);
		d.ranges, ranges = ranges, nil;
	}
	d.api.bind_buffer(0x8892, d.vertices);
	for mesh, index in r.meshes[:r.geometry_count]
	{
		if mesh.vertices == nil || d.ranges[index].count != 0
		{
			continue;
		}
		count: int = int(mesh.triangleCount) * 3;
		renderer_indirect_vertices(mesh, vertices[:count]);
		d.api.buffer_sub_data(0x8892, d.vertex_count * size_of(Renderer_Indirect_Vertex), count * size_of(Renderer_Indirect_Vertex), raw_data(vertices));
		if d.api.get_error() != 0
		{
			return .Unsupported;
		}
		d.ranges[index] = {u32(d.vertex_count), u32(count)};
		d.vertex_count += count;
		r.geometry_upload_bytes += u64(count) * size_of(Renderer_Indirect_Vertex);
	}
	return .Ok;
}
