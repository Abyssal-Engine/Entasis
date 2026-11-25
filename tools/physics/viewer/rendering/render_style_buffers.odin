package rendering

import "base:runtime"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"

// count the old-plus-new peak before touching any displayed buffer. only styles
// actually requested by a frame acquire storage, which is retained for later use
renderer_style_budget :: proc (r: ^Renderer, geometry_count: int, budget: u64) -> (u64, scene.Status)
{
	additional: u64;
	for batch in r.batches[:geometry_count*STYLE_COUNT]
	{
		if batch.count > len(batch.transforms)
		{
			capacity: int = renderer_resource_capacity(len(batch.transforms), batch.count);
			if capacity > int(max(i32))/size_of([16]f32)
			{
				return 0, .Unsupported;
			}
			bytes: u64 = u64(capacity)*size_of([16]f32);
			additional += bytes;
			if r.mode == .Instanced
			{
				additional += bytes;
			}
		}
	}
	r.required_bytes = r.bytes + additional;
	return additional, .Budget_Exceeded if r.required_bytes > budget else .Ok;
}

renderer_style_discard :: proc (r: ^Renderer)
{
	for &change in r.resource_changes
	{
		for &batch in change.batches
		{
			if batch.buffer != 0
			{
				gl.UnloadVertexBuffer(batch.buffer);
			}
			delete(batch.transforms);
			batch = {};
		}
	}
}

renderer_style_buffers_admit :: proc (r: ^Renderer, geometry_count: int, budget: u64) -> (scene.Availability, scene.Status)
{
	additional: u64;
	status: scene.Status;
	additional, status = renderer_style_budget(r, geometry_count, budget);
	if status != .Ok || additional == 0
	{
		return .Unavailable, status;
	}
	defer renderer_style_discard(r);
	batches: []Batch = r.batches[:geometry_count*STYLE_COUNT];
	for batch, index in batches
	{
		if batch.count <= len(batch.transforms)
		{
			continue;
		}
		capacity: int = renderer_resource_capacity(len(batch.transforms), batch.count);
		candidate: ^Batch = &r.resource_changes[index / STYLE_COUNT].batches[index % STYLE_COUNT];
		error: runtime.Allocator_Error;
		candidate.transforms, error = make([][16]f32, capacity);
		if error != nil
		{
			return .Unavailable, .Out_Of_Memory;
		}
		if r.mode == .Instanced
		{
			candidate.buffer = gl.LoadVertexBuffer(nil, i32(capacity*size_of([16]f32)), true);
			if candidate.buffer == 0
			{
				return .Unavailable, .Unsupported;
			}
		}
	}
	for &batch, index in batches
	{
		candidate: ^Batch = &r.resource_changes[index / STYLE_COUNT].batches[index % STYLE_COUNT];
		if candidate.transforms == nil
		{
			continue;
		}
		growth: u64 = u64(len(candidate.transforms)-len(batch.transforms))*size_of([16]f32);
		r.bytes += growth;
		if candidate.buffer != 0
		{
			r.bytes += growth;
			r.gpu_bytes += growth;
		}
		if batch.buffer != 0
		{
			gl.UnloadVertexBuffer(batch.buffer);
		}
		delete(batch.transforms);
		// indirect command construction still needs the count from the current traversal
		batch.transforms, batch.buffer = candidate.transforms, candidate.buffer;
		candidate^ = {};
		r.buffer_growths += 1;
	}
	return .Available, .Ok;
}
