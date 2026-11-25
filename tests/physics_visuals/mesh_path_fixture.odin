package physics_visuals

import mesh_cut "entasis_examples:showcases/destruction_slice/mesh_cut"
import memory "entasis:memory"

Mesh_Path_Test_Workspace :: struct
{
	pool: memory.Buffer_Pool,
	points: memory.Buffer(mesh_cut.Path_Point),
	positions: memory.Buffer([3]f32),
	seams: memory.Buffer(mesh_cut.Path_Seam),
	cap_indices: memory.Buffer(int),
	view: mesh_cut.Path_Workspace,
}

mesh_path_workspace_prepare :: proc(work: ^Mesh_Path_Test_Workspace, source: ^mesh_cut.Mesh, rays: int) -> mesh_cut.Status
{
	counts: mesh_cut.Path_Workspace_Counts;
	status: mesh_cut.Status;
	counts, status = mesh_cut.path_workspace_requirements(len(source.vertices), len(source.exterior)/3+len(source.interior)/3, rays);
	if status != .Ok
	{
		return status;
	}
	if work.pool.state == .Uninitialized &&
		memory.buffer_pool_initialize_with_allocator(&work.pool, context.allocator, 4096) != .Ok
	{
		return .Out_Of_Memory;
	}
	if memory.buffer_pool_resize_to_at_least(&work.pool, &work.points, counts.points, 0) != .Ok ||
		memory.buffer_pool_resize_to_at_least(&work.pool, &work.positions, counts.positions, 0) != .Ok ||
		memory.buffer_pool_resize_to_at_least(&work.pool, &work.cap_indices, counts.cap_indices, 0) != .Ok
	{
		return .Out_Of_Memory;
	}
	work.view = {points=work.points.memory[:counts.points], positions=work.positions.memory[:counts.positions],
		cap_indices=work.cap_indices.memory[:counts.cap_indices]};
	if counts.seams > 0
	{
		if memory.buffer_pool_resize_to_at_least(&work.pool, &work.seams, counts.seams, 0) != .Ok
		{
			return .Out_Of_Memory;
		}
		work.view.seams = work.seams.memory[:counts.seams];
	}
	return .Ok;
}

mesh_path_workspace_destroy :: proc(work: ^Mesh_Path_Test_Workspace) -> memory.Memory_Status
{
	if work.pool.state == .Uninitialized
	{
		return .Ok;
	}
	status: memory.Memory_Status;
	if work.points.memory != nil
	{
		status = memory.buffer_pool_return(&work.pool, &work.points);
		if status != .Ok
		{
			return status;
		}
	}
	if work.positions.memory != nil
	{
		status = memory.buffer_pool_return(&work.pool, &work.positions);
		if status != .Ok
		{
			return status;
		}
	}
	if work.seams.memory != nil
	{
		status = memory.buffer_pool_return(&work.pool, &work.seams);
		if status != .Ok
		{
			return status;
		}
	}
	if work.cap_indices.memory != nil
	{
		status = memory.buffer_pool_return(&work.pool, &work.cap_indices);
		if status != .Ok
		{
			return status;
		}
	}
	return memory.buffer_pool_dispose(&work.pool);
}

mesh_path_volume :: proc "contextless" (mesh: ^mesh_cut.Mesh) -> f64
{
	volume: f64;
	for indices in ([2][]u32{mesh.exterior, mesh.interior})
	{
		for index: int = 0; index < len(indices); index += 3
		{
			a: [3]f32 = mesh.vertices[indices[index]].position;
			b: [3]f32 = mesh.vertices[indices[index+1]].position;
			c: [3]f32 = mesh.vertices[indices[index+2]].position;
			volume += (f64(a.x)*(f64(b.y)*f64(c.z)-f64(b.z)*f64(c.y))+
				f64(a.y)*(f64(b.z)*f64(c.x)-f64(b.x)*f64(c.z))+
				f64(a.z)*(f64(b.x)*f64(c.y)-f64(b.y)*f64(c.x)))/6;
		}
	}
	return volume;
}
