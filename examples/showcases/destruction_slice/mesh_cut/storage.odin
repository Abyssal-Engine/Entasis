package mesh_cut

import "base:runtime"

Vertex :: struct
{
	position, normal: [3]f32,
}

// independent contour groups can meet without sharing a cut loop
Part :: enum u8
{
	Primary,
	Secondary,
	Tertiary,
}

Ownership :: enum u8
{
	Empty,
	Borrowed,
	Owned,
}

Status :: enum u8
{
	Ok,
	No_Cut,
	Unsupported_Path,
	Invalid_Geometry,
	Out_Of_Memory,
	Budget_Exceeded,
}

Output_Budget :: struct
{
	available, required: u64,
	allocation: runtime.Allocator_Error,
}

Mesh :: struct
{
	vertices: []Vertex,
	parts: []Part,
	exterior, interior: []u32,
	ownership: Ownership,
}

Builder :: struct
{
	vertices: [dynamic]Vertex,
	parts: [dynamic]Part,
	exterior, interior: [dynamic]u32,
}

Surface :: enum u8
{
	Exterior,
	Interior,
}

bytes :: proc "contextless" (mesh: ^Mesh) -> u64
{
	if mesh.ownership != .Owned
	{
		return 0;
	}
	return u64(len(mesh.vertices))*size_of(Vertex)+u64(len(mesh.parts))*size_of(Part)+
		u64(len(mesh.exterior)+len(mesh.interior))*size_of(u32);
}

destroy :: proc (mesh: ^Mesh)
{
	if mesh.ownership == .Owned
	{
		delete(mesh.vertices);
		delete(mesh.parts);
		delete(mesh.exterior);
		delete(mesh.interior);
	}
	mesh^ = {};
}

builder_destroy :: proc (builder: ^Builder)
{
	delete(builder.vertices);
	delete(builder.parts);
	delete(builder.exterior);
	delete(builder.interior);
	builder^ = {};
}

builder_triangle :: proc (
	builder: ^Builder, vertices: [3]Vertex, surface: Surface, part: Part = .Primary, budget: ^Output_Budget = nil
) -> Status
{
	if len(builder.vertices) > int(max(u32))-3
	{
		return .Invalid_Geometry;
	}
	start: u32 = u32(len(builder.vertices));
	error: runtime.Allocator_Error;
	defer if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	_, error = append(&builder.vertices, vertices[0], vertices[1], vertices[2]);
	if error != nil
	{
		return .Out_Of_Memory;
	}
	_, error = append(&builder.parts, part, part, part);
	if error != nil
	{
		return .Out_Of_Memory;
	}
	if surface == .Exterior
	{
		_, error = append(&builder.exterior, start, start+1, start+2);
	}
	else
	{
		_, error = append(&builder.interior, start, start+1, start+2);
	}
	return .Out_Of_Memory if error != nil else .Ok;
}

builder_output_bytes :: proc "contextless" (builder: ^Builder) -> u64
{
	return u64(len(builder.vertices))*size_of(Vertex)+u64(len(builder.parts))*size_of(Part)+
		(u64(len(builder.exterior))+u64(len(builder.interior)))*size_of(u32);
}

// final slices have exact allocation lengths, independent of builder capacity
builder_publish :: proc (builder: ^Builder, budget: ^Output_Budget = nil) -> (Mesh, Status)
{
	if budget != nil && budget.available != max(u64)
	{
		required: u64 = builder_output_bytes(builder);
		if required > budget.available
		{
			budget.required = required;
			return {}, .Budget_Exceeded;
		}
	}
	staged: Mesh = {ownership=.Owned};
	defer destroy(&staged);
	error: runtime.Allocator_Error;
	defer if budget != nil && error != nil
	{
		budget.allocation = error;
	}
	staged.vertices, error = make([]Vertex, len(builder.vertices));
	if error != nil
	{
		return {}, .Out_Of_Memory;
	}
	staged.parts, error = make([]Part, len(builder.parts));
	if error != nil
	{
		return {}, .Out_Of_Memory;
	}
	staged.exterior, error = make([]u32, len(builder.exterior));
	if error != nil
	{
		return {}, .Out_Of_Memory;
	}
	staged.interior, error = make([]u32, len(builder.interior));
	if error != nil
	{
		return {}, .Out_Of_Memory;
	}
	for vertex, index in builder.vertices
	{
		staged.vertices[index] = vertex;
	}
	for part, index in builder.parts
	{
		staged.parts[index] = part;
	}
	for index, slot in builder.exterior
	{
		staged.exterior[slot] = index;
	}
	for index, slot in builder.interior
	{
		staged.interior[slot] = index;
	}
	mesh: Mesh = staged;
	staged = {};
	return mesh, .Ok;
}

// admit both exact output allocations while the live source is still charged
builder_publish_pair :: proc(builders: ^[2]Builder, budget: ^Output_Budget) -> (Mesh, Mesh, Status)
{
	if budget != nil && budget.available != max(u64)
	{
		required: u64;
		for &builder in builders^
		{
			required += builder_output_bytes(&builder);
		}
		if required > budget.available
		{
			budget.required = required;
			return {}, {}, .Budget_Exceeded;
		}
	}
	staged: [2]Mesh;
	defer
	{
		destroy(&staged[0]);
		destroy(&staged[1]);
	}
	for side in 0 ..< len(staged)
	{
		status: Status;
		staged[side], status = builder_publish(&builders[side], budget);
		if status != .Ok
		{
			return {}, {}, status;
		}
	}
	front, back: Mesh = staged[0], staged[1];
	staged = {};
	return front, back, .Ok;
}
