package rendering

import "core:fmt"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"

Renderer_Mode :: enum
{
	Instanced, Indirect,
}

Renderer_GL :: struct
{
	get_integer: proc "c" (name: u32, value: ^i32),
	get_integer_indexed: proc "c" (name, index: u32, value: ^i32),
	get_integer64: proc "c" (name: u32, value: ^i64),
	get_integer64_indexed: proc "c" (name, index: u32, value: ^i64),
	bind_range: proc "c" (target, index, buffer: u32, offset, size: int),
	get_string: proc "c" (name: u32) -> cstring,
	get_string_indexed: proc "c" (name, index: u32) -> cstring,
	get_error: proc "c" () -> u32,
	gen_buffers: proc "c" (count: i32, ids: [^]u32),
	delete_buffers: proc "c" (count: i32, ids: [^]u32),
	bind_buffer: proc "c" (target, id: u32),
	buffer_data: proc "c" (target: u32, bytes: int, data: rawptr, usage: u32),
	buffer_sub_data: proc "c" (target: u32, offset, bytes: int, data: rawptr),
	copy_buffer: proc "c" (read_target, write_target: u32, read_offset, write_offset, bytes: int),
	bind_base: proc "c" (target, index, buffer: u32),
	gen_vaos: proc "c" (count: i32, ids: [^]u32),
	delete_vaos: proc "c" (count: i32, ids: [^]u32),
	bind_vao: proc "c" (id: u32),
	attribute: proc "c" (index: u32, count: i32, kind: u32, normalized: u8, stride: i32, offset: rawptr),
	enable_attribute: proc "c" (index: u32),
	divisor: proc "c" (index, divisor: u32),
	create_shader: proc "c" (kind: u32) -> u32,
	shader_source: proc "c" (shader: u32, count: i32, source: [^]cstring, lengths: [^]i32),
	compile_shader: proc "c" (shader: u32),
	shader_status: proc "c" (shader, name: u32, value: ^i32),
	shader_log: proc "c" (shader: u32, size: i32, length: ^i32, text: [^]u8),
	delete_shader: proc "c" (shader: u32),
	create_program: proc "c" () -> u32,
	attach_shader: proc "c" (program, shader: u32),
	link_program: proc "c" (program: u32),
	program_status: proc "c" (program, name: u32, value: ^i32),
	program_log: proc "c" (program: u32, size: i32, length: ^i32, text: [^]u8),
	delete_program: proc "c" (program: u32),
	use_program: proc "c" (program: u32),
	uniform_location: proc "c" (program: u32, name: cstring) -> i32,
	uniform_uint: proc "c" (location: i32, value: u32),
	uniform_vec4: proc "c" (location, count: i32, value: [^]f32),
	dispatch: proc "c" (x, y, z: u32),
	barrier: proc "c" (bits: u32),
	multi_draw: proc "c" (mode: u32, offset: rawptr, count, stride: i32),
	fence: proc "c" (condition, flags: u32) -> rawptr,
	wait: proc "c" (sync: rawptr, flags: u32, timeout: u64) -> u32,
	delete_sync: proc "c" (sync: rawptr),
	bind_framebuffer: proc "c" (target, id: u32),
}

Renderer_Capabilities :: struct
{
	major, minor: i32,
	extensions: bit_set[0..<8],
	storage_bytes: i64,
	storage_bindings, compute_storage_blocks, invocations, groups_x, group_size_x, attributes: i32,
	indirect: scene.Availability,
}

RENDERER_EXTENSIONS :: [8]string{
	"GL_ARB_compute_shader", "GL_ARB_shader_storage_buffer_object", "GL_ARB_multi_draw_indirect",
	"GL_ARB_base_instance", "GL_ARB_shader_image_load_store", "GL_ARB_shading_language_420pack",
	"GL_ARB_program_interface_query", "GL_ARB_draw_indirect",
};

renderer_capability_contract :: proc(c: Renderer_Capabilities) -> scene.Availability
{
	if !((c.major > 4 || c.major == 4 && c.minor >= 3) || c.extensions == {0, 1, 2, 3, 4, 5, 6, 7}) ||
		c.storage_bytes < 16384 || c.storage_bindings < 3 || c.compute_storage_blocks < 3 ||
		c.invocations < 64 || c.groups_x < 1 || c.group_size_x < 64 || c.attributes < 9
	{
		return .Unavailable;
	}
	return .Available;
}

renderer_gl_load :: proc(api: ^Renderer_GL) -> scene.Availability
{
	api.get_integer = cast(type_of(api.get_integer))gl.GetProcAddress("glGetIntegerv");
	api.get_integer_indexed = cast(type_of(api.get_integer_indexed))gl.GetProcAddress("glGetIntegeri_v");
	api.get_integer64_indexed = cast(type_of(api.get_integer64_indexed))gl.GetProcAddress("glGetInteger64i_v");
	api.bind_range = cast(type_of(api.bind_range))gl.GetProcAddress("glBindBufferRange");
	api.get_integer64 = cast(type_of(api.get_integer64))gl.GetProcAddress("glGetInteger64v");
	api.get_string = cast(type_of(api.get_string))gl.GetProcAddress("glGetString");
	api.get_string_indexed = cast(type_of(api.get_string_indexed))gl.GetProcAddress("glGetStringi");
	api.get_error = cast(type_of(api.get_error))gl.GetProcAddress("glGetError");
	api.gen_buffers = cast(type_of(api.gen_buffers))gl.GetProcAddress("glGenBuffers");
	api.delete_buffers = cast(type_of(api.delete_buffers))gl.GetProcAddress("glDeleteBuffers");
	api.bind_buffer = cast(type_of(api.bind_buffer))gl.GetProcAddress("glBindBuffer");
	api.buffer_data = cast(type_of(api.buffer_data))gl.GetProcAddress("glBufferData");
	api.buffer_sub_data = cast(type_of(api.buffer_sub_data))gl.GetProcAddress("glBufferSubData");
	api.copy_buffer = cast(type_of(api.copy_buffer))gl.GetProcAddress("glCopyBufferSubData");
	api.bind_base = cast(type_of(api.bind_base))gl.GetProcAddress("glBindBufferBase");
	api.gen_vaos = cast(type_of(api.gen_vaos))gl.GetProcAddress("glGenVertexArrays");
	api.delete_vaos = cast(type_of(api.delete_vaos))gl.GetProcAddress("glDeleteVertexArrays");
	api.bind_vao = cast(type_of(api.bind_vao))gl.GetProcAddress("glBindVertexArray");
	api.attribute = cast(type_of(api.attribute))gl.GetProcAddress("glVertexAttribPointer");
	api.enable_attribute = cast(type_of(api.enable_attribute))gl.GetProcAddress("glEnableVertexAttribArray");
	api.divisor = cast(type_of(api.divisor))gl.GetProcAddress("glVertexAttribDivisor");
	api.create_shader = cast(type_of(api.create_shader))gl.GetProcAddress("glCreateShader");
	api.shader_source = cast(type_of(api.shader_source))gl.GetProcAddress("glShaderSource");
	api.compile_shader = cast(type_of(api.compile_shader))gl.GetProcAddress("glCompileShader");
	api.shader_status = cast(type_of(api.shader_status))gl.GetProcAddress("glGetShaderiv");
	api.shader_log = cast(type_of(api.shader_log))gl.GetProcAddress("glGetShaderInfoLog");
	api.delete_shader = cast(type_of(api.delete_shader))gl.GetProcAddress("glDeleteShader");
	api.create_program = cast(type_of(api.create_program))gl.GetProcAddress("glCreateProgram");
	api.attach_shader = cast(type_of(api.attach_shader))gl.GetProcAddress("glAttachShader");
	api.link_program = cast(type_of(api.link_program))gl.GetProcAddress("glLinkProgram");
	api.program_status = cast(type_of(api.program_status))gl.GetProcAddress("glGetProgramiv");
	api.program_log = cast(type_of(api.program_log))gl.GetProcAddress("glGetProgramInfoLog");
	api.delete_program = cast(type_of(api.delete_program))gl.GetProcAddress("glDeleteProgram");
	api.use_program = cast(type_of(api.use_program))gl.GetProcAddress("glUseProgram");
	api.uniform_location = cast(type_of(api.uniform_location))gl.GetProcAddress("glGetUniformLocation");
	api.uniform_uint = cast(type_of(api.uniform_uint))gl.GetProcAddress("glUniform1ui");
	api.uniform_vec4 = cast(type_of(api.uniform_vec4))gl.GetProcAddress("glUniform4fv");
	api.dispatch = cast(type_of(api.dispatch))gl.GetProcAddress("glDispatchCompute");
	api.barrier = cast(type_of(api.barrier))gl.GetProcAddress("glMemoryBarrier");
	api.multi_draw = cast(type_of(api.multi_draw))gl.GetProcAddress("glMultiDrawArraysIndirect");
	api.fence = cast(type_of(api.fence))gl.GetProcAddress("glFenceSync");
	api.wait = cast(type_of(api.wait))gl.GetProcAddress("glClientWaitSync");
	api.delete_sync = cast(type_of(api.delete_sync))gl.GetProcAddress("glDeleteSync");
	api.bind_framebuffer = cast(type_of(api.bind_framebuffer))gl.GetProcAddress("glBindFramebuffer");
	if api.get_integer == nil ||
		api.get_integer_indexed == nil ||
		api.get_integer64 == nil || api.get_integer64_indexed == nil || api.bind_range == nil ||
		api.get_string == nil ||
		api.get_string_indexed == nil ||
		api.get_error == nil ||
		api.gen_buffers == nil ||
		api.delete_buffers == nil ||
		api.bind_buffer == nil ||
		api.buffer_data == nil ||
		api.buffer_sub_data == nil ||
		api.copy_buffer == nil ||
		api.bind_base == nil ||
		api.gen_vaos == nil ||
		api.delete_vaos == nil ||
		api.bind_vao == nil ||
		api.attribute == nil ||
		api.enable_attribute == nil ||
		api.divisor == nil ||
		api.create_shader == nil ||
		api.shader_source == nil ||
		api.compile_shader == nil ||
		api.shader_status == nil ||
		api.shader_log == nil ||
		api.delete_shader == nil ||
		api.create_program == nil ||
		api.attach_shader == nil ||
		api.link_program == nil ||
		api.program_status == nil ||
		api.program_log == nil ||
		api.delete_program == nil ||
		api.use_program == nil ||
		api.uniform_location == nil ||
		api.uniform_uint == nil ||
		api.uniform_vec4 == nil ||
		api.dispatch == nil ||
		api.barrier == nil ||
		api.multi_draw == nil ||
		api.fence == nil ||
		api.wait == nil ||
		api.delete_sync == nil ||
		api.bind_framebuffer == nil
	{
		return .Unavailable;
	}
	return .Available;
}

renderer_capabilities :: proc(api: ^Renderer_GL, mode: Renderer_Mode) -> Renderer_Capabilities
{
	entries: scene.Availability = renderer_gl_load(api);
	c: Renderer_Capabilities;
	if api.get_integer == nil || api.get_string == nil || api.get_string_indexed == nil
	{
		fmt.printf("VIEWER_RENDERER selected=%v status=Unsupported reason=context_query_entry_points\n", mode);
		return c;
	}
	api.get_integer(0x821B, &c.major);
	api.get_integer(0x821C, &c.minor);
	count: i32;
	api.get_integer(0x821D, &count);
	for index: i32 = 0; index < count; index += 1
	{
		extension: string = string(api.get_string_indexed(0x1F03, u32(index)));
		for name, bit in RENDERER_EXTENSIONS
		{
			if extension == name
			{
				c.extensions += {bit};
			}
		}
	}
	if entries == .Available && ((c.major > 4 || c.major == 4 && c.minor >= 3) || c.extensions == {0, 1, 2, 3, 4, 5, 6, 7})
	{
		api.get_integer64(0x90DE, &c.storage_bytes);
		api.get_integer(0x90DD, &c.storage_bindings);
		api.get_integer(0x90DB, &c.compute_storage_blocks);
		api.get_integer(0x90EB, &c.invocations);
		api.get_integer_indexed(0x91BE, 0, &c.groups_x);
		api.get_integer_indexed(0x91BF, 0, &c.group_size_x);
		api.get_integer(0x8869, &c.attributes);
		c.indirect = renderer_capability_contract(c);
	}
	fmt.printf("VIEWER_RENDERER selected=%v indirect=%v vendor=%s device=%s version=%s core=%d.%d extensions=%v entry_points=%v storage_bytes=%d storage_bindings=%d compute_blocks=%d invocations=%d groups_x=%d group_size_x=%d attributes=%d\n",
		mode, c.indirect, string(api.get_string(0x1F00)), string(api.get_string(0x1F01)), string(api.get_string(0x1F02)),
		c.major, c.minor, c.extensions, entries, c.storage_bytes, c.storage_bindings, c.compute_storage_blocks, c.invocations, c.groups_x, c.group_size_x, c.attributes);
	if mode == .Indirect
	{
		for name, bit in RENDERER_EXTENSIONS
		{
			fmt.printf("VIEWER_RENDERER_EXTENSION name=%s present=%v\n", name, scene.Availability.Available if bit in c.extensions else scene.Availability.Unavailable);
		}
	}
	return c;
}

Renderer_GL_Bindings :: struct
{
	program, vao, array, indirect, storage, copy_read, copy_write, draw_framebuffer, read_framebuffer: i32,
	storage_slots: [3]i32,
	storage_offsets, storage_sizes: [3]i64,
}

renderer_gl_capture :: proc(api: ^Renderer_GL) -> Renderer_GL_Bindings
{
	b: Renderer_GL_Bindings;
	api.get_integer(0x8B8D, &b.program);
	api.get_integer(0x85B5, &b.vao);
	api.get_integer(0x8894, &b.array);
	api.get_integer(0x8F43, &b.indirect);
	api.get_integer(0x90D3, &b.storage);
	api.get_integer(0x8F36, &b.copy_read);
	api.get_integer(0x8F37, &b.copy_write);
	api.get_integer(0x8CA6, &b.draw_framebuffer);
	api.get_integer(0x8CAA, &b.read_framebuffer);
	for &slot, index in b.storage_slots
	{
		api.get_integer_indexed(0x90D3, u32(index), &slot);
		api.get_integer64_indexed(0x90D4, u32(index), &b.storage_offsets[index]);
		api.get_integer64_indexed(0x90D5, u32(index), &b.storage_sizes[index]);
	}
	return b;
}

renderer_gl_restore :: proc(api: ^Renderer_GL, b: Renderer_GL_Bindings)
{
	api.use_program(u32(b.program));
	api.bind_vao(u32(b.vao));
	api.bind_buffer(0x8892, u32(b.array));
	api.bind_buffer(0x8F3F, u32(b.indirect));
	for slot, index in b.storage_slots
	{
		if slot != 0 && b.storage_sizes[index] > 0
		{
			api.bind_range(0x90D2, u32(index), u32(slot), int(b.storage_offsets[index]), int(b.storage_sizes[index]));
		}
		else
		{
			api.bind_base(0x90D2, u32(index), u32(slot));
		}
	}
	api.bind_buffer(0x90D2, u32(b.storage));
	api.bind_buffer(0x8F36, u32(b.copy_read));
	api.bind_buffer(0x8F37, u32(b.copy_write));
	api.bind_framebuffer(0x8CA9, u32(b.draw_framebuffer));
	api.bind_framebuffer(0x8CA8, u32(b.read_framebuffer));
}
