package rendering

import "core:fmt"
import scene "entasis_tools:physics/scene"

INDIRECT_VERTEX_SHADER :: `#version 330
layout(location=0) in vec3 vertexPosition;
layout(location=1) in vec3 vertexNormal;
layout(location=2) in vec4 vertexColor;
layout(location=4) in mat4 instanceTransform;
layout(location=8) in vec4 instanceBoxScale;
uniform mat4 mvp;
uniform int surface;
out vec3 normal;
out vec3 localPosition;
out vec3 localNormal;
out vec3 worldPosition;
out vec4 meshColor;
flat out vec3 boxHalfSize;
void main()
{
    normal = mat3(instanceTransform) * vertexNormal;
    localPosition = vertexPosition;
    localNormal = vertexNormal;
    meshColor = vertexColor;
    boxHalfSize = instanceBoxScale.xyz;
    worldPosition = (instanceTransform * vec4(vertexPosition * instanceBoxScale.w, 1.0)).xyz;
    gl_Position = mvp * instanceTransform * vec4(vertexPosition * instanceBoxScale.w, 1.0);
    if (surface == 2) gl_Position.z -= 0.000001 * gl_Position.w;
}`;

INDIRECT_COMPUTE_SHADER :: `
layout(local_size_x=64) in;
struct Instance
{
    mat4 transform;
    vec4 boxScale;
};
struct Source
{
    Instance value;
    vec4 sphere;
    uvec4 command;
};
struct Command
{
    uint count;
    uint instanceCount;
    uint first;
    uint baseInstance;
};
layout(std430, binding=0) readonly buffer Inputs { Source inputs[]; };
layout(std430, binding=1) writeonly buffer Visible { Instance visible[]; };
layout(std430, binding=2) buffer Commands { Command commands[]; };
uniform uint inputCount;
uniform vec4 planes[6];
void main()
{
    uint index = gl_GlobalInvocationID.x;
    if (index >= inputCount) return;
    Source source = inputs[index];
    for (int plane = 0; plane < 6; ++plane)
    {
        if (dot(planes[plane].xyz, source.sphere.xyz) + planes[plane].w < -source.sphere.w) return;
    }
    uint command = source.command.x;
    uint slot = atomicAdd(commands[command].instanceCount, 1);
    visible[commands[command].baseInstance + slot] = source.value;
}`;

INDIRECT_FRAGMENT_SHADER :: "#version 330\nflat in vec3 boxHalfSize;\n" + FRAGMENT_SHADER_BODY;

renderer_indirect_compute_create :: proc(d: ^Renderer_Indirect) -> scene.Status
{
	api: ^Renderer_GL = &d.api;
	header: string = "#version 430\n";
	if d.capabilities.major < 4 || d.capabilities.major == 4 && d.capabilities.minor < 3
	{
		header = "#version 330\n#extension GL_ARB_compute_shader : require\n#extension GL_ARB_shader_storage_buffer_object : require\n#extension GL_ARB_shading_language_420pack : require\n";
	}
	source: string = fmt.tprintf("%s%s", header, INDIRECT_COMPUTE_SHADER);
	pointer: cstring = cast(cstring)raw_data(source);
	length: i32 = i32(len(source));
	shader: u32 = api.create_shader(0x91B9);
	defer api.delete_shader(shader);
	api.shader_source(shader, 1, &pointer, &length);
	api.compile_shader(shader);
	status: i32;
	api.shader_status(shader, 0x8B81, &status);
	log: [2048]u8;
	log_length: i32;
	if status == 0
	{
		api.shader_log(shader, i32(len(log)), &log_length, raw_data(log[:]));
		fmt.printf("VIEWER_INDIRECT compile=Failed log=%s\n", string(log[:log_length]));
		return .Unsupported;
	}
	d.compute = api.create_program();
	api.attach_shader(d.compute, shader);
	api.link_program(d.compute);
	api.program_status(d.compute, 0x8B82, &status);
	if status == 0
	{
		api.program_log(d.compute, i32(len(log)), &log_length, raw_data(log[:]));
		fmt.printf("VIEWER_INDIRECT link=Failed log=%s\n", string(log[:log_length]));
		return .Unsupported;
	}
	d.count_location = api.uniform_location(d.compute, "inputCount");
	d.planes_location = api.uniform_location(d.compute, "planes[0]");
	return .Unsupported if d.count_location < 0 || d.planes_location < 0 else .Ok;
}
