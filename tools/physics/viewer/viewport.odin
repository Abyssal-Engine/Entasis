package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import "core:fmt"
import "core:os"
import "core:math"
import "core:time"
import rl "vendor:raylib"
import gl "vendor:raylib/rlgl"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

VIEWPORT_RENDER_SCALE :: 2;

VIEWPORT_FXAA_FRAGMENT :: `#version 330
in vec2 fragTexCoord;
uniform sampler2D texture0;
uniform vec2 sourceTexel;
out vec4 finalColor;

vec4 sceneColor(vec2 uv)
{
	vec2 margin = sourceTexel * 0.5;
	return texture(texture0, clamp(uv, margin, vec2(1.0) - margin));
}

float luma(vec3 color)
{
	return dot(color, vec3(0.2126, 0.7152, 0.0722));
}

void main()
{
	vec2 uv = fragTexCoord;
	vec4 center = sceneColor(uv);
	float mid = luma(center.rgb);
	float nw = luma(sceneColor(uv + sourceTexel * vec2(-1.0, -1.0)).rgb);
	float ne = luma(sceneColor(uv + sourceTexel * vec2( 1.0, -1.0)).rgb);
	float sw = luma(sceneColor(uv + sourceTexel * vec2(-1.0,  1.0)).rgb);
	float se = luma(sceneColor(uv + sourceTexel * vec2( 1.0,  1.0)).rgb);
	float low = min(mid, min(min(nw, ne), min(sw, se)));
	float high = max(mid, max(max(nw, ne), max(sw, se)));
	if (high - low < max(0.0312, high * 0.125))
	{
		finalColor = center;
		return;
	}

	vec2 edge = vec2((sw + se) - (nw + ne), (nw + sw) - (ne + se));
	float bias = max((nw + ne + sw + se) * (1.0 / 32.0), 1.0 / 128.0);
	vec2 span = clamp(edge / (min(abs(edge.x), abs(edge.y)) + bias), vec2(-8.0), vec2(8.0)) * sourceTexel;
	vec3 inner = 0.5 * (sceneColor(uv - span / 6.0).rgb + sceneColor(uv + span / 6.0).rgb);
	vec3 outer = 0.5 * inner + 0.25 * (sceneColor(uv - span * 0.5).rgb + sceneColor(uv + span * 0.5).rgb);
	float filtered = luma(outer);
	finalColor = vec4(filtered < low || filtered > high ? inner : outer, center.a);
}
`;

Viewport_FXAA_State :: enum
{
	Uninitialized, Active, Unavailable,
}

Viewport_FXAA :: struct
{
	state: Viewport_FXAA_State,
	shader: rl.Shader,
	texel_location: i32,
}

viewport_fxaa_prepare :: proc(fxaa: ^Viewport_FXAA)
{
	shader: rl.Shader = rl.LoadShaderFromMemory(nil, VIEWPORT_FXAA_FRAGMENT);
	if shader.id == gl.GetShaderIdDefault() || !rl.IsShaderValid(shader)
	{
		fxaa.state = .Unavailable;
		fmt.println("VIEWER_FXAA state=fallback reason=shader");
		return;
	}
	location: i32 = rl.GetShaderLocation(shader, "sourceTexel");
	if location < 0
	{
		rl.UnloadShader(shader);
		fxaa.state = .Unavailable;
		fmt.println("VIEWER_FXAA state=fallback reason=source_texel");
		return;
	}
	fxaa^ = {state=.Active, shader=shader, texel_location=location};
	fmt.println("VIEWER_FXAA state=active");
}

viewport_fxaa_close :: proc(fxaa: ^Viewport_FXAA)
{
	if fxaa.state == .Active
	{
		rl.UnloadShader(fxaa.shader);
	}
}

Viewport_Target_Request :: struct
{
	width, height: i32,
	status: scene.Status,
}

// RGBA8 color and a conservatively rounded 32-bit depth attachment
viewport_target_bytes :: proc(pane: ^Pane) -> u64
{
	return u64(pane.texture.texture.width)*u64(pane.texture.texture.height)*8 if pane.texture.id != 0 else 0;
}

viewport_target_budget_failure :: proc(v: ^Viewer, pane: ^Pane, width, height: i32, required: u64) -> scene.Status
{
	previous: Viewport_Target_Request = pane.target_request;
	pane.target_request = {width=width, height=height, status=.Budget_Exceeded};
	if previous != pane.target_request || v.required_bytes != required || v.available_bytes != v.budget
	{
		viewer_budget_failure(v, required, v.budget);
	}
	v.ui.viewport_status_owner = &pane.target_request.status;
	return .Budget_Exceeded;
}

viewport_target_create :: proc(width, height: i32) -> (rl.RenderTexture, scene.Status)
{
	candidate: rl.RenderTexture = rl.LoadRenderTexture(width, height);
	status: scene.Status = .Ok;
	if candidate.id == 0 || candidate.texture.id == 0 || candidate.depth.id == 0
	{
		status = .Out_Of_Memory;
	}
	else if !gl.FramebufferComplete(candidate.id)
	{
		status = .Unsupported;
	}
	if status != .Ok
	{
		if candidate.id != 0
		{
			rl.UnloadRenderTexture(candidate);
		}
		return {}, status;
	}
	rl.SetTextureFilter(candidate.texture, .BILINEAR);
	return candidate, .Ok;
}

viewport_target_accept :: proc(v: ^Viewer, pane: ^Pane, width, height: i32)
{
	if v.ui.viewport_status_owner == &pane.target_request.status
	{
		v.ui.status = .Ok;
		v.ui.viewport_status_owner = nil;
		v.required_bytes, v.available_bytes = 0, 0;
	}
	pane.target_request = {width=width, height=height};
}

viewport_prepare_accept :: proc(v: ^Viewer, pane: ^Pane)
{
	if v.ui.viewport_status_owner == &pane.prepare_status
	{
		v.ui.status = .Ok;
		v.ui.viewport_status_owner = nil;
		v.required_bytes, v.available_bytes = 0, 0;
	}
	pane.prepare_status = .Ok;
}

viewport_render_scale :: proc(v: ^Viewer) -> i32
{
	return v.panes[0].policy.render_scale if viewer_showcase(v) == .Available else VIEWPORT_RENDER_SCALE;
}

viewport_target_dimensions :: proc(bounds: rl.Rectangle, scale: i32) -> (i32, i32)
{
	return max(1, i32(bounds.width))*scale, max(1, i32(bounds.height))*scale;
}

viewport_target_displayed :: proc(pane: ^Pane, width, height: i32) -> scene.Availability
{
	return .Available if pane.cached == .Available && pane.texture.id != 0 &&
		pane.texture.texture.width == width && pane.texture.texture.height == height else .Unavailable;
}

viewport_target_current :: proc(pane: ^Pane, width, height: i32, filter: rendering.View_Filter) -> scene.Availability
{
	return .Available if viewport_target_displayed(pane, width, height) == .Available &&
		pane.data_dirty == .Unavailable && pane.cached_camera == pane.camera && pane.cached_filter == filter &&
		(pane.renderer.mode != .Indirect || pane.renderer.indirect.phase != .Pending) else .Unavailable;
}

Viewport_Pick_Source :: enum
{
	Current, Displayed,
}

viewport_positional_ready :: proc(v: ^Viewer, source: Viewport_Pick_Source = .Current) -> scene.Availability
{
	if v.ui.image_count == 0 || (v.mode == .Live &&
		(scenarios.session_showcase_action_admit(v.live.state) != .Ok || v.panes[0].prepare_status != .Ok))
	{
		return .Unavailable;
	}
	width, height: i32 = viewport_target_dimensions(v.ui.images[0], viewport_render_scale(v));
	if source == .Displayed
	{
		return viewport_target_displayed(&v.panes[0], width, height);
	}
	return viewport_target_current(&v.panes[0], width, height, v.ui.filter);
}

viewport_release :: proc(pane: ^Pane)
{
	if pane.texture.id != 0
	{
		rl.UnloadRenderTexture(pane.texture);
		pane.texture = {};
	}
}

save_screenshot :: proc(path: string) -> scene.Status
{
	image: rl.Image = rl.LoadImageFromScreen();
	defer rl.UnloadImage(image);
	length: i32;
	bytes: [^]u8 = ([^]u8)(rl.ExportImageToMemory(image, ".png", &length));
	if bytes == nil
	{
		return .File_Error;
	}
	defer rl.MemFree(bytes);
	file: ^os.File;
	error: os.Error;
	file, error = os.open(path, {.Write, .Create, .Excl});
	if error != nil
	{
		return .File_Error;
	}
	defer os.close(file);
	written: int;
	write_error: os.Error;
	written, write_error = os.write(file, bytes[:int(length)]);
	if write_error != nil || written != int(length)
	{
		return .File_Error;
	}
	return .Ok;
}

viewport_draw_pane :: proc(v: ^Viewer, pane: ^Pane, p: ^scene.Scene_Packet, target: rl.RenderTexture,
	render_scale: i32, timestep: f32) -> scene.Status
{
	started: time.Tick;
	if v.performance.diagnostic.state == .Collecting
	{
		started = performance_tick(&v.performance);
	}
	rl.BeginTextureMode(target);
	rl.ClearBackground(rl.Color(pane.policy.background));
	sky_top, sky_bottom, sky_available := rendering.renderer_sky(&pane.renderer);
	if sky_available == .Available
	{
		rl.DrawRectangleGradientV(0, 0, target.texture.width, target.texture.height,
			rl.Color(sky_top), rl.Color(sky_bottom));
	}
	line_width: f32 = gl.GetLineWidth();
	gl.SetLineWidth(line_width*f32(render_scale));
	status: scene.Status = rendering.renderer_draw(&pane.renderer, p, camera_value(pane.camera), v.ui.filter, timestep);
	gl.SetLineWidth(line_width);
	rl.EndTextureMode();
	if v.performance.diagnostic.state == .Collecting
	{
		performance_end_stage(&v.performance, &v.performance.draw_submit, started);
	}
	return status;
}

viewport_render_pane :: proc(v: ^Viewer, pane: ^Pane, p: ^scene.Scene_Packet, bounds: rl.Rectangle,
	render_scale: i32, timestep: f32) -> scene.Status
{
	width, height: i32 = viewport_target_dimensions(bounds, render_scale);
	replacement_bytes: u64;
	if pane.texture.id == 0 || pane.texture.texture.width != width || pane.texture.texture.height != height
	{
		replacement_bytes = 8*u64(width)*u64(height);
	}
	else if pane.target_request.status != .Ok
	{
		viewport_target_accept(v, pane, width, height);
	}
	if viewport_target_current(pane, width, height, v.ui.filter) == .Available
	{
		viewport_prepare_accept(v, pane);
		return .Ok;
	}

	held: u64 = viewer_content_bytes(v)+replacement_bytes;
	if replacement_bytes != 0
	{
		if held > v.budget
		{
			return viewport_target_budget_failure(v, pane, width, height, held);
		}
		previous: Viewport_Target_Request = pane.target_request;
		if previous.width == width && previous.height == height &&
			(previous.status == .Out_Of_Memory || previous.status == .Unsupported)
		{
			v.ui.viewport_status_owner = &pane.target_request.status;
			return previous.status;
		}
	}
	marker_scale: f32 = max(1, 3*pane.camera.distance*math.tan(f32(math.PI/8))/(0.08*f32(height/render_scale)));
	frustum: rendering.Renderer_Frustum = rendering.renderer_camera_frustum(camera_value(pane.camera), f32(width)/f32(height));
	started: time.Tick;
	if v.performance.diagnostic.state == .Collecting
	{
		started = performance_tick(&v.performance);
	}
	other_bytes: u64 = held-pane.renderer.bytes;
	status: scene.Status;
	if pane.publication_prepared == .Unavailable || pane.publication_filter != v.ui.filter ||
		pane.renderer.marker_scale != marker_scale || pane.renderer.frustum != frustum
	{
		pane.renderer.marker_scale, pane.renderer.frustum = marker_scale, frustum;
		rendering.renderer_part_roles(&pane.renderer, p);
		status = rendering.renderer_prepare(&pane.renderer, p, v.ui.filter, v.budget-min(other_bytes, v.budget));
	}
	pane.publication_prepared = .Unavailable;
	if status != .Ok
	{
		pane.prepare_status = status;
		if status == .Budget_Exceeded
		{
			required: u64 = other_bytes+pane.renderer.required_bytes;
			if replacement_bytes != 0
			{
				return viewport_target_budget_failure(v, pane, width, height, required);
			}
			if v.required_bytes != required || v.available_bytes != v.budget
			{
				viewer_budget_failure(v, required, v.budget);
			}
		}
		v.ui.viewport_status_owner = &pane.prepare_status;
		return status;
	}
	if v.performance.diagnostic.state == .Collecting
	{
		performance_end_stage(&v.performance, &v.performance.transform_upload, started);
	}
	if pane.renderer.mode == .Indirect && pane.renderer.indirect.phase == .Pending
	{
		return .Ok;
	}

	target: rl.RenderTexture = pane.texture;
	if replacement_bytes != 0
	{
		if v.performance.diagnostic.state == .Collecting
		{
			started = performance_tick(&v.performance);
		}
		target, status = viewport_target_create(width, height);
		if v.performance.diagnostic.state == .Collecting
		{
			performance_end_stage(&v.performance, &v.performance.target_prepare, started);
		}
		if status != .Ok
		{
			pane.target_request = {width=width, height=height, status=status};
			v.ui.viewport_status_owner = &pane.target_request.status;
			return status;
		}
	}
	status = viewport_draw_pane(v, pane, p, target, render_scale, timestep);
	if status != .Ok
	{
		v.ui.viewport_status_owner = nil;
		if replacement_bytes != 0
		{
			rl.UnloadRenderTexture(target);
		}
		else
		{
			pane.cached = .Unavailable;
		}
		return status;
	}

	old: rl.RenderTexture = pane.texture;
	pane.texture = target;
	if viewer_showcase(v) == .Available
	{
		showcase_stats_capture(v, pane, &p.frame);
	}
	pane.cached, pane.data_dirty = .Available, .Unavailable;
	pane.cached_camera, pane.cached_filter = pane.camera, v.ui.filter;
	if v.mode == .Live
	{
		pane.displayed_index = v.cursor.index;
	}
	viewport_prepare_accept(v, pane);
	if replacement_bytes != 0
	{
		viewport_target_accept(v, pane, width, height);
		if old.id != 0
		{
			rl.UnloadRenderTexture(old);
		}
		viewer_replay_budget(v);
	}
	return .Ok;
}

viewport_render :: proc(v: ^Viewer) -> scene.Status
{
	if v.mode == .Live && (v.live.state == .Failed || v.live.state == .Cleanup_Blocked)
	{
		return .Ok;
	}
	viewer_camera_direct(v);
	render_scale: i32 = viewport_render_scale(v);
	for side in 0 ..< min(v.count, v.ui.image_count)
	{
		pane: ^Pane = &v.panes[side];
		p: ^scene.Scene_Packet = packet(v, side);
		// failed topology admission retains the last complete rendered image
		if pane.renderer.geometry_count != len(p.geometries) || pane.renderer.entity_count != len(p.entities)
		{
			continue;
		}
		timestep: f32 = v.live.timestep if v.mode == .Live else pane.reader.metadata.timestep;
		status: scene.Status = viewport_render_pane(v, pane, p, v.ui.images[side], render_scale, timestep);
		if status != .Ok
		{
			v.cursor.playback, v.cursor.accumulator = .Paused, 0;
			v.ui.status = status;
			if pane.cached == .Unavailable || pane.texture.id == 0
			{
				return status;
			}
		}
	}
	return .Ok;
}

viewport_layout :: proc(v: ^Viewer)
{
	v.ui.image_count = v.count;
	if v.count == 0
	{
		return;
	}
	area: rl.Rectangle = v.ui.body;
	if v.count == 2
	{
		area.y += 56*v.ui.dpi;
		area.height = max(1, area.height-84*v.ui.dpi);
	}
	width: f32 = (area.width-8*v.ui.dpi*f32(v.count-1))/f32(v.count);
	for side in 0 ..< v.count
	{
		bounds: rl.Rectangle = {area.x+f32(side)*(width+8*v.ui.dpi), area.y, width, area.height};
		v.ui.images[side] = bounds;
		p: ^scene.Scene_Packet = packet(v, side);
		if v.panes[side].renderer.geometry_count != len(p.geometries) || v.panes[side].renderer.entity_count != len(p.entities)
		{
			continue;
		}
		mouse: rl.Vector2 = rl.GetMousePosition();
		if v.ui.input == .List && rl.CheckCollisionPointRec(mouse, bounds)
		{
			v.ui.hovered_pane = side;
			v.ui.input = .Scene;
			if rl.IsMouseButtonPressed(.LEFT) || rl.IsMouseButtonPressed(.RIGHT) || rl.IsMouseButtonPressed(.MIDDLE)
			{
				v.ui.focused_pane = side;
				if v.active_pane != side
				{
					v.active_pane = side;
					if v.mode == .Replay && v.synchronization == .Independent
					{
						v.cursor.index, v.cursor.count = v.panes[side].reader.selected, len(v.panes[side].reader.index);
						v.cursor.playback, v.cursor.accumulator = .Paused, 0;
					}
				}
				if v.ui.drag == .None
				{
					v.ui.drag_pane = side;
					if rl.IsMouseButtonPressed(.RIGHT)
					{
						v.ui.drag = .Look;
						v.ui.drag_button = .RIGHT;
						if rl.IsKeyDown(.LEFT_SHIFT) || rl.IsKeyDown(.RIGHT_SHIFT)
						{
							v.ui.drag = .Pan;
						}
					}
					else if rl.IsMouseButtonPressed(.LEFT) && (rl.IsKeyDown(.LEFT_ALT) || rl.IsKeyDown(.RIGHT_ALT))
					{
						v.ui.drag = .Orbit;
						v.ui.drag_button = .LEFT;
						v.ui.orbit_pivot = camera_orbit_pivot(v, side, mouse);
					}
					else if rl.IsMouseButtonPressed(.MIDDLE)
					{
						v.ui.drag = .Pan;
						v.ui.drag_button = .MIDDLE;
					}
				}
			}
		}
	}
	if v.ui.drag != .None && v.ui.input == .List
	{
		v.ui.input = .Scene;
	}
}

viewport_composite :: proc(v: ^Viewer)
{
	showcase: scene.Availability = viewer_showcase(v);
	if showcase == .Available && v.fxaa.state == .Uninitialized
	{
		viewport_fxaa_prepare(&v.fxaa);
	}
	for side in 0 ..< min(v.count, v.ui.image_count)
	{
		texture: rl.Texture = v.panes[side].texture.texture;
		if texture.id == 0
		{
			continue;
		}
		filtered: scene.Availability = .Available if showcase == .Available && v.fxaa.state == .Active else .Unavailable;
		if filtered == .Available
		{
			source_texel: rl.Vector2 = {1.0/f32(texture.width), 1.0/f32(texture.height)};
			rl.BeginShaderMode(v.fxaa.shader);
			rl.SetShaderValue(v.fxaa.shader, v.fxaa.texel_location, &source_texel, .VEC2);
		}
		rl.DrawTexturePro(texture, {0, 0, f32(texture.width), -f32(texture.height)}, v.ui.images[side], {}, 0, rl.WHITE);
		if filtered == .Available
		{
			rl.EndShaderMode();
		}
		if v.panes[side].renderer.presentation == .Citadel && showcase == .Unavailable
		{
			layout: Performance_UI_Layout = performance_ui_layout(&v.ui, v.ui.images[side], v.performance.snapshot.impact_available);
			performance_ui(v, side, layout);
		}
	}
}
