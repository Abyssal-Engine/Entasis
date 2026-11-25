package physics_viewer

import art "entasis_examples:showcases/destruction_connectivity/presentation"
import rl "vendor:raylib"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

Connectivity_Interaction :: struct
{
	impacts: int,
	target, cue_target: scenarios.Connectivity_Target,
	aim, cue: scene.Availability,
	pointer: rl.Vector2,
	cue_elapsed: f32,
	shot_blocked: scene.Availability,
}

connectivity_interaction_update :: proc(v: ^Viewer, elapsed: f32)
{
	if v.mode != .Live || v.panes[0].renderer.presentation != .Connectivity
	{
		v.connectivity = {};
		return;
	}
	interaction: ^Connectivity_Interaction = &v.connectivity;
	interaction.aim = .Unavailable;
	interaction.target = {};
	if viewport_positional_ready(v, .Displayed) == .Unavailable
	{
		interaction.cue = .Unavailable;
		return;
	}
	if interaction.cue == .Available
	{
		interaction.cue_elapsed += elapsed;
		if interaction.cue_elapsed >= art.CUE_SECONDS
		{
			interaction.cue = .Unavailable;
		}
	}
	state: scenarios.Connectivity_State;
	status: scene.Status;
	state, status = scenarios.session_connectivity_state(v.live);
	if status != .Ok
	{
		v.ui.status, v.ui.viewport_status_owner = status, nil;
		v.connectivity = {};
		return;
	}
	if state.impacts != interaction.impacts
	{
		interaction.impacts = state.impacts;
		interaction.cue_target = state.last_hit;
		interaction.cue, interaction.cue_elapsed = .Available, 0;
	}
	if viewport_positional_ready(v) == .Unavailable
	{
		interaction.cue = .Unavailable;
		return;
	}
	if v.live.recipe.input != .Live
	{
		return;
	}
	if v.ui.input != .Scene || v.ui.drag != .None || !rl.IsWindowFocused() ||
		rl.IsKeyDown(.LEFT_ALT) || rl.IsKeyDown(.RIGHT_ALT)
	{
		return;
	}
	interaction.aim = .Available;
	interaction.pointer = rl.GetMousePosition();
	ray: physics.Ray = destruction_showcase_pointer_ray(v.ui.images[0], v.panes[0].camera, interaction.pointer);
	interaction.target, status = scenarios.session_connectivity_target(v.live, ray);
	if status == .End
	{
		interaction.target = {};
	}
	else if status != .Ok
	{
		v.ui.status, v.ui.viewport_status_owner = status, nil;
		v.connectivity = {};
	}
}

connectivity_interaction_draw :: proc(v: ^Viewer)
{
	if v.mode != .Live || v.panes[0].renderer.presentation != .Connectivity
	{
		return;
	}
	interaction: ^Connectivity_Interaction = &v.connectivity;
	if interaction.aim == .Unavailable && interaction.cue == .Unavailable
	{
		return;
	}
	bounds: rl.Rectangle = v.ui.images[0];
	camera: rl.Camera3D = camera_value(v.panes[0].camera);
	forward: rl.Vector3 = rl.Vector3Normalize(camera.target-camera.position);
	layout: ^Showcase_UI_Layout = &v.ui.showcase_layout;
	d: f32 = layout.scale;
	rl.BeginScissorMode(i32(bounds.x), i32(bounds.y), i32(bounds.width), i32(bounds.height));
	defer rl.EndScissorMode();
	if interaction.aim == .Available
	{
		color: rl.Color = rl.Color(art.aim_color(interaction.target.state));
		point: rl.Vector2 = interaction.pointer;
		rl.DrawCircleLines(i32(point.x), i32(point.y), art.AIM_RING_RADIUS*d, color);
		rl.DrawCircleV(point, art.AIM_POINT_RADIUS*d, color);
	}
	if interaction.cue == .Available
	{
		world: rl.Vector3 = {interaction.cue_target.point.x, interaction.cue_target.point.y, interaction.cue_target.point.z};
		if rl.Vector3DotProduct(world-camera.position, forward) > 0
		{
			point: rl.Vector2 = rl.GetWorldToScreenEx(world, camera, i32(bounds.width), i32(bounds.height))+rl.Vector2{bounds.x, bounds.y};
			cue := art.cue_marker(interaction.cue_elapsed);
			rl.DrawCircleLines(i32(point.x), i32(point.y), cue.radius*d, rl.Color(cue.color));
		}
	}
}

connectivity_target_ui :: proc(v: ^Viewer, bounds: rl.Rectangle, scale: f32)
{
	buffer: [128]u8;
	text: string = art.target_text(v.connectivity.target, buffer[:]);
	performance_ui_text(&v.ui, bounds, 13*scale, SHOWCASE_MUTED, .Left, "%s", text);
}
