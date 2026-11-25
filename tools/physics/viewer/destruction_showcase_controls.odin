package physics_viewer

import moving_front_art "entasis_examples:showcases/destruction_moving_front/presentation"
import precision_breach_art "entasis_examples:showcases/destruction_precision_breach/presentation"
import blast_cover_art "entasis_examples:showcases/destruction_blast_cover/presentation"
import showcase_art "entasis_tools:physics/presentation"
import rl "vendor:raylib"
import physics "entasis:physics"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

destruction_showcase_input :: proc(v: ^Viewer)
{
	if v.mode != .Live || v.live.recipe.input != .Live ||
		destruction_showcase_presentation(v.panes[0].renderer.presentation) != .Available ||
		!rl.IsWindowFocused() ||
		rl.IsKeyDown(.LEFT_ALT) || rl.IsKeyDown(.RIGHT_ALT) || !rl.IsMouseButtonPressed(.LEFT)
	{
		return;
	}
	destruction_showcase_press(v, rl.GetMousePosition());
}

destruction_showcase_press :: proc(v: ^Viewer, pointer: rl.Vector2)
{
	pane: ^Pane = &v.panes[0];
	source: Viewport_Pick_Source = .Displayed if pane.renderer.presentation == .Connectivity else .Current;
	if v.ui.input != .Scene || v.ui.drag != .None || viewport_positional_ready(v, source) == .Unavailable
	{
		return;
	}
	camera: Camera = pane.cached_camera if source == .Displayed else pane.camera;
	ray: physics.Ray = destruction_showcase_pointer_ray(v.ui.images[0], camera, pointer);
	status: scene.Status = destruction_showcase_pick(v, ray, camera);
	if source == .Displayed
	{
		v.connectivity.shot_blocked = .Available if status == .End else .Unavailable;
		if status == .Ok
		{
			v.connectivity.cue = .Unavailable;
		}
	}
	v.ui.status = .Ok if status == .End else status;
}

destruction_showcase_pointer_ray :: proc(bounds: rl.Rectangle, camera: Camera, pointer: rl.Vector2) -> physics.Ray
{
	value: rl.Ray = rl.GetScreenToWorldRayEx(pointer-rl.Vector2{bounds.x, bounds.y}, camera_value(camera), i32(bounds.width), i32(bounds.height));
	return {origin={value.position.x, value.position.y, value.position.z},
		direction={value.direction.x, value.direction.y, value.direction.z}, maximum_t=1000};
}

destruction_showcase_pick :: proc(v: ^Viewer, ray: physics.Ray, camera: Camera) -> scene.Status
{
	if v.panes[0].prepare_status != .Ok
	{
		return v.ui.status if v.ui.status != .Ok else v.panes[0].prepare_status;
	}
	v.ui.viewport_status_owner = nil;
	spare: u64;
	status: scene.Status = viewer_live_observation_budget(v, &spare);
	if status != .Ok
	{
		return status;
	}
	denial: scenarios.Step_Budget_Denial;
	#partial switch v.panes[0].renderer.presentation
	{
	case .Connectivity:
		view: rl.Camera3D = camera_value(camera);
		forward: rl.Vector3 = rl.Vector3Normalize(view.target-view.position);
		direction: rl.Vector3 = {ray.direction.x, ray.direction.y, ray.direction.z};
		focus_distance: f32 = camera.distance/rl.Vector3DotProduct(direction, forward);
		status = scenarios.session_connectivity_launch(v.live, ray, focus_distance, spare, &denial);
	case .Blast_Cover: status = scenarios.session_blast_place(v.live, ray);
	case .Moving_Front: status = scenarios.session_front_place(v.live, ray, spare, &denial);
	case .Precision_Breach: status = scenarios.session_breach_hit(v.live, ray, spare, &denial);
	case: return .Unsupported;
	}
	return viewer_live_publish(v, status, denial);
}

destruction_showcase_mode :: proc(v: ^Viewer, input: scene.Input_Mode)
{
	recipe: scenarios.Recipe = showcase_recipe_input(v.live.recipe, input);
	v.ui.status = open_live(v, recipe);
	if v.ui.status == .Ok && input == .Scripted
	{
		v.cursor.playback = .Running;
	}
}

showcase_action_labels :: proc(presentation: showcase_art.Showcase) -> [3]cstring
{
	#partial switch presentation
	{
	case .Blast_Cover:
		return {blast_cover_art.BUTTONS[0].label, blast_cover_art.BUTTONS[1].label, blast_cover_art.BUTTONS[2].label};
	case .Moving_Front:
		return {moving_front_art.BUTTONS[0].label, moving_front_art.BUTTONS[1].label, moving_front_art.BUTTONS[2].label};
	case .Precision_Breach:
		return {precision_breach_art.BUTTON_LABEL, nil, nil};
	}
	return {};
}

destruction_showcase_actions :: proc(v: ^Viewer, bounds: [3]rl.Rectangle)
{
	if v.mode != .Live || v.live.recipe.input != .Live || v.panes[0].prepare_status != .Ok ||
		v.live.state == .Failed || v.live.state == .Cleanup_Blocked
	{
		return;
	}
	presentation: showcase_art.Showcase = v.panes[0].renderer.presentation;
	for label, index in showcase_action_labels(presentation)
	{
		if label == nil || !rl.GuiButton(bounds[index], label)
		{
			continue;
		}
		v.ui.status = destruction_showcase_action(v, presentation, index);
	}
}

destruction_showcase_action :: proc(v: ^Viewer, presentation: showcase_art.Showcase, index: int) -> scene.Status
{
	v.ui.viewport_status_owner = nil;
	status: scene.Status = scenarios.session_showcase_action_admit(v.live.state);
	if status != .Ok
	{
		return status;
	}
	spare: u64;
	status = viewer_live_observation_budget(v, &spare);
	if status != .Ok
	{
		return status;
	}
	denial: scenarios.Step_Budget_Denial;
	#partial switch presentation
	{
	case .Blast_Cover:
		buttons: [3]blast_cover_art.Button = blast_cover_art.BUTTONS;
		button: blast_cover_art.Button = buttons[index];
		switch button.action
		{
		case .Detonate: status = scenarios.session_blast_detonate(v.live, spare, &denial);
		case .Strength: status = scenarios.session_blast_strength(v.live, button.strength);
		}
	case .Moving_Front:
		buttons: [3]moving_front_art.Button = moving_front_art.BUTTONS;
		status = scenarios.session_moving_front_action(v.live, buttons[index].action, spare, &denial);
	case .Precision_Breach:
		status = scenarios.session_breach_test_opening(v.live, spare, &denial);
	case:
		return .Unsupported;
	}
	return viewer_live_publish(v, status, denial);
}

destruction_showcase_clear :: proc(v: ^Viewer) -> scene.Status
{
	v.ui.viewport_status_owner = nil;
	status: scene.Status = scenarios.session_showcase_action_admit(v.live.state);
	if status != .Ok
	{
		return status;
	}
	spare: u64;
	status = viewer_live_observation_budget(v, &spare);
	if status != .Ok
	{
		return status;
	}
	denial: scenarios.Step_Budget_Denial;
	status = scenarios.session_showcase_clear_rubble(v.live, spare, &denial);
	return viewer_live_publish(v, status, denial);
}
