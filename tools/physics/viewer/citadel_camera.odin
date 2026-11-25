package physics_viewer

import rendering "entasis_tools:physics/viewer/rendering"
import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"
import citadel "entasis_examples:showcases/destruction_citadel/presentation"

fitted_camera :: proc(fit: presentation.Camera, control: Camera_Control = .Free) -> Camera
{
	return {fit.target, fit.yaw, fit.pitch, fit.distance, control};
}

citadel_showcase :: proc(v: ^Viewer) -> scene.Availability
{
	return .Available if v.count == 1 && v.panes[0].renderer.presentation == .Citadel else .Unavailable;
}

camera_direct_citadel :: proc(pane: ^Pane, p: ^scene.Scene_Packet, timestep, aspect: f32)
{
	if pane.renderer.presentation != .Citadel || pane.camera.control != .Scripted
	{
		return;
	}
	r: ^rendering.Renderer = &pane.renderer;
	minimum, maximum: scene.Vec3 = r.subject_minimum, r.subject_maximum;
	observation: presentation.Impact_Effect_Observation = presentation.impact_effect_observe(p, timestep);
	if observation.impact == .Available
	{
		minimum, maximum = rendering.visible_bounds(p, r, {});
	}
	pane.camera = fitted_camera(citadel.direct(p, r.subject_minimum, r.subject_maximum, minimum, maximum, observation, aspect), .Scripted);
}
