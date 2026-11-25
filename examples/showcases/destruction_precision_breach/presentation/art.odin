package destruction_precision_breach_presentation

import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"

PALETTE :: presentation.Palette{{0.30, 0.36, 0.43, 1}, {0.20, 0.26, 0.32, 1}, {0.43, 0.48, 0.54, 1},
	{0.53, 0.40, 0.31, 1}, {0.16, 0.20, 0.24, 1}, {0.74, 0.51, 0.27, 1}};
LIGHT :: scene.Vec3{-0.52, 1, -0.69};
ATMOSPHERE :: f32(1);
SKY_TOP :: presentation.Color{18, 29, 44, 255};
SKY_BOTTOM :: presentation.Color{40, 57, 70, 255};

exterior_dressing :: proc(origin: int) -> observation.Fracture_Dressing
{
	if origin == 0
	{
		return {stone=0, joint=1, bevel=2, joint_width=0.031, bevel_width=0.044};
	}
	if origin >= 27 && origin < 33
	{
		return {stone=0, joint=1, bevel=2, joint_width=0.018, bevel_width=0.028, trim_width=0.024};
	}
	if origin >= 15 && origin < 27
	{
		return {stone=2, joint=1, bevel=0, joint_width=0.023, bevel_width=0.033};
	}
	return {stone=0, joint=1, bevel=2, joint_width=0.024, bevel_width=0.038};
}

fit :: proc(aspect: f32) -> presentation.Camera
{
	target, position: scene.Vec3 = {0, 2.22, 0.18}, {-4.2, 4.5, -9.45};
	return presentation.fixed_camera_fit(target, position, aspect);
}
