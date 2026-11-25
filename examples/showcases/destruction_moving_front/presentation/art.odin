package destruction_moving_front_presentation

import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"

PALETTE :: presentation.Palette{{0.33, 0.38, 0.45, 1}, {0.20, 0.25, 0.31, 1}, {0.44, 0.49, 0.55, 1},
	{0.53, 0.40, 0.31, 1}, {0.21, 0.24, 0.27, 1}, {0.70, 0.49, 0.27, 1}};
LIGHT :: scene.Vec3{-0.75, 1, -0.66};
ATMOSPHERE :: f32(1);
SKY_TOP :: presentation.Color{23, 35, 50, 255};
SKY_BOTTOM :: presentation.Color{51, 65, 74, 255};

exterior_dressing :: proc(origin: int) -> observation.Fracture_Dressing
{
	if origin >= 33 && origin < 42
	{
		return {stone=0, joint=1, bevel=2, joint_width=0.031, bevel_width=0.057, trim_width=0.037};
	}
	if origin >= 12 && origin < 33 && (origin-12)%7 == 3
	{
		return {stone=2, joint=1, bevel=0, joint_width=0.033, bevel_width=0.045};
	}
	return {stone=0, joint=1, bevel=2, joint_width=0.031, bevel_width=0.05};
}

fit :: proc(aspect: f32) -> presentation.Camera
{
	target, position: scene.Vec3 = {-0.8, 2.17, 0.15}, {-5.6, 5.9, -17.3};
	return presentation.fixed_camera_fit(target, position, aspect);
}
