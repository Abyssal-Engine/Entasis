package destruction_blast_cover_presentation

import observation "entasis_tools:physics/observation"
import scene "entasis_tools:physics/scene"
import presentation "entasis_tools:physics/presentation"

PALETTE :: presentation.Palette{{0.30, 0.36, 0.43, 1}, {0.20, 0.26, 0.32, 1}, {0.43, 0.48, 0.54, 1},
	{0.54, 0.40, 0.30, 1}, {0.17, 0.23, 0.29, 1}, {0.72, 0.50, 0.26, 1}};
LIGHT :: scene.Vec3{0.52, 1, -0.72};
ATMOSPHERE :: f32(1);
SKY_TOP :: presentation.Color{21, 33, 48, 255};
SKY_BOTTOM :: presentation.Color{49, 65, 75, 255};

exterior_dressing :: proc(origin: int, source: u64) -> observation.Fracture_Dressing
{
	if source == 0
	{
		return {stone=4, joint=1, bevel=0, joint_width=0.023, bevel_width=0.03};
	}
	if origin >= 13 && origin < 16
	{
		return {stone=0, joint=1, bevel=2, joint_width=0.024, bevel_width=0.045, trim_width=0.031};
	}
	if origin == 9
	{
		return {stone=2, joint=1, bevel=0, joint_width=0.026, bevel_width=0.033};
	}
	return {stone=0, joint=1, bevel=2, joint_width=0.027, bevel_width=0.036};
}

fit :: proc(aspect: f32) -> presentation.Camera
{
	target, position: scene.Vec3 = {0, 2.5, 1.3}, {-4.2, 8.6, -13.6};
	return presentation.fixed_camera_fit(target, position, aspect);
}
