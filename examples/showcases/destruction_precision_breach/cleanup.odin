package destruction_precision_breach

import assets "entasis_examples:showcases/destruction_assets"
import cooking "entasis:cooking"
import physics "entasis:physics"

case_destroy :: proc(c: ^Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	status: physics.Status = assets.fracture_scene_destroy(&c.world, &c.world_pool, &c.session, &c.dispatcher, &c.live);
	if status == .Ok
	{
		status = assets.fracture_assembly_destroy(&c.assembly);
	}
	if status != .Ok
	{
		return status;
	}
	if c.ctx.state == .Ready && cooking.cooking_context_destroy(&c.ctx) != .Ok
	{
		return .Shape_In_Use;
	}
	c^ = {};
	return .Ok;
}
