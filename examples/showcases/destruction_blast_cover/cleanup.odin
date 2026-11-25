package destruction_blast_cover

import assets "entasis_examples:showcases/destruction_assets"
import cooking "entasis:cooking"
import memory "entasis:memory"
import physics "entasis:physics"

case_destroy :: proc(c: ^Case) -> physics.Status
{
	if c.state == .Empty
	{
		return .Ok;
	}
	if c.contacts.memory != nil && memory.buffer_pool_return(&c.world_pool, &c.contacts) != .Ok
	{
		return .Shape_In_Use;
	}
	status: physics.Status = assets.fracture_scene_destroy(&c.world, &c.world_pool, &c.session, &c.dispatcher, &c.live);
	if status != .Ok
	{
		return status;
	}
	for &assembly in c.assemblies
	{
		status = assets.fracture_assembly_destroy(&assembly);
		if status != .Ok
		{
			return status;
		}
	}
	if c.ctx.state == .Ready && cooking.cooking_context_destroy(&c.ctx) != .Ok
	{
		return .Shape_In_Use;
	}
	c^ = {};
	return .Ok;
}
