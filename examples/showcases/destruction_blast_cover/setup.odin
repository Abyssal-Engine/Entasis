package destruction_blast_cover

import assets "entasis_examples:showcases/destruction_assets"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"

case_create :: proc(c: ^Case, workers: int = 1, budget_bytes: u64 = max(u64)) -> physics.Status
{
	if c.state != .Empty || workers < 1 || workers > 32
	{
		return .Invalid_Argument;
	}
	c.state, c.charge, c.strength = .Building, assets.COURTYARD_CHARGE, 20;
	context.allocator = assets.fracture_allocator_init(&c.allocator, context.allocator, budget_bytes);
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.ctx, context.allocator, 4096);
	if status == .Ok
	{
		status = assets.courtyard_screen_create(&c.assemblies[0], &c.ctx);
	}
	if status == .Ok
	{
		status = assets.courtyard_gatehouse_create(&c.assemblies[1], &c.ctx);
	}
	if status == .Ok
	{
		c.contact_policy = {material=physics.contact_material(1, 2, physics.spring_settings(120, 1))};
		status = assets.fracture_scene_init(&c.world, &c.world_pool, &c.dispatcher, &c.session, &c.description,
			&c.live, workers, SOURCE_COUNT, 1, budget_bytes, collision_parent_batch=2,
			narrow_callbacks=physics.narrow_policy_default(&c.contact_policy));
	}
	if status != .Ok
	{
		return status;
	}
	for position, source in assets.COURTYARD_POSITIONS
	{
		assembly: ^assets.Fracture_Assembly = &c.assemblies[min(source, 1)];
		session_status: destruction.Session_Status;
		c.tokens[source], session_status = destruction.session_create_compound(&c.session,
			{asset=&assembly.asset, interfaces=assets.fracture_assembly_interfaces(assembly), pose=physics.pose(position),
				material=physics.material_default(), activity=physics.body_activity(0.01, 64), application=u64(source)}, pose_frame=.Asset_Origin);
		if session_status != .Ok
		{
			return assets.fracture_session_status(session_status);
		}
		c.token_sources[source] = source;
		c.body_handles[source], _ = destruction.session_body(&c.session, c.tokens[source]);
		c.token_count += 1;
	}
	c.initial_decks, status = case_decks(c);
	if status != .Ok
	{
		return status;
	}
	floor: physics.Shape_Handle;
	floor, status = physics.shape_add(&c.world, physics.box(19, 1, 17));
	if status == .Ok
	{
		_, status = physics.static_add(&c.world, physics.static_body(floor, physics.pose({0, -0.5, 1})), .None);
	}
	if status != .Ok
	{
		return status;
	}
	if case_storage_bytes(c) > budget_bytes
	{
		return .Capacity_Missing;
	}
	c.state = .Ready;
	return .Ok;
}
