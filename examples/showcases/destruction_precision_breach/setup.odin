package destruction_precision_breach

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
	c.state = .Building;
	context.allocator = assets.fracture_allocator_init(&c.allocator, context.allocator, budget_bytes);
	status: physics.Status = cooking.cooking_context_init_with_allocator(&c.ctx, context.allocator, 4096);
	if status == .Ok
	{
		status = assets.vault_create(&c.assembly, &c.ctx);
	}
	if status == .Ok
	{
		c.contact_policy = {material=physics.contact_material(1, 2, physics.spring_settings(120, 1))};
		status = assets.fracture_scene_init(&c.world, &c.world_pool, &c.dispatcher, &c.session, &c.description,
			&c.live, workers, assets.VAULT_MEMBERS+1, 3, budget_bytes,
			narrow_callbacks=physics.narrow_policy_default(&c.contact_policy));
	}
	if status != .Ok
	{
		return status;
	}
	session_status: destruction.Session_Status;
	c.tokens[0], session_status = destruction.session_create_compound(&c.session,
		{asset=&c.assembly.asset, interfaces=assets.fracture_assembly_interfaces(&c.assembly), pose=physics.pose(),
			material=physics.material_default(), activity=physics.body_activity(0.01, 64)}, pose_frame=.Asset_Origin);
	if session_status != .Ok
	{
		return assets.fracture_session_status(session_status);
	}
	c.body_handles[0], _ = destruction.session_body(&c.session, c.tokens[0]);
	c.token_count = 1;
	status = case_create_probe(c);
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

case_create_probe :: proc(c: ^Case) -> physics.Status
{
	floor: physics.Shape_Handle;
	status: physics.Status;
	floor, status = physics.shape_add(&c.world, physics.box(16, 1, 18));
	if status == .Ok
	{
		_, status = physics.static_add(&c.world, physics.static_body(floor, physics.pose({0, -0.5, 0})), .None);
	}
	if status != .Ok
	{
		return status;
	}
	guide_top :: f32(1.12);
	guide_dimensions: [2]physics.Vector3 = {{0.24, 0.085, 1.28}, {0.30, guide_top-0.085, 0.24}};
	guide_positions: [2]physics.Vector3 = {{PROBE_ORIGIN.x, guide_top-0.0425, -2.65}, {PROBE_ORIGIN.x, 0.5*(guide_top-0.085), -3.14}};
	for size, index in guide_dimensions
	{
		guide: physics.Shape_Handle;
		guide, status = physics.shape_add(&c.world, physics.box(size.x, size.y, size.z));
		if status == .Ok
		{
			c.guide[index], status = physics.static_add(&c.world, physics.static_body(guide, physics.pose(guide_positions[index])), .None);
		}
		if status != .Ok
		{
			return status;
		}
	}
	shape: physics.Shape_Handle;
	shape, status = physics.shape_add(&c.world, physics.sphere(PROBE_RADIUS));
	if status != .Ok
	{
		return status;
	}
	inertia: physics.Body_Inertia;
	inertia, status = physics.shape_inertia(physics.sphere(PROBE_RADIUS), PROBE_MASS);
	if status != .Ok
	{
		return status;
	}
	probe: physics.Body_Description = physics.body_dynamic(shape, inertia, physics.pose(PROBE_PARKED));
	probe.collidable = physics.collidable(shape, physics.ccd_continuous());
	c.probe_body, status = physics.body_add(&c.world, probe);
	return status;
}
