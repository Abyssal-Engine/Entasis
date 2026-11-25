package physics_visuals

import "core:fmt"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import moving_front "entasis_examples:showcases/destruction_moving_front"

@(test)
visual_input_front_structure :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	assembly: assets.Fracture_Assembly;
	defer testing.expect_value(t, assets.fracture_assembly_destroy(&assembly), physics.Status.Ok);
	stones: [4]assets.Fracture_Stone = {
		assets.fracture_stone_box(-0.55, 0.55, 0, 0.4, -0.55, 0.55, .World),
		assets.fracture_stone_box(-0.38, 0.38, 0.4, 1.35, -0.43, 0.43),
		assets.fracture_stone_box(-0.62, 0, 1.35, 1.80, -0.55, 0.55),
		assets.fracture_stone_box(0, 0.62, 1.35, 1.80, -0.55, 0.55),
	};
	if !testing.expect_value(t, assets.fracture_assembly_create(&assembly, &ctx, stones[:], 14), physics.Status.Ok)
	{
		return;
	}
	canonical: assets.Fracture_Impact;
	canonical_load: f32;
	for transform in 0 ..< 3
	{
		owner: moving_front.Case;
		defer testing.expect_value(t, moving_front.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, moving_front.case_create(&owner), physics.Status.Ok)
		{
			return;
		}
		frame: physics.Rigid_Pose = visual_input_fixture_pose(transform);
		frame.position = physics.rigid_pose_transform({0, 5, 3}, frame);
		root, created := destruction.session_create_compound(&owner.session,
			{asset=&assembly.asset, interfaces=assets.fracture_assembly_interfaces(&assembly), pose=frame,
				material=physics.material_default(), activity=physics.body_activity(0.01, 64), application=1}, pose_frame=.Asset_Origin);
		if !testing.expect_value(t, created, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, assets.fracture_live_reserve(&owner.live, &owner.world_pool, owner.token_count+1), physics.Status.Ok)
		{
			return;
		}
		body, read := destruction.session_body(&owner.session, root);
		if !testing.expect_value(t, read, destruction.Session_Status.Ok)
		{
			return;
		}
		owner.tokens[owner.token_count], owner.body_handles[owner.token_count], owner.token_sources[owner.token_count] = root, body, 0;
		owner.token_count += 1;
		commands: [assets.FRACTURE_JOINT_CAPACITY]destruction.Session_Damage;
		initial, initial_status := visual_input_fixture_bearing(&owner, root, commands[:]);
		if !testing.expect_value(t, initial_status, physics.Status.Ok) || !testing.expect_value(t, initial, 0)
		{
			return;
		}
		untouched: Visual_Untouched_Pair;
		defer visual_untouched_pair_release(&untouched);
		captured: physics.Status = visual_untouched_pair_capture(t, &owner.session, root, {2, 3}, &untouched, damage_fraction=0.25);
		if !testing.expect_value(t, captured, physics.Status.Ok)
		{
			return;
		}
		impact, cut := visual_input_front_structure_cut(t, &owner, body, frame);
		if !testing.expect_value(t, cut, physics.Status.Ok)
		{
			return;
		}
		if transform == 0
		{
			canonical = impact;
		}
		else
		{
			visual_input_match_impact(t, &canonical, &impact);
		}
		bearing, load := visual_input_front_structure_release(t, &owner, commands[:]);
		if !testing.expect_value(t, bearing, physics.Status.Ok) ||
			!testing.expect_value(t, visual_untouched_pair_match(t, &owner.session,
				owner.tokens[:owner.token_count], &untouched), physics.Status.Ok)
		{
			return;
		}
		if transform == 0
		{
			canonical_load = load;
		}
		else
		{
			testing.expectf(t, abs(load-canonical_load) < 0.0001, "Front transform=%d released load=%g expected=%g", transform, load, canonical_load);
		}
	}
}

visual_input_fixture_bearing :: proc(owner: ^moving_front.Case, token: destruction.Fracture_Token,
	commands: []destruction.Session_Damage) -> (int, physics.Status)
{
	view, read := destruction.session_component_view(&owner.session, token);
	if read != .Ok
	{
		return 0, assets.fracture_session_status(read);
	}
	authored: [4]assets.Bearing_Role = {.Foot, .Pier, .Load, .Load};
	roles: [assets.FRACTURE_STONE_CAPACITY]assets.Bearing_Role;
	for member in view.geometry.members
	{
		roles[int(member)] = authored[int(view.geometry.authored_chunk_ids[int(member)])];
	}
	return assets.fracture_bearing_damage(&view, roles[:len(view.geometry.asset.chunks)], 0.64, commands, &owner.world_pool);
}

visual_input_front_structure_cut :: proc(t: ^testing.T, owner: ^moving_front.Case, body: physics.Body_Handle,
	frame: physics.Rigid_Pose) -> (assets.Fracture_Impact, physics.Status)
{
	point: physics.Vector3 = physics.rigid_pose_transform({-2, 0.72, -0.14}, frame);
	direction: physics.Vector3 = vectors.quaternion_transform({1, 0, 0}, frame.orientation);
	target: physics.Body_Handle = body;
	sweep, found := physics.sweep_closest(&owner.world, owner.tool_shape, physics.pose(point, frame.orientation), physics.velocity(direction), 3,
		{allow=visual_input_stock_body, user_context=&target});
	if !testing.expect_value(t, found, physics.Status.Ok) ||
		!testing.expect_value(t, sweep.sweep.child_a, i32(moving_front.BREAKER_HEAD_CHILD))
	{
		return {}, .Invalid_Description;
	}
	contact, routed := moving_front.case_breaker_contact(owner, sweep);
	state, read := physics.body_get(&owner.world, body);
	geometry, geometry_status := destruction.session_geometry(&owner.session, contact.token);
	if !testing.expect_value(t, routed, physics.Status.Ok) || !testing.expect_value(t, contact.origin, destruction.Chunk_ID(1)) ||
		!testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, geometry_status, destruction.Session_Status.Ok)
	{
		return {}, .Invalid_Description;
	}
	impact, envelope := assets.fracture_impact(geometry, contact.member, state.pose,
		sweep.sweep.location, sweep.sweep.normal, direction, 0.73, 0.46, 1.01);
	if !testing.expect_value(t, envelope, physics.Status.Ok)
	{
		return {}, envelope;
	}
	if !testing.expect_value(t, assets.fracture_publication_reserve(&owner.live, &owner.world, &owner.world_pool,
		&owner.session, &owner.description, impact.plane_count+impact.site_count, nil), physics.Status.Ok)
	{
		return {}, .Capacity_Missing;
	}
	_, submission := destruction.session_submit_member_fracture(&owner.session, contact.token,
		{chunk=contact.member, planes=impact.planes[:impact.plane_count], interior_sites=impact.interior_sites[:impact.site_count],
			plane_id=owner.session.sequence+1, cohesion_strength_per_area=32}, assets.MEMBER_FRACTURE_LIMITS);
	if !testing.expect_value(t, submission, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, assets.fracture_accept(&owner.session, nil, nil), physics.Status.Ok)
	{
		return {}, .Invalid_Description;
	}
	change: destruction.Session_Change = destruction.session_changes(&owner.session)[0];
	if !testing.expect(t, len(change.fracture_chips) > 0)
	{
		return {}, .Invalid_Description;
	}
	return impact, moving_front.case_publish(owner, change);
}

visual_input_front_structure_release :: proc(t: ^testing.T, owner: ^moving_front.Case,
	commands: []destruction.Session_Damage) -> (physics.Status, f32)
{
	for token, index in owner.tokens[:owner.token_count]
	{
		geometry, read := destruction.session_geometry(&owner.session, token);
		body, body_status := physics.body_get(&owner.world, owner.body_handles[index]);
		if !testing.expect_value(t, read, destruction.Session_Status.Ok) || !testing.expect_value(t, body_status, physics.Status.Ok)
		{
			return .Invalid_Description, 0;
		}
		if geometry.application != 1 || body.local_inertia.inverse_mass > 0
		{
			continue;
		}
		count, evaluated := visual_input_fixture_bearing(owner, token, commands);
		if !testing.expect_value(t, evaluated, physics.Status.Ok) || !testing.expect(t, count > 0)
		{
			return .Invalid_Description, 0;
		}
		_, queued := destruction.session_submit_damage(&owner.session, token, commands[:count]);
		if !testing.expect_value(t, queued, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, assets.fracture_accept(&owner.session, nil, nil), physics.Status.Ok)
		{
			return .Invalid_Description, 0;
		}
		change: destruction.Session_Change = destruction.session_changes(&owner.session)[0];
		load: f32;
		for child, fragment in change.children
		{
			released_body, body_read := physics.body_get(&owner.world, change.output.fragments[fragment].body);
			if !testing.expect_value(t, body_read, physics.Status.Ok)
			{
				return .Invalid_Description, 0;
			}
			if released_body.local_inertia.inverse_mass == 0
			{
				continue;
			}
			released, status := destruction.session_geometry(&owner.session, child);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return .Invalid_Description, 0;
			}
			for member in released.members
			{
				if released.authored_chunk_ids[int(member)] >= 2
				{
					load += released.asset.chunks[int(member)].mass;
				}
			}
		}
		if !testing.expect(t, load > 0)
		{
			return .Invalid_Description, 0;
		}
		return moving_front.case_publish(owner, change), load;
	}
	fmt.eprintln("Front fixture lost its supported component during its initial cut");
	testing.fail(t);
	return .Invalid_Description, 0;
}
