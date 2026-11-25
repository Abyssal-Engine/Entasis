package physics_visuals

import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import scene "entasis_tools:physics/scene"
import scenarios "entasis_tools:physics/scenarios"

visual_breach_struck_face :: proc(t: ^testing.T) -> physics.Status
{
	aims: [2]Visual_Breach_Rim = {
		{{0, 2.1, -assets.VAULT_HALF_DEPTH}, {0.6, 0, 0.8}, {1, 0, 0}},
		{{0, 2.1, -assets.VAULT_HALF_DEPTH}, {0, 0.6, 0.8}, {0, 1, 0}},
	};
	for aim, azimuth in aims
	{
		canonical: assets.Fracture_Impact;
		cavity: [3]f32;
		for transform in 0 ..< 3
		{
			owner: precision_breach.Case;
			defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
			if !testing.expect_value(t, precision_breach.case_create(&owner), physics.Status.Ok)
			{
				return .Invalid_Description;
			}
			frame: physics.Rigid_Pose = visual_input_fixture_pose(transform);
			root: physics.Body_Handle = owner.body_handles[0];
			state, read := physics.body_get(&owner.world, root);
			state.pose = physics.pose(physics.rigid_pose_transform(state.pose.position, frame), frame.orientation);
			if !testing.expect_value(t, read, physics.Status.Ok) ||
				!testing.expect_value(t, physics.body_set_pose(&owner.world, root, state.pose), physics.Status.Ok)
			{
				return .Invalid_Description;
			}
			origin: physics.Vector3 = vectors.vector3_subtract(aim.contact, vectors.vector3_scale(aim.direction, 2));
			direction: physics.Vector3 = vectors.quaternion_transform(aim.direction, frame.orientation);
			ray: physics.Ray = physics.ray(physics.rigid_pose_transform(origin, frame), direction, 4);
			filter: physics.Query_Filter = {include=physics.COLLIDABLE_KINEMATIC};
			hit, picked := physics.ray_cast_closest(&owner.world, ray, filter);
			geometry, geometry_status := destruction.session_geometry(&owner.session, owner.tokens[0]);
			if !testing.expect_value(t, picked, physics.Status.Ok) ||
				!testing.expect_value(t, geometry_status, destruction.Session_Status.Ok)
			{
				return .Invalid_Description;
			}
			member: destruction.Chunk_ID = geometry.members[int(hit.child_index)];
			if !testing.expect_value(t, geometry.authored_chunk_ids[int(member)], destruction.Chunk_ID(0)) ||
				!testing.expectf(t, abs(hit.t-2) < 0.00002, "rim azimuth=%d transform=%d entry t=%g", azimuth, transform, hit.t)
			{
				return .Invalid_Description;
			}
			impact, cooked := assets.fracture_impact(geometry, member, state.pose, hit.location, hit.normal,
				direction, 0.99, 0.98, 0.57, incident_depth=1);
			if !testing.expect_value(t, cooked, physics.Status.Ok)
			{
				return cooked;
			}
			contact: physics.Vector3 = vectors.vector3_subtract(aim.contact, geometry.local_center);
			visual_breach_expect_rim(t, &impact, contact, aim.direction, aim.right);
			if transform == 0
			{
				canonical = impact;
			}
			else
			{
				visual_input_match_impact(t, &canonical, &impact);
			}
			untouched: Visual_Untouched_Pair;
			defer visual_untouched_pair_release(&untouched);
			if visual_untouched_pair_capture(t, &owner.session, owner.tokens[0], {39, 40}, &untouched, damage_fraction=0.25) != .Ok ||
				!testing.expect_value(t, precision_breach.case_hit(&owner, ray), physics.Status.Ok) ||
				!testing.expect(t, owner.last_action_chips >= 3) ||
				visual_untouched_pair_match(t, &owner.session, owner.tokens[:owner.token_count], &untouched) != .Ok
			{
				return .Invalid_Description;
			}
			visual_expect_runtime_caps(t, &owner.session, owner.tokens[:owner.token_count]);
			for distance, index in ([3]f32{-0.42, 0, 0.42})
			{
				probe: physics.Ray = ray;
				probe.origin = vectors.vector3_add(ray.origin, vectors.quaternion_transform(
					vectors.vector3_scale(aim.right, distance), frame.orientation));
				after, route := physics.ray_cast_closest(&owner.world, probe, filter);
				if !testing.expectf(t, route == .Ok || route == .Not_Found,
					"rim azimuth=%d transform=%d sample=%g status=%v", azimuth, transform, distance, route)
				{
					return route;
				}
				depth: f32 = after.t if route == .Ok else probe.maximum_t;
				if transform == 0
				{
					cavity[index] = depth;
				}
				else
				{
					testing.expectf(t, abs(cavity[index]-depth) < 0.001, "rim azimuth=%d transform=%d sample=%g t=%g expected=%g",
						azimuth, transform, distance, depth, cavity[index]);
				}
			}
		}
		testing.expectf(t, cavity[1] > 2.04, "rim azimuth=%d actual cavity depths=%v", azimuth, cavity);
	}
	return .Ok;
}

visual_breach_other_facets :: proc(t: ^testing.T)
{
	rays: [3]physics.Ray = {
		physics.ray({1.1, 2.10, 4}, {0, 0, -1}, 5),
		physics.ray({-6, 2.35, 0.56}, {1, 0, 0}, 6),
		physics.ray({-0.28, 7, 0.18}, {0, -1, 0}, 4),
	};
	for ray, facet in rays
	{
		owner: precision_breach.Case;
		defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, precision_breach.case_create(&owner), physics.Status.Ok)
		{
			return;
		}
		filter: physics.Query_Filter = {include=physics.COLLIDABLE_KINEMATIC};
		hit, picked := physics.ray_cast_closest(&owner.world, ray, filter);
		if !testing.expect_value(t, picked, physics.Status.Ok) ||
			!testing.expectf(t, vectors.vector3_dot(hit.normal, ray.direction) < -0.85, "Breach facet=%d normal=%v", facet, hit.normal)
		{
			return;
		}
		cut: physics.Status = precision_breach.case_hit(&owner, ray);
		if !testing.expectf(t, cut == .Ok && owner.last_action_chips > 0, "Breach facet=%d resulted in %v with %d chips",
			facet, cut, owner.last_action_chips)
		{
			return;
		}
		visual_expect_runtime_caps(t, &owner.session, owner.tokens[:owner.token_count]);
		after, route := physics.ray_cast_closest(&owner.world, ray, filter);
		testing.expectf(t, route == .Not_Found || (route == .Ok && after.t-hit.t > 0.05),
			"Breach facet=%d native depth before=%g after=%g status=%v", facet, hit.t, after.t, route);
	}
}

visual_breach_protected_picks :: proc(t: ^testing.T)
{
	owner: precision_breach.Case;
	defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, precision_breach.case_create(&owner), physics.Status.Ok)
	{
		return;
	}
	guide_ray: physics.Ray = physics.ray({precision_breach.PROBE_ORIGIN.x, 1.85, -2.69}, {0, -1, 0}, 1.2);
	guide, guide_status := physics.ray_cast_closest(&owner.world, guide_ray);
	guide_handle, guide_route := physics.collidable_static_handle(guide.collidable);
	testing.expect_value(t, guide_status, physics.Status.Ok);
	testing.expect_value(t, guide_route, physics.Status.Ok);
	testing.expect_value(t, guide_handle, owner.guide[0]);
	probe_origin: physics.Vector3 = precision_breach.PROBE_PARKED;
	probe_origin.z -= 0.60;
	probe_ray: physics.Ray = physics.ray(probe_origin, {0, 0, 1}, 1);
	probe, probe_status := physics.ray_cast_closest(&owner.world, probe_ray);
	probe_handle, probe_route := physics.collidable_body_handle(probe.collidable);
	testing.expect_value(t, probe_status, physics.Status.Ok);
	testing.expect_value(t, probe_route, physics.Status.Ok);
	testing.expect_value(t, probe_handle, owner.probe_body);
	base_ray: physics.Ray = precision_breach.case_target_ray(0.60, 0.2);
	base, picked := physics.ray_cast_closest(&owner.world, base_ray, {include=physics.COLLIDABLE_KINEMATIC});
	geometry, read := destruction.session_geometry(&owner.session, owner.tokens[0]);
	if !testing.expect_value(t, picked, physics.Status.Ok) || !testing.expect_value(t, read, destruction.Session_Status.Ok)
	{
		return;
	}
	testing.expect_value(t, geometry.asset.chunks[int(geometry.members[int(base.child_index)])].anchor, destruction.Chunk_Anchor.World);
	for ray in ([3]physics.Ray{guide_ray, probe_ray, base_ray})
	{
		testing.expect_value(t, precision_breach.case_hit(&owner, ray), physics.Status.Not_Found);
	}
	testing.expect_value(t, owner.member_fracture_count, 0);
}

visual_input_breach_material_stop :: proc(t: ^testing.T)
{
	ctx: cooking.Cooking_Context;
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, cooking.cooking_context_destroy(&ctx), physics.Status.Ok);
	stock: assets.Fracture_Assembly;
	defer testing.expect_value(t, assets.fracture_assembly_destroy(&stock), physics.Status.Ok);
	stone: [1]assets.Fracture_Stone = {assets.fracture_stone_box(-0.035, 0.035, -0.21, 0.21, -0.25, 0.25)};
	s: scenarios.Session;
	if !testing.expect_value(t, assets.fracture_assembly_create(&stock, &ctx, stone[:], 14), physics.Status.Ok) ||
		visual_input_open(t, &s, .Destruction_Precision_Breach) != .Ok
	{
		return;
	}
	defer testing.expect_value(t, scenarios.session_destroy(&s), scene.Status.Ok);
	owner: ^precision_breach.Case = s.owner.(^precision_breach.Case);
	token, route := destruction.session_create_compound(&owner.session,
		{asset=&stock.asset, pose=physics.pose({4, precision_breach.PROBE_CHANNEL_Y, -1.4}), material=physics.material_default()});
	if !testing.expect_value(t, route, destruction.Session_Status.Ok) || !testing.expect_value(t,
		assets.fracture_live_reserve(&owner.live, &owner.world_pool, owner.token_count+1), physics.Status.Ok)
	{
		return;
	}
	body, read := destruction.session_body(&owner.session, token);
	before, status := physics.body_get(&owner.world, body);
	if !testing.expect_value(t, read, destruction.Session_Status.Ok) || !testing.expect_value(t, status, physics.Status.Ok)
	{
		return;
	}
	index: int = owner.token_count;
	owner.tokens[index], owner.body_handles[index], owner.token_sources[index] = token, body, 0;
	owner.token_count += 1;
	ray := precision_breach.case_target_ray(4);
	hit, picked := physics.ray_cast_closest(&owner.world, ray, {allow=precision_breach.case_pick_masonry, user_context=owner});
	target, mapped := physics.collidable_body_handle(hit.collidable);
	if !testing.expectf(t, picked == .Ok && mapped == .Ok && target == body,
		"material control ray=%v position=%v hit=%v status=%v", ray, before.pose.position, hit, picked)
	{
		return;
	}
	refused := scenarios.session_breach_hit(&s, ray);
	after, actual := physics.body_get(&owner.world, body);
	testing.expect_value(t, refused, scene.Status.End);
	stop := scenarios.session_showcase_stop(&s);
	testing.expectf(t, stop == .Material_Limit, "thin stock stop=%v requests=%d no_cuts=%d sequence=%d hit=%v",
		stop, owner.member_fracture_count, owner.no_cut_count, owner.session.sequence, hit);
	testing.expect_value(t, actual, physics.Status.Ok);
	testing.expect_value(t, after, before);
	testing.expect_value(t, owner.topology_revision, u32(0));
	testing.expect_value(t, owner.operation_count, 0);
	testing.expect_value(t, owner.numerical_refusal_count, 0);
	testing.expect(t, !destruction.session_has_outstanding_requests(&owner.session));
	if !testing.expect_value(t, destruction.session_unregister(&owner.session, token), destruction.Session_Status.Ok)
	{
		return;
	}
	owner.token_count = index;
	testing.expect_value(t, scenarios.session_breach_hit(&s, precision_breach.case_target_ray()), scene.Status.Ok);
	testing.expect_value(t, owner.operation_count, 1);
	testing.expect(t, owner.last_action_chips > 0);
}
