package physics_visuals

import "core:slice"
import "core:testing"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"

visual_breach_published_motion :: proc(t: ^testing.T, owner: ^precision_breach.Case, parent: physics.Body_State,
	impact: ^assets.Fracture_Impact, normals: [2]physics.Vector3, untouched: []destruction.Fracture_Token,
) -> (largest: destruction.Fracture_Token, counts: [2]int, retained: int)
{
	first: [2]physics.Body_State;
	largest_mass: f32;
	for token, index in owner.tokens[:owner.token_count]
	{
		if slice.contains(untouched, token)
		{
			continue;
		}
		state, read := physics.body_get(&owner.world, owner.body_handles[index]);
		geometry, mapped := destruction.session_geometry(&owner.session, token);
		if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, mapped, destruction.Session_Status.Ok)
		{
			return;
		}
		offset: physics.Vector3 = vectors.vector3_subtract(state.pose.position, parent.pose.position);
		inherited: physics.Vector3 = vectors.vector3_add(parent.velocity.linear, vectors.vector3_cross(parent.velocity.angular, offset));
		expected: physics.Vector3 = inherited;
		center: physics.Vector3 = vectors.quaternion_transform(offset, vectors.quaternion_conjugate(parent.pose.orientation));
		inside: collections.Presence_Status = .Present if len(geometry.members) == 1 else .Missing;
		for plane in impact.planes[:impact.plane_count]
		{
			if assets.fracture_plane_coordinate(plane.normal, center) > plane.offset
			{
				inside = .Missing;
				break;
			}
		}
		if inside == .Present
		{
			facet: int = int(geometry.authored_chunk_ids[int(geometry.members[0])]);
			expected = vectors.vector3_add(inherited, vectors.vector3_scale(normals[facet], 4.8));
			if counts[facet] == 0
			{
				first[facet] = state;
			}
			else
			{
				separation: physics.Vector3 = vectors.vector3_normalize(vectors.vector3_subtract(state.pose.position, first[facet].pose.position));
				relative: physics.Vector3 = vectors.vector3_subtract(state.velocity.linear, first[facet].velocity.linear);
				testing.expectf(t, abs(vectors.vector3_dot(separation, relative)) < 0.00002,
					"facet=%d relative sibling velocity=%v separation=%v", facet, relative, separation);
			}
			counts[facet] += 1;
			if geometry.mass > largest_mass
			{
				largest, largest_mass = token, geometry.mass;
			}
		}
		else
		{
			retained += 1;
		}
		testing.expectf(t, vectors.vector3_length(vectors.vector3_subtract(state.velocity.linear, expected)) < 0.00002,
			"token=%v inside=%v source=%v offset=%v inherited=%v expected=%v actual=%v", token, inside, parent.velocity,
			offset, inherited, expected, state.velocity);
		testing.expect_value(t, state.velocity.angular, parent.velocity.angular);
	}
	testing.expect_value(t, counts[0]+counts[1], owner.last_action_chips);
	return;
}

@(test)
visual_breach_fracture_response_preserves_motion :: proc(t: ^testing.T)
{
	visual_breach_two_central_strikes(t);
	visual_breach_corner_sample(t);
	owner: precision_breach.Case;
	defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
	stones: [2]assets.Fracture_Stone = {
		assets.fracture_stone_box(-2.60, 2.60, -1.8, 1.8, 0, 0.62),
		assets.fracture_stone_box(0, 0.35, -0.30, 0.12, -0.29, 0),
	};
	for &point in stones[1].points[:4]
	{
		point.z += 0.35*point.x;
	}
	if visual_breach_open_stones(t, &owner, stones[:], physics.velocity({0.51, -0.72, 0.33}, {0.2, 0.36, -0.61})) != .Ok
	{
		return;
	}
	parent, read := physics.body_get(&owner.world, owner.body_handles[0]);
	if !testing.expect_value(t, read, physics.Status.Ok)
	{
		return;
	}
	// the grazing ray reaches a loose face but cannot create a directed pulse
	graze: physics.Ray = physics.ray({-0.75, 0, -0.0000001}, {1, 0, 0.0000005}, 0.6);
	grazed, picked := physics.ray_cast_closest(&owner.world, graze);
	admitted: collections.Presence_Status;
	if !testing.expect_value(t, picked, physics.Status.Ok) || !testing.expect_value(t, grazed.child_index, i32(0)) ||
		!testing.expect_value(t, precision_breach.case_hit(&owner, graze, &admitted), physics.Status.Not_Found)
	{
		return;
	}
	after, status := physics.body_get(&owner.world, owner.body_handles[0]);
	testing.expect_value(t, status, physics.Status.Ok);
	testing.expect_value(t, after.velocity, parent.velocity);
	testing.expect_value(t, admitted, collections.Presence_Status.Missing);
	testing.expect_value(t, owner.operation_count, 0);
	testing.expect_value(t, owner.no_cut_count, 1);
	testing.expect_value(t, owner.token_count, 1);

	ray: physics.Ray = physics.ray({-0.05, 0, -1}, {0, 0, 1}, 2);
	primary, primary_status := physics.ray_cast_closest(&owner.world, ray);
	secondary_ray: physics.Ray = ray;
	secondary_ray.origin.x += 0.15;
	secondary, secondary_status := physics.ray_cast_closest(&owner.world, secondary_ray);
	geometry, mapped := destruction.session_geometry(&owner.session, owner.tokens[0]);
	if !testing.expect_value(t, primary_status, physics.Status.Ok) || !testing.expect_value(t, secondary_status, physics.Status.Ok) ||
		!testing.expect_value(t, primary.child_index, i32(0)) || !testing.expect_value(t, secondary.child_index, i32(1)) ||
		!testing.expect(t, vectors.vector3_dot(primary.normal, secondary.normal) < 0.96) ||
		!testing.expect_value(t, mapped, destruction.Session_Status.Ok)
	{
		return;
	}
	impact, cooked := assets.fracture_impact(geometry, geometry.members[0], parent.pose,
		primary.location, primary.normal, ray.direction, 0.99, 0.98, 0.57, incident_depth=1);
	if !testing.expect_value(t, cooked, physics.Status.Ok) ||
		!testing.expect_value(t, assets.fracture_impact_contains_point(&impact, parent.pose, primary.location), collections.Presence_Status.Present) ||
		!testing.expect_value(t, assets.fracture_impact_contains_point(&impact, parent.pose, secondary.location), collections.Presence_Status.Present)
	{
		return;
	}
	action: physics.Status = precision_breach.case_hit(&owner, ray);
	if !testing.expectf(t, action == .Ok && owner.contact_count == 2,
		"two-normal first action=%v contacts=%d members=%d successes=%d stop=%v", action, owner.contact_count,
		owner.member_fracture_count, owner.successful_member_count, owner.stop)
	{
		return;
	}
	loose, counts, retained := visual_breach_published_motion(t, &owner, parent, &impact, {primary.normal, secondary.normal}, nil);
	if !testing.expectf(t, counts[0] > 0 && counts[1] > 0 && max(counts[0], counts[1]) >= 2 && retained > 0,
		"primary/secondary chip counts=%v retained=%d", counts, retained)
	{
		return;
	}

	// isolate the largest newly published chip so the recut ray can reach its surface
	chip, resolved := destruction.session_component_view(&owner.session, loose);
	if !testing.expect_value(t, resolved, destruction.Session_Status.Ok)
	{
		return;
	}
	parent, read = physics.body_get(&owner.world, chip.body);
	parent.pose.position.x += 8;
	if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, physics.body_set_pose(&owner.world, chip.body, parent.pose), physics.Status.Ok)
	{
		return;
	}
	ray = physics.ray(vectors.vector3_subtract(parent.pose.position, {0, 0, 1}), {0, 0, 1}, 2);
	hit, hit_status := physics.ray_cast_closest(&owner.world, ray);
	body, body_status := physics.collidable_body_handle(hit.collidable);
	if !testing.expect_value(t, hit_status, physics.Status.Ok) || !testing.expect_value(t, body_status, physics.Status.Ok) ||
		!testing.expect_value(t, body, chip.body)
	{
		return;
	}
	impact, cooked = assets.fracture_impact(chip.geometry, chip.geometry.members[0], parent.pose,
		hit.location, hit.normal, ray.direction, 0.99, 0.98, 0.57, incident_depth=1);
	untouched := make([]destruction.Fracture_Token, owner.token_count-1);
	defer delete(untouched);
	written: int;
	for token in owner.tokens[:owner.token_count]
	{
		if token != loose
		{
			untouched[written] = token;
			written += 1;
		}
	}
	action = precision_breach.case_hit(&owner, ray);
	if !testing.expectf(t, cooked == .Ok && action == .Ok, "isolated recut cooked=%v action=%v stop=%v source=%v sites=%v",
		cooked, action, owner.stop, loose, impact.interior_sites[:impact.site_count])
	{
		return;
	}
	_, counts, _ = visual_breach_published_motion(t, &owner, parent, &impact, {hit.normal, hit.normal}, untouched);
	testing.expect(t, counts[0]+counts[1] > 0);
	testing.expect_value(t, owner.operation_count, 2);
}

visual_breach_open_stones :: proc(t: ^testing.T, owner: ^precision_breach.Case, stones: []assets.Fracture_Stone,
	velocity: physics.Body_Velocity = {},
) -> physics.Status
{
	owner.state = .Building;
	status: physics.Status = cooking.cooking_context_init_with_allocator(&owner.ctx, context.allocator, 4096);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	status = assets.fracture_assembly_create(&owner.assembly, &owner.ctx, stones, 28);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	return visual_breach_open_material(t, owner, physics.pose(), .Asset_Origin, velocity);
}

visual_breach_corner_sample :: proc(t: ^testing.T)
{
	owner: precision_breach.Case;
	defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
	stones: [3]assets.Fracture_Stone = {
		assets.fracture_stone_box(-1, 0, -0.85, 0.85, 0, 0.72),
		assets.fracture_stone_box(0, 0.35, -0.30, 0.12, 0, 0.27),
		assets.fracture_stone_box(0, 0.35, 0.12, 0.30, 0.40, 0.72),
	};
	for &point in stones[1].points[:4]
	{
		point.z += 0.35*point.x;
	}
	if visual_breach_open_stones(t, &owner, stones[:]) != .Ok
	{
		return;
	}
	ray: physics.Ray = physics.ray({-0.05, 0, -1}, {0, 0, 1}, 2);
	primary, primary_status := physics.ray_cast_closest(&owner.world, ray);
	corner, corner_status := physics.ray_cast_closest(&owner.world, physics.ray({0.22, 0.22, -1}, {0, 0, 1}, 2));
	parent, read := physics.body_get(&owner.world, owner.body_handles[0]);
	geometry, mapped := destruction.session_geometry(&owner.session, owner.tokens[0]);
	if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, mapped, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, primary_status, physics.Status.Ok) || !testing.expect_value(t, primary.child_index, i32(0)) ||
		!testing.expect_value(t, corner_status, physics.Status.Ok) || !testing.expect_value(t, corner.child_index, i32(2))
	{
		return;
	}
	impact, cooked := assets.fracture_impact(geometry, geometry.members[0], parent.pose,
		primary.location, primary.normal, ray.direction, 0.99, 0.98, 0.57, incident_depth=1);
	if !testing.expect_value(t, cooked, physics.Status.Ok) ||
		!testing.expect_value(t, assets.fracture_member_reaches_impact(geometry, geometry.members[2], &impact), collections.Presence_Status.Present) ||
		!testing.expect_value(t, assets.fracture_impact_contains_point(&impact, parent.pose, corner.location), collections.Presence_Status.Missing)
	{
		return;
	}
	action: physics.Status = precision_breach.case_hit(&owner, ray);
	testing.expectf(t, action == .Ok || action == .Not_Found, "corner control action=%v", action);
	testing.expect_value(t, owner.member_fracture_count, 2);
}

visual_breach_two_central_strikes :: proc(t: ^testing.T)
{
	owner: precision_breach.Case;
	defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, precision_breach.case_create(&owner), physics.Status.Ok)
	{
		return;
	}
	ray: physics.Ray = precision_breach.case_target_ray(y=2.45);
	filter: physics.Query_Filter = {allow=precision_breach.case_pick_masonry, user_context=&owner};
	wall_filter: physics.Query_Filter = {include=physics.COLLIDABLE_KINEMATIC};
	material: physics.Contact_Material = physics.contact_material(1, 2, physics.spring_settings(120, 1));
	checked_rows: int;
	for tick in 0 ..= 60
	{
		if tick == 0 || tick == 36
		{
			hit: physics.Status = precision_breach.case_hit(&owner, ray);
			if !testing.expectf(t, hit == .Ok && owner.last_action_chips > 0,
				"central strike at tick=%d status=%v stop=%v ops=%d chips=%d no_cuts=%d numerical_refusals=%d",
				tick, hit, owner.stop, owner.operation_count, owner.last_action_chips, owner.no_cut_count, owner.numerical_refusal_count)
			{
				return;
			}
			testing.expect_value(t, owner.operation_count, 1 if tick == 0 else 2);
			nearest, found := physics.ray_cast_closest(&owner.world, ray, filter);
			testing.expect_value(t, found, physics.Status.Ok);
			testing.expect_value(t, physics.collidable_mobility(nearest.collidable), physics.Body_Mobility.Dynamic);
			if tick == 36
			{
				_, wall := physics.ray_cast_closest(&owner.world, ray, wall_filter);
				testing.expect_value(t, owner.stop, assets.Fracture_Stop.Material_Limit);
				testing.expect_value(t, wall, physics.Status.Not_Found);
			}
		}
		if tick < 60 && !testing.expect_value(t, precision_breach.case_step(&owner), physics.Status.Ok)
		{
			return;
		}
		if checked_rows == 0
		{
			checked_rows = visual_material_solver_rows(t, &owner.world, material, owner.tick);
			if checked_rows < 0
			{
				return;
			}
		}
	}
	testing.expectf(t, checked_rows > 0, "Breach produced no installed rows to verify 120 Hz material");
	_, open := physics.ray_cast_closest(&owner.world, ray, filter);
	testing.expect_value(t, open, physics.Status.Not_Found);
}
