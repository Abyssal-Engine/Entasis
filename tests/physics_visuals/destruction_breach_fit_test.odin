package physics_visuals

import core_math "core:math"
import "core:testing"
import collections "entasis:collections"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import simulation "entasis:internal/simulation"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import precision_breach "entasis_examples:showcases/destruction_precision_breach"
import scene "entasis_tools:physics/scene"

Visual_Breach_Rim :: struct
{
	contact, direction, right: physics.Vector3,
}

visual_breach_expect_rim :: proc(t: ^testing.T, impact: ^assets.Fracture_Impact,
	contact, direction, right: physics.Vector3)
{
	// these fixtures strike a flat face whose nominal mouth is already clear
	mouth: [5][2]f32 = {{-1, -0.24}, {-0.32, -0.93}, {0.94, -0.57}, {0.74, 0.69}, {-0.44, 0.96}};
	up: physics.Vector3 = vectors.vector3_cross({0, 0, -1}, right);
	points: [6]physics.Vector3;
	for corner, index in mouth
	{
		points[index] = vectors.vector3_add(contact, vectors.vector3_add(vectors.vector3_scale(direction, -0.22*0.57),
			vectors.vector3_add(vectors.vector3_scale(right, corner.x*0.99), vectors.vector3_scale(up, corner.y*0.98))));
	}
	points[5] = vectors.vector3_add(contact, vectors.vector3_add(vectors.vector3_scale(direction, 0.57),
		vectors.vector3_add(vectors.vector3_scale(right, 0.12*0.99), vectors.vector3_scale(up, 0.06*0.98))));
	testing.expect_value(t, impact.plane_count, len(points));
	previous: f64 = max(f64);
	for plane, index in impact.planes[:impact.plane_count]
	{
		alignment: f64 = assets.fracture_plane_coordinate(plane.normal, direction);
		testing.expectf(t, alignment <= previous+0.000001, "plane=%d alignment=%g previous=%g", index, alignment, previous);
		previous = alignment;
		testing.expectf(t, abs(vectors.vector3_length(plane.normal)-1) < 0.000002, "non-unit plane=%v", plane);
		on_face: int;
		for point in points
		{
			distance: f64 = assets.fracture_plane_coordinate(plane.normal, point)-plane.offset;
			testing.expectf(t, distance < 0.00004, "plane=%v expected corner=%v exterior distance=%g", plane, point, distance);
			if abs(distance) < 0.00004
			{
				on_face += 1;
			}
		}
		testing.expect_value(t, on_face, len(mouth) if index == impact.plane_count-1 else 3);
	}
}

// the original action-9 material is already centered and has five ordered face rings
VISUAL_BREACH_FITTED_VERTICES :: [6]physics.Vector3{
	{0.0978286, 0.3330216, -0.07119143}, {-0.23954776, -0.07768956, -0.07119143},
	{-0.1566546, -0.27504328, -0.07119143}, {0.3871693, 0.33302146, 0.12262192},
	{-0.08685121, -0.16918297, 0.08143489}, {-0.11608982, -0.3071461, -0.035019666},
};

visual_breach_witness_asset :: proc(t: ^testing.T, owner: ^precision_breach.Case) -> physics.Status
{
	points := VISUAL_BREACH_FITTED_VERTICES;
	starts: [5]i32 = {0, 3, 7, 11, 15};
	indices: [18]i32 = {1, 0, 2, 3, 0, 1, 4, 2, 0, 3, 5, 1, 2, 5, 4, 3, 4, 5};
	slot: ^cooking.Cooked_Hull = &owner.assembly.hulls[0];
	status: physics.Status = simulation.convex_hull_create(&slot.hull, raw_data(points[:]), len(points),
		raw_data(starts[:]), len(starts), raw_data(indices[:]), len(indices), &owner.ctx.pool);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	slot.owner, slot.state = &owner.ctx, .Ready;
	owner.ctx.live_assets += 1;
	planes: [5]cooking.Convex_Clip_Plane = {
		{{0, 0, -1}, 0.07119143}, {{-0.5061444, 0.4157695, 0.7556147}, 0.035151515},
		{{0.542019, -0.2268421, -0.8091712}, 0.035087682}, {{-0.75876755, -0.31870013, 0.5680687}, 0.16607912},
		{{0.58042675, -0.59357274, 0.55747306}, 0.09540938},
	};
	for plane, index in planes
	{
		normal, offset := physics.convex_hull_get_face_plane(&slot.hull, index);
		testing.expect_value(t, normal, plane.normal);
		testing.expect_value(t, offset, f32(plane.offset));
	}
	chunks: [1]destruction.Chunk = {{local_pose=physics.pose({-0.5648191, 2.3521788, -0.23880857}), mass=0.119775504,
		material=physics.material_default(), parent=destruction.CHUNK_ID_NONE, support=.Support}};
	slots: [1]^cooking.Cooked_Hull = {slot};
	created: destruction.Asset_Status;
	owner.assembly.asset, created = destruction.asset_create(&owner.ctx, {chunks=chunks[:], shape_slots=slots[:]});
	return .Ok if testing.expect_value(t, created, destruction.Asset_Status.Ok) else .Invalid_Description;
}

visual_breach_open_material :: proc(t: ^testing.T, owner: ^precision_breach.Case, pose: physics.Rigid_Pose,
	frame: destruction.Session_Pose_Frame, velocity: physics.Body_Velocity = {}) -> physics.Status
{
	status: physics.Status = assets.fracture_scene_init(&owner.world, &owner.world_pool, &owner.dispatcher, &owner.session,
		&owner.description, &owner.live, 1, 24, 1, scene.DEFAULT_BUDGET);
	if !testing.expect_value(t, status, physics.Status.Ok)
	{
		return status;
	}
	root, created := destruction.session_create_compound(&owner.session, {asset=&owner.assembly.asset,
		interfaces=assets.fracture_assembly_interfaces(&owner.assembly), pose=pose, velocity=velocity,
		material=physics.material_default(), activity=physics.body_activity(0.01, 64)}, pose_frame=frame);
	if !testing.expect_value(t, created, destruction.Session_Status.Ok)
	{
		return .Invalid_Description;
	}
	body, resolved := destruction.session_body(&owner.session, root);
	if !testing.expect_value(t, resolved, destruction.Session_Status.Ok)
	{
		return .Invalid_Description;
	}
	owner.probe_body = physics.body_handle_invalid();
	owner.tokens[0], owner.body_handles[0], owner.token_count = root, body, 1;
	owner.state = .Ready;
	return .Ok;
}

@(test)
visual_breach_material_fitted_sites :: proc(t: ^testing.T)
{
	for witness in 0 ..< 2
	{
		owner: precision_breach.Case;
		owner.state = .Building;
		defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&owner.ctx, context.allocator, 4096), physics.Status.Ok)
		{
			return;
		}
		pose: physics.Rigid_Pose = physics.pose({-0.5877927, 2.3711812, -0.276086},
			{0.03182986, -0.020900642, -0.027486235, 0.99889666});
		point: physics.Vector3 = {-0.3396785, 2.575456, -0.19767809};
		normal: physics.Vector3 = {0.5637749, -0.20599905, -0.7998263};
		direction: physics.Vector3 = {-0.058428157, 0.021579683, 0.9980584};
		if witness == 0
		{
			if visual_breach_witness_asset(t, &owner) != .Ok
			{
				return;
			}
		}
		else
		{
			stones: [1]assets.Fracture_Stone = {assets.fracture_stone_box(-0.035, 0.035, -0.055, 0.055, -0.08, 0.08)};
			if !testing.expect_value(t, assets.fracture_assembly_create(&owner.assembly, &owner.ctx, stones[:], 28), physics.Status.Ok)
			{
				return;
			}
			pose = physics.pose();
			point, normal = {0, 0, -0.08000002}, {0, 0, -1};
			direction = vectors.vector3_normalize({0.25, 0.15, 1});
		}
		if visual_breach_open_material(t, &owner, pose, .Center_Of_Mass) != .Ok
		{
			return;
		}
		root: destruction.Fracture_Token = owner.tokens[0];
		geometry, read := destruction.session_geometry(&owner.session, root);
		if !testing.expect_value(t, read, destruction.Session_Status.Ok)
		{
			return;
		}
		member: destruction.Chunk_ID = geometry.members[0];
		chunk: destruction.Chunk = geometry.asset.chunks[int(member)];
		hull: ^physics.Convex_Hull = &owner.assembly.hulls[0].hull;
		vertices: [8]physics.Vector3;
		for i in 0 ..< int(hull.point_count)
		{
			vertices[i] = physics.convex_hull_get_point(hull, i);
		}
		impact, status := assets.fracture_impact(geometry, member, pose, point, normal, direction,
			0.99, 0.98, 0.57, incident_depth=1);
		sites: []physics.Vector3 = impact.interior_sites[:impact.site_count];
		if !testing.expectf(t, status == .Ok && len(sites) == 2, "witness=%d hull=%v hit=%v normal=%v sites=%v status=%v",
			witness, vertices[:int(hull.point_count)], point, normal, sites, status)
		{
			return;
		}
		for site, index in sites
		{
			testing.expectf(t, destruction.session_member_has_site(site, impact.planes[:impact.plane_count], hull,
				geometry.local_center, chunk.local_pose) == .Present, "witness=%d hull=%v hit=%v sites=%v exterior=%d",
				witness, vertices[:int(hull.point_count)], point, sites, index);
			for previous in sites[:index]
			{
				testing.expect(t, previous != site);
			}
		}
		midpoint: physics.Vector3 = vectors.vector3_scale(vectors.vector3_add(sites[0], sites[1]), 0.5);
		testing.expectf(t, vectors.vector3_length(midpoint) < 0.000002, "sites are not symmetric about material COM: %v", sites);
		testing.expect_value(t, impact.event_site_count, 3);
		if witness == 1
		{
			testing.expect_value(t, sites[0], physics.Vector3{0, 0, -0.04});
			testing.expect_value(t, sites[1], physics.Vector3{0, 0, 0.04});
			partial, valid := assets.fracture_impact(geometry, member, pose, {0, 0, -0.08}, {0, 0, -1},
				{0, 0, 1}, 0.03, 0.09, 0.57, incident_depth=1);
			testing.expect_value(t, valid, physics.Status.Ok);
			testing.expect_value(t, partial.site_count, 3);
			testing.expect_value(t, partial.interior_sites, partial.event_sites);
		}
		frame: physics.Rigid_Pose = visual_input_fixture_pose(2);
		moved: physics.Rigid_Pose = physics.pose(physics.rigid_pose_transform(pose.position, frame),
			vectors.quaternion_concatenate(pose.orientation, frame.orientation));
		moved_impact, moved_status := assets.fracture_impact(geometry, member, moved,
			physics.rigid_pose_transform(point, frame), vectors.quaternion_transform(normal, frame.orientation),
			vectors.quaternion_transform(direction, frame.orientation), 0.99, 0.98, 0.57, incident_depth=1);
		testing.expect_value(t, moved_status, physics.Status.Ok);
		visual_input_match_impact(t, &impact, &moved_impact);
		request: destruction.Session_Member_Fracture = {chunk=member, planes=impact.planes[:impact.plane_count],
			interior_sites=sites, plane_id=1, cohesion_strength_per_area=28};
		if witness == 1
		{
			parent, before := physics.body_get(&owner.world, owner.body_handles[0]);
			_, limited := destruction.session_submit_member_fracture(&owner.session, root, request, assets.MEMBER_FRACTURE_LIMITS,
				minimum_fragment_diameter=assets.FRACTURE_MINIMUM_FRAGMENT_DIAMETER);
			if !testing.expect_value(t, before, physics.Status.Ok) ||
				!testing.expect_value(t, limited, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, assets.fracture_accept(&owner.session, nil, nil), physics.Status.Ok)
			{
				return;
			}
			change: destruction.Session_Change = destruction.session_changes(&owner.session)[0];
			testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.No_Cut);
			testing.expect_value(t, change.material_limited, collections.Presence_Status.Present);
			testing.expect_value(t, len(change.children), 0);
			testing.expect_value(t, destruction.session_acknowledge_changes(&owner.session), destruction.Session_Status.Ok);
			after, read := physics.body_get(&owner.world, owner.body_handles[0]);
			retained, retained_status := destruction.session_geometry(&owner.session, root);
			testing.expect_value(t, read, physics.Status.Ok);
			testing.expect_value(t, after, parent);
			testing.expect_value(t, retained_status, destruction.Session_Status.Ok);
			testing.expect_value(t, retained.asset, geometry.asset);
			testing.expect_value(t, retained.mass, geometry.mass);
		}
		_, submitted := destruction.session_submit_member_fracture(&owner.session, root, request, assets.MEMBER_FRACTURE_LIMITS);
		if !testing.expect_value(t, submitted, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, assets.fracture_accept(&owner.session, nil, nil), physics.Status.Ok)
		{
			return;
		}
		change: destruction.Session_Change = destruction.session_changes(&owner.session)[0];
		testing.expectf(t, destruction.session_change_outcome(change) == .Complete && len(change.fracture_chips) >= 2,
			"witness=%d hull=%v hit=%v sites=%v cut=%v cook=%v clip=%v chips=%d", witness,
			vertices[:int(hull.point_count)], point, sites, change.cut_status, change.cook_rejection, change.clip_status, len(change.fracture_chips));
		testing.expect_value(t, destruction.session_acknowledge_changes(&owner.session), destruction.Session_Status.Ok);
	}
	// the first two sites coincide after translation to this Float32 bin
	original: assets.Fracture_Impact = {interior_sites={{0.25, 0, 0}, {0.5, 0, 0}, {4, 0, 0}}, site_count=3};
	rounded := assets.fracture_impact_reframe(&original, physics.pose({16777216, 0, 0}), physics.pose());
	testing.expect_value(t, rounded.site_count, 2);
	testing.expect_value(t, rounded.interior_sites[0], physics.Vector3{16777216, 0, 0});
	testing.expect_value(t, rounded.interior_sites[1], physics.Vector3{16777220, 0, 0});
	original.interior_sites[0], original.interior_sites[1], original.site_count = {}, {core_math.F32_MAX, 0, 0}, 2;
	rounded = assets.fracture_impact_reframe(&original, physics.pose({core_math.F32_MAX, 0, 0}), physics.pose());
	testing.expect_value(t, rounded.site_count, 1);
	testing.expect_value(t, rounded.interior_sites[0], physics.Vector3{core_math.F32_MAX, 0, 0});
	visual_breach_finite_mouth(t);
	visual_breach_registered_oblique(t);
}

visual_breach_registered_oblique :: proc(t: ^testing.T)
{
	// the struck member and the neighboring member that sets the finite mouth at tick 36
	Registered_Member :: struct
	{
		center: physics.Vector3,
		points: [8]physics.Vector3,
		starts: [6]i32,
		indices: [24]i32,
	}
	registered: [2]Registered_Member = {
		{{0.8397364, 2.2362673, -0.07903065},
			{{-0.34160772, 0.2339944, 0.38903064}, {-0.48333624, 0.5273328, 0.17943071},
				{-1.017937, 0.056933373, 0.33903012}, {1.2536013, -0.36916465, -0.23096935},
				{-0.27953187, 0.18866935, 0.38903064}, {-0.5232953, 0.1641387, 0.38903064},
				{0.23522782, 0.3744068, -0.23096935}, {-0.19293636, -0.51473397, -0.23096935}},
			{0, 3, 6, 11, 15, 20}, {6, 3, 7, 4, 0, 5, 3, 6, 1, 0, 4, 5, 0, 1, 2, 2, 7, 3, 4, 5, 1, 6, 7, 2}},
		{{-0.6013253, 1.1911088, -0.01945201},
			{{-1.1154561, -0.63110894, -0.290548}, {-0.23090696, -0.63110894, 0.329452},
				{0.46675414, 1.0358908, 0.329452}, {0.4231248, 1.1020918, 0.2794515},
				{0.31019837, -0.63110894, -0.290548}, {0.9488256, -0.63110894, 0.329452},
				{0.49026626, 1.0449309, 0.329452}, {-0.25337481, 1.4287579, -0.290548}},
			{0, 3, 7, 11, 14, 19}, {4, 0, 7, 5, 1, 0, 4, 6, 2, 1, 5, 2, 6, 3, 0, 1, 2, 3, 7, 3, 6, 5, 4, 7}},
	};
	owner: precision_breach.Case;
	owner.state = .Building;
	defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&owner.ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	chunks: [2]destruction.Chunk;
	slots: [2]^cooking.Cooked_Hull;
	for &member, index in registered
	{
		slot: ^cooking.Cooked_Hull = &owner.assembly.hulls[index];
		if !testing.expect_value(t, simulation.convex_hull_create(&slot.hull, raw_data(member.points[:]), len(member.points),
			raw_data(member.starts[:]), len(member.starts), raw_data(member.indices[:]), len(member.indices), &owner.ctx.pool), physics.Status.Ok)
		{
			return;
		}
		slot.owner, slot.state = &owner.ctx, .Ready;
		owner.ctx.live_assets += 1;
		chunks[index] = {local_pose=physics.pose(member.center), mass=assets.fracture_stone_mass(&slot.hull),
			material=physics.material_default(), parent=destruction.CHUNK_ID_NONE, support=.Support, shape_slot=i32(index)};
		slots[index] = slot;
	}
	created: destruction.Asset_Status;
	owner.assembly.asset, created = destruction.asset_create(&owner.ctx, {chunks=chunks[:1], shape_slots=slots[:1]});
	if !testing.expect_value(t, created, destruction.Asset_Status.Ok) ||
		visual_breach_open_material(t, &owner, chunks[0].local_pose, .Center_Of_Mass) != .Ok
	{
		return;
	}
	root: destruction.Fracture_Token = owner.tokens[0];
	geometry, read := destruction.session_geometry(&owner.session, root);
	parent, body_status := physics.body_get(&owner.world, owner.body_handles[0]);
	if !testing.expect_value(t, read, destruction.Session_Status.Ok) || !testing.expect_value(t, body_status, physics.Status.Ok)
	{
		return;
	}
	pose: physics.Rigid_Pose = physics.pose({8.2969666e-05, 2.2270465, 0.48920062});
	asset: destruction.Asset = {chunks=chunks[:], shape_slots=slots[:]};
	members: [2]destruction.Chunk_ID = {0, 1};
	registered_geometry: destruction.Session_Geometry = {asset=&asset, members=members[:], local_center=pose.position};
	recipe, struck := assets.fracture_impact(registered_geometry, 0, pose, {0, 2.45, 0.2067995},
		{-0.44910136, 0.2162645, -0.8669127}, {0, 0, 1}, 0.99, 0.98, 0.57, incident_depth=1);
	if !testing.expect_value(t, struck, physics.Status.Ok) || !testing.expect_value(t, recipe.plane_count, 6) ||
		!testing.expect_value(t, recipe.event_site_count, 3)
	{
		return;
	}
	mouth: cooking.Convex_Clip_Plane = recipe.planes[recipe.plane_count-1];
	offset: f64 = mouth.offset+assets.fracture_plane_coordinate(mouth.normal, pose.position);
	testing.expectf(t, abs(offset-1.2007230557168074) < 3e-6, "registered oblique mouth offset %g", offset);
	samples: [4]physics.Vector3 = {{0.15, 2.45, 0.1290927}, {0, 2.3, 0.16937983},
		{-0.31, 2.28, 0.1285379}, {0.27, 2.67, 0.12180936}};
	for point, index in samples
	{
		expected: collections.Presence_Status = .Present if index < 3 else .Missing;
		member: destruction.Chunk_ID = 1 if index == 2 else 0;
		admitted: collections.Presence_Status = .Present if assets.fracture_impact_contains_point(&recipe, pose, point) == .Present &&
			assets.fracture_member_reaches_impact(registered_geometry, member, &recipe) == .Present else .Missing;
		testing.expect_value(t, admitted, expected);
	}
	impact: assets.Fracture_Impact = assets.fracture_impact_reframe(&recipe, pose, parent.pose);
	if !testing.expect_value(t, assets.fracture_impact_prepare_member(&impact, geometry, 0), physics.Status.Ok)
	{
		return;
	}
	_, submitted := destruction.session_submit_member_fracture(&owner.session, root,
		{chunk=0, planes=impact.planes[:impact.plane_count], interior_sites=impact.interior_sites[:impact.site_count],
			plane_id=1, cohesion_strength_per_area=28}, assets.MEMBER_FRACTURE_LIMITS,
		minimum_fragment_diameter=assets.FRACTURE_MINIMUM_FRAGMENT_DIAMETER);
	if !testing.expect_value(t, submitted, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, assets.fracture_accept(&owner.session, nil, nil), physics.Status.Ok)
	{
		return;
	}
	change: destruction.Session_Change = destruction.session_changes(&owner.session)[0];
	testing.expect_value(t, destruction.session_change_outcome(change), cooking.Cut_Outcome.No_Cut);
	testing.expect_value(t, change.material_limited, collections.Presence_Status.Present);
	testing.expect_value(t, len(change.children), 0);
	testing.expect_value(t, destruction.session_acknowledge_changes(&owner.session), destruction.Session_Status.Ok);
	after, after_status := physics.body_get(&owner.world, owner.body_handles[0]);
	testing.expect_value(t, after_status, physics.Status.Ok);
	testing.expect_value(t, after, parent);
}

visual_breach_finite_mouth :: proc(t: ^testing.T)
{
	owner: precision_breach.Case;
	owner.state = .Building;
	defer testing.expect_value(t, precision_breach.case_destroy(&owner), physics.Status.Ok);
	if !testing.expect_value(t, cooking.cooking_context_init_with_allocator(&owner.ctx, context.allocator, 4096), physics.Status.Ok)
	{
		return;
	}
	stones: [3]assets.Fracture_Stone = {
		assets.fracture_stone_box(-1.1, 0, -0.85, 0.85, 0, 0.72),
		assets.fracture_stone_box(0, 0.3, -0.25, 0.25, -0.42, 0.72),
		assets.fracture_stone_box(-1.8, -1.1, -0.20, 0.20, -0.83, 0.72),
	};
	if !testing.expect_value(t, assets.fracture_assembly_create(&owner.assembly, &owner.ctx, stones[:], 28), physics.Status.Ok) ||
		visual_breach_open_material(t, &owner, physics.pose(), .Asset_Origin) != .Ok
	{
		return;
	}
	ray: physics.Ray = physics.ray({-0.05, 0, -3}, {0, 0, 1}, 5);
	hit, picked := physics.ray_cast_closest(&owner.world, ray);
	view, viewed := destruction.session_component_view(&owner.session, owner.tokens[0]);
	if !testing.expect_value(t, picked, physics.Status.Ok) ||
		!testing.expect_value(t, hit.child_index, i32(0)) ||
		!testing.expect_value(t, viewed, destruction.Session_Status.Ok)
	{
		return;
	}
	pose, read := physics.body_get(&owner.world, view.body);
	member: destruction.Chunk_ID = view.geometry.members[0];
	impact, built := assets.fracture_impact(view.geometry, member, pose.pose, hit.location, hit.normal,
		ray.direction, 0.99, 0.98, 0.57, incident_depth=1);
	if !testing.expect_value(t, read, physics.Status.Ok) ||
		!testing.expect_value(t, built, physics.Status.Ok) ||
		!testing.expect_value(t, impact.plane_count, 6)
	{
		return;
	}
	mouth: cooking.Convex_Clip_Plane = impact.planes[impact.plane_count-1];
	testing.expect_value(t, mouth.normal, physics.Vector3{0, 0, -1});
	testing.expectf(t, abs(f64(pose.pose.position.z)-mouth.offset+0.42) < 0.000003,
		"mouth should clear the in-footprint member's front at -0.42 m, got z=%g", f64(pose.pose.position.z)-mouth.offset);
	in_front: physics.Vector3 = {0.10, 0, -0.43};
	testing.expect_value(t, assets.fracture_impact_contains_point(&impact, pose.pose, in_front), collections.Presence_Status.Missing);
	in_front.z = -0.41;
	testing.expect_value(t, assets.fracture_impact_contains_point(&impact, pose.pose, in_front), collections.Presence_Status.Present);

	second_ray: physics.Ray = ray;
	second_ray.origin.x = 0.10;
	second, second_pick := physics.ray_cast_closest(&owner.world, second_ray);
	if !testing.expect_value(t, second_pick, physics.Status.Ok) ||
		!testing.expect_value(t, second.child_index, i32(1))
	{
		return;
	}
	prism, prism_status := assets.fracture_impact(view.geometry, view.geometry.members[1], pose.pose, second.location,
		second.normal, second_ray.direction, 0.60, 0.55, 1.25, incident_depth=1);
	if !testing.expect_value(t, prism_status, physics.Status.Ok) || !testing.expect_value(t, prism.site_count, 2)
	{
		return;
	}
	recentered: physics.Rigid_Pose = pose.pose;
	recentered.position.x += 0.125;
	other_member: destruction.Session_Geometry = view.geometry;
	other_member.local_center.x += 0.125;
	reframed: assets.Fracture_Impact = assets.fracture_impact_reframe(&prism, pose.pose, recentered);
	frozen_planes: [6]cooking.Convex_Clip_Plane = reframed.planes;
	testing.expect_value(t, assets.fracture_impact_prepare_member(&reframed, other_member, member), physics.Status.Ok);
	testing.expect_value(t, reframed.site_count, 3);
	testing.expect_value(t, reframed.interior_sites, reframed.event_sites);
	testing.expect_value(t, reframed.planes, frozen_planes);

	_, added := destruction.session_create_compound(&owner.session, {asset=&owner.assembly.asset,
		interfaces=assets.fracture_assembly_interfaces(&owner.assembly), pose=physics.pose({0, 0, -1.5}),
		material=physics.material_default(), activity=physics.body_activity(0.01, 64)}, pose_frame=.Asset_Origin);
	upstream, upstream_status := physics.ray_cast_closest(&owner.world, ray);
	upstream_body, routed := physics.collidable_body_handle(upstream.collidable);
	if !testing.expect_value(t, added, destruction.Session_Status.Ok) ||
		!testing.expect_value(t, upstream_status, physics.Status.Ok) || !testing.expect_value(t, routed, physics.Status.Ok) ||
		!testing.expect(t, upstream_body != view.body && upstream.t < hit.t)
	{
		return;
	}
	same, same_status := assets.fracture_impact(view.geometry, member, pose.pose, hit.location, hit.normal,
		ray.direction, 0.99, 0.98, 0.57, incident_depth=1);
	testing.expect_value(t, same_status, physics.Status.Ok);
	testing.expect_value(t, same, impact);
}
