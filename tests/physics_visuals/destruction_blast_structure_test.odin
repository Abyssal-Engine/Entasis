package physics_visuals

import "core:fmt"
import "core:testing"
import destruction "entasis:destruction"
import vectors "entasis:math"
import physics "entasis:physics"
import assets "entasis_examples:showcases/destruction_assets"
import blast_cover "entasis_examples:showcases/destruction_blast_cover"

Visual_Blast_Structure :: struct
{
	exposure: [blast_cover.SOURCE_COUNT]f32,
	loose_mass: [blast_cover.SOURCE_COUNT]f64,
	contact: blast_cover.Blast_Sample,
	support_releases: int,
}

@(test)
visual_input_blast_structure :: proc(t: ^testing.T)
{
	canonical: Visual_Blast_Structure;
	for transform in 0 ..< 3
	{
		owner: blast_cover.Case;
		defer testing.expect_value(t, blast_cover.case_destroy(&owner), physics.Status.Ok);
		if !testing.expect_value(t, blast_cover.case_create(&owner), physics.Status.Ok)
		{
			return;
		}
		frame: physics.Rigid_Pose = visual_input_fixture_pose(transform);
		for body, source in owner.body_handles[:owner.token_count]
		{
			state, read := physics.body_get(&owner.world, body);
			// the protected reference stays outside the shock radius in every pose.
			// its small distant chips are covered separately by the shipped-scene test
			if source == 2
			{
				state.pose.position.x += blast_cover.BLAST_RADIUS+4;
			}
			if !testing.expect_value(t, read, physics.Status.Ok) || !testing.expect_value(t, physics.body_set_pose(&owner.world, body,
				physics.pose(physics.rigid_pose_transform(state.pose.position, frame), frame.orientation)), physics.Status.Ok)
			{
				return;
			}
		}
		owner.charge = physics.rigid_pose_transform(assets.COURTYARD_CHARGE, frame);
		geometry, routed := destruction.session_geometry(&owner.session, owner.tokens[0]);
		body, contact_read := physics.body_get(&owner.world, owner.body_handles[0]);
		if !testing.expect_value(t, routed, destruction.Session_Status.Ok) || !testing.expect_value(t, contact_read, physics.Status.Ok)
		{
			return;
		}
		contact_part: int = 4;
		member: destruction.Chunk_ID = geometry.members[contact_part];
		contact, sampled := blast_cover.case_blast_sample(&owner, geometry.local_center, geometry.asset.chunks[int(member)],
			owner.body_handles[0], body, i32(contact_part));
		if !testing.expect_value(t, sampled, physics.Status.Ok) || !testing.expect_value(t, contact.exposure, f32(1))
		{
			return;
		}
		inverse: physics.Quaternion = vectors.quaternion_conjugate(frame.orientation);
		contact.point = physics.rigid_pose_transform_by_inverse(contact.point, frame);
		contact.normal = vectors.quaternion_transform(contact.normal, inverse);
		contact.impulse = vectors.quaternion_transform(contact.impulse, inverse);
		untouched: Visual_Untouched_Pair;
		defer visual_untouched_pair_release(&untouched);
		protected_root: destruction.Fracture_Token = owner.tokens[2];
		captured: physics.Status = visual_untouched_pair_capture(t, &owner.session, protected_root, {3, 4}, &untouched, damage_fraction=0.25);
		if !testing.expect_value(t, captured, physics.Status.Ok) ||
			!testing.expect_value(t, blast_cover.case_detonate(&owner), physics.Status.Ok)
		{
			return;
		}
		matched: physics.Status = visual_untouched_pair_match(t, &owner.session, owner.tokens[:owner.token_count], &untouched);
		if !testing.expect_value(t, matched, physics.Status.Ok)
		{
			return;
		}
		actual: Visual_Blast_Structure = {exposure=owner.last_exposure, contact=contact, support_releases=owner.support_release_count};
		for body, index in owner.body_handles[:owner.token_count]
		{
			state, read := physics.body_get(&owner.world, body);
			if !testing.expect_value(t, read, physics.Status.Ok)
			{
				return;
			}
			if state.local_inertia.inverse_mass > 0
			{
				actual.loose_mass[owner.token_sources[index]] += 1/f64(state.local_inertia.inverse_mass);
			}
		}
		fmt.printfln("Blast transformed structure pose=%d cuts=%d numerical=%d support_releases=%d loose_mass=%v contact=%v",
			transform, owner.successful_member_count, owner.numerical_refusal_count, actual.support_releases, actual.loose_mass, actual.contact.point);
		if !testing.expect(t, owner.successful_member_count > 2 && actual.support_releases > 0 && actual.exposure[1] > actual.exposure[2])
		{
			return;
		}
		if transform == 0
		{
			canonical = actual;
		}
		else
		{
			testing.expect_value(t, actual.support_releases, canonical.support_releases);
			testing.expectf(t, abs(actual.contact.distance-canonical.contact.distance) < 0.00002 &&
				vectors.vector3_length(vectors.vector3_subtract(actual.contact.point, canonical.contact.point)) < 0.00002 &&
				vectors.vector3_length(vectors.vector3_subtract(actual.contact.normal, canonical.contact.normal)) < 0.00002 &&
				vectors.vector3_length(vectors.vector3_subtract(actual.contact.impulse, canonical.contact.impulse)) < 0.0002,
				"Blast transform=%d sampled local contact=%v expected=%v", transform, actual.contact, canonical.contact);
			for source in 0 ..< len(actual.exposure)
			{
				testing.expectf(t, abs(actual.exposure[source]-canonical.exposure[source]) < 0.00002,
					"Blast transform=%d source=%d exposure=%g expected=%g", transform, source, actual.exposure[source], canonical.exposure[source]);
				testing.expectf(t, abs(actual.loose_mass[source]-canonical.loose_mass[source]) < 0.002,
					"Blast transform=%d source=%d loose mass=%g expected=%g", transform, source, actual.loose_mass[source], canonical.loose_mass[source]);
			}
		}
	}
}
