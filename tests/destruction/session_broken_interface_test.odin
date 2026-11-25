#+vet !unused-imports

package destruction_tests

import "core:math"
import "core:testing"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

@(test)
cut_bonds_broken_external_interface_removes_only_known_broken_bond :: proc (t: ^testing.T)
{
	fixture: Asset_Test_Fixture;
	if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
	{
		return;
	}
	defer asset_test_fixture_destroy(&fixture);
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position.z = -1;
	chunks[1].local_pose.position.z = 1;
	bonds: [1]destruction.Bond = {{a=0, b=1, normal={0, 0, 1}, area=4, strength=8}};
	asset: destruction.Asset;
	asset_status: destruction.Asset_Status;
	asset, asset_status = destruction.asset_create(&fixture.ctx,
		{chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
	if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
	{
		return;
	}
	defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
	vertices: [4]physics.Vector3 = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
	interfaces: [1]destruction.Bond_Interface = {{vertices=vertices[:]}};
	cuts: [1]destruction.Chunk_ID = {0};
	storage: Cut_Bonds_Test_Storage;
	status: destruction.Cut_Bonds_Status;
	_, status = destruction.cut_bonds_prepare(&asset, {normal={1, 0, 0}}, cuts[:], interfaces[:],
		cut_bonds_test_workspace(&storage));
	testing.expect_value(t, status, destruction.Cut_Bonds_Status.Ambiguous_Cut);
	health: [1]f32 = {3};
	_, status = destruction.cut_bonds_prepare(&asset, {normal={1, 0, 0}}, cuts[:], interfaces[:],
		cut_bonds_test_workspace(&storage), health[:]);
	testing.expect_value(t, status, destruction.Cut_Bonds_Status.Ambiguous_Cut);
	health[0] = 0;
	result: destruction.Cut_Bonds_Result;
	result, status = destruction.cut_bonds_prepare(&asset, {normal={1, 0, 0}}, cuts[:], interfaces[:],
		cut_bonds_test_workspace(&storage), health[:]);
	if !testing.expect_value(t, status, destruction.Cut_Bonds_Status.Ok) || !testing.expect_value(t, len(result.edits), 1)
	{
		return;
	}
	testing.expect_value(t, result.edits[0].bond, destruction.Bond_ID(0));
	testing.expect_value(t, len(result.edits[0].replacements), 0);
	testing.expect_value(t, len(result.interfaces), 0);
	testing.expect_value(t, asset.bonds[0], bonds[0]);
	testing.expect_value(t, vertices, [4]physics.Vector3{{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}});
	for invalid in ([4]f32{-1, 9, math.nan_f32(), math.inf_f32(1)})
	{
		health[0] = invalid;
		_, status = destruction.cut_bonds_prepare(&asset, {normal={1, 0, 0}}, cuts[:], interfaces[:],
			cut_bonds_test_workspace(&storage), health[:]);
		testing.expect_value(t, status, destruction.Cut_Bonds_Status.Invalid_Argument);
	}
	oversized: [2]f32;
	_, status = destruction.cut_bonds_prepare(&asset, {normal={1, 0, 0}}, cuts[:], interfaces[:],
		cut_bonds_test_workspace(&storage), oversized[:]);
	testing.expect_value(t, status, destruction.Cut_Bonds_Status.Invalid_Argument);
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_cut_detached_component_preserves_sibling_and_residual_health :: proc (t: ^testing.T)
	{
		fixture: Asset_Test_Fixture;
		if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
		{
			return;
		}
		defer asset_test_fixture_destroy(&fixture);
		chunks: [4]destruction.Chunk;
		bonds: [3]destruction.Bond;
		vertices: [3][4]physics.Vector3;
		interfaces: [3]destruction.Bond_Interface;
		for &chunk, index in chunks
		{
			chunk = asset_test_chunk();
			chunk.local_pose.position = {2, 0, -3 + f32(index) * 2};
		}
		for &bond, index in bonds
		{
			z: f32 = -2 + f32(index) * 2;
			bond = {a=destruction.Chunk_ID(index), b=destruction.Chunk_ID(index + 1),
				centroid={2, 0, z}, normal={0, 0, 1}, area=4, strength=8};
			vertices[index] = {{1, -1, z}, {3, -1, z}, {3, 1, z}, {1, 1, z}};
			interfaces[index] = {vertices=vertices[index][:]};
		}
		asset: destruction.Asset;
		asset_status: destruction.Asset_Status;
		asset, asset_status = destruction.asset_create(&fixture.ctx,
			{chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		pool: physics.Buffer_Pool;
		if !testing.expect_value(t, physics.buffer_pool_init_with_allocator(&pool, context.allocator, 128, 1), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.buffer_pool_destroy(&pool), physics.Status.Ok);
		world: physics.World;
		description: physics.World_Description = physics.world_description_default();
		description.gravity = {};
		if !testing.expect_value(t, physics.world_init_with_pool_and_allocation_scope(&world, description, &pool, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		session: destruction.Session;
		if !testing.expect_value(t, destruction.session_init(&session, {world=&world, allocator=context.allocator,
			worker_count=1, jobs_per_worker=8, bytes_per_worker=1 << 24}), destruction.Session_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		root: destruction.Fracture_Token;
		status: destruction.Session_Status;
		root, status = destruction.session_create_compound(&session, {asset=&asset, interfaces=interfaces[:],
			pose=physics.pose({11, 13, -7}), velocity=physics.velocity({3, -2, 1}, {0.1, 0.2, 0.3}),
			activity=physics.body_activity(0.01, 64), material=physics.material_default()});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		damage: [3]destruction.Session_Damage = {{bond=0, amount=2}, {bond=1, amount=8}, {bond=2, amount=3}};
		_, status = destruction.session_submit_damage(&session, root, damage[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_commit(&session, 1);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		changes: []destruction.Session_Change = destruction.session_changes(&session);
		if !testing.expect_value(t, len(changes[0].children), 2)
		{
			return;
		}
		_, status = destruction.session_change_asset_plane(nil, 0);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		_, status = destruction.session_change_asset_plane(&session, 0);
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		left, sibling: destruction.Fracture_Token = changes[0].children[0], changes[0].children[1];
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		sibling_body: physics.Body_Handle;
		sibling_status: destruction.Session_Status;
		sibling_body, sibling_status = destruction.session_body(&session, sibling);
		testing.expect_value(t, sibling_status, destruction.Session_Status.Ok);
		before: physics.Body_State;
		before_status: physics.Status;
		before, before_status = physics.body_get(&world, sibling_body);
		testing.expect_value(t, before_status, physics.Status.Ok);
		left_view: destruction.Session_Component_View;
		left_view, status = destruction.session_component_view(&session, left);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, len(left_view.interfaces), 3);
		testing.expect_value(t, len(left_view.interfaces[0].vertices), 4);
		for vertex, index in left_view.interfaces[0].vertices
		{
			testing.expect_value(t, vertex, vertices[0][index]);
		}
		left_body: physics.Body_Handle = left_view.body;
		parent_before: physics.Body_State;
		parent_before, before_status = physics.body_get(&world, left_body);
		testing.expect_value(t, before_status, physics.Status.Ok);
		joint: physics.Constraint_Handle;
		joint, before_status = physics.constraint_add_1(&world, left_body,
			physics.One_Body_Linear_Motor{settings=physics.motor_settings(100, 1)});
		if !testing.expect_value(t, before_status, physics.Status.Ok)
		{
			return;
		}
		defer physics.constraint_remove(&world, joint);
		expected_joint: physics.Constraint_Info;
		expected_joint, before_status = physics.constraint_inspect(&world, joint);
		testing.expect_value(t, before_status, physics.Status.Ok);
		_, status = destruction.session_submit_cut(&session, left, {normal={1, 0, 0}}, 91, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_component_view(&session, left);
		testing.expect_value(t, status, destruction.Session_Status.Busy);
		sibling_view: destruction.Session_Component_View;
		sibling_view, status = destruction.session_component_view(&session, sibling);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, sibling_view.body, sibling_body);
		testing.expect_value(t, len(sibling_view.geometry.members), 2);
		count: int;
		count, status = destruction.session_commit(&session, 1, .Reject_Connected);
		testing.expect_value(t, status, destruction.Session_Status.Pending);
		testing.expect_value(t, count, 0);
		testing.expect_value(t, session.last_commit_result.status, destruction.Commit_Status.External_Constraint);
		testing.expect_value(t, len(destruction.session_changes(&session)), 0);
		testing.expect_value(t, session_test_identity_object(&session, left).detached.length, i32(0));
		parent_after: physics.Body_State;
		parent_after, before_status = physics.body_get(&world, left_body);
		testing.expect_value(t, before_status, physics.Status.Ok);
		testing.expect_value(t, parent_after, parent_before);
		retained_joint: physics.Constraint_Info;
		retained_joint, before_status = physics.constraint_inspect(&world, joint);
		testing.expect_value(t, before_status, physics.Status.Ok);
		testing.expect_value(t, retained_joint, expected_joint);
		count, status = destruction.session_commit(&session, 1, .Detach_And_Report);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
		{
			return;
		}
		changes = destruction.session_changes(&session);
		if testing.expect_value(t, changes[0].output.detached_count, 1)
		{
			testing.expect_value(t, changes[0].output.detached[0], expected_joint);
		}
		_, before_status = physics.constraint_inspect(&world, joint);
		testing.expect(t, before_status != .Ok);
		joint = physics.constraint_handle_invalid();
		_, status = destruction.session_component_view(&session, left);
		testing.expect_value(t, status, destruction.Session_Status.Stale);
		if !testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok) ||
			!testing.expect_value(t, len(changes[0].children), 2)
		{
			return;
		}
		asset_plane: cooking.Convex_Clip_Plane;
		asset_plane, status = destruction.session_change_asset_plane(&session, 0);
		testing.expect_value(t, status, destruction.Session_Status.Ok);
		testing.expect_value(t, asset_plane, cooking.Convex_Clip_Plane{normal={1, 0, 0}, offset=2});
		revision: ^destruction.Asset_Revision = changes[0].asset_revision;
		if !testing.expect(t, revision != nil)
		{
			return;
		}
		testing.expect_value(t, len(revision.cuts), 2);
		testing.expect_value(t, len(revision.bond_parents), 3);
		for ancestor in revision.bond_parents
		{
			testing.expect(t, ancestor != 1);
		}
		testing.expect_value(t, revision.asset.bonds[2], asset.bonds[2]);
		mass: f32;
		interior_faces: int;
		for child, index in changes[0].children
		{
			view: destruction.Session_Component_View;
			view, status = destruction.session_component_view(&session, child);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			testing.expect_value(t, view.body, changes[0].output.fragments[index].body);
			geometry: destruction.Session_Geometry = view.geometry;
			testing.expect_value(t, len(geometry.members), 2);
			mass += geometry.mass;
			for member in geometry.members
			{
				faces: []destruction.Session_Face_Kind;
				faces_status: destruction.Session_Status;
				faces, faces_status = destruction.session_chunk_faces(&session, child, member);
				testing.expect_value(t, faces_status, destruction.Session_Status.Ok);
				for face in faces
				{
					if face == .Fracture
					{
						interior_faces += 1;
					}
				}
			}

		}
		testing.expect_value(t, mass, f32(2));
		testing.expect_value(t, interior_faces, 4);
		sibling_view, status = destruction.session_component_view(&session, sibling);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, sibling_view.body, sibling_body);
		for member in sibling_view.geometry.members
		{
			faces: []destruction.Session_Face_Kind;
			faces_status: destruction.Session_Status;
			faces, faces_status = destruction.session_chunk_faces(&session, sibling, member);
			testing.expect_value(t, faces_status, destruction.Session_Status.Ok);
			for face in faces
			{
				testing.expect_value(t, face, destruction.Session_Face_Kind.Exterior);
			}
		}

		first: destruction.Fracture_Token = changes[0].children[0];
		view: destruction.Session_Component_View;
		view, status = destruction.session_component_view(&session, first);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		if !testing.expect_value(t, len(view.bond_health), 3) || !testing.expect_value(t, len(view.interfaces), 3)
		{
			return;
		}
		testing.expect_value(t, view.bond_health[0], f32(3));
		testing.expect_value(t, view.bond_health[1], f32(3));
		testing.expect_value(t, view.bond_health[2], f32(5));
		for index: int = 0; index < 2; index += 1
		{
			testing.expect_value(t, revision.asset.bonds[index].area, f32(2));
			testing.expect_value(t, len(view.interfaces[index].vertices), 4);
			for vertex in view.interfaces[index].vertices
			{
				testing.expect(t, (vertex.x - 2) * (revision.asset.bonds[index].centroid.x - 2) >= 0);
				testing.expect_value(t, vertex.z, f32(-2));
			}
		}
		if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		_, status = destruction.session_change_asset_plane(&session, 0);
		testing.expect_value(t, status, destruction.Session_Status.Invalid_Argument);
		after_body: physics.Body_Handle;
		after_body, _ = destruction.session_body(&session, sibling);
		after: physics.Body_State;
		after_status: physics.Status;
		after, after_status = physics.body_get(&world, after_body);
		testing.expect_value(t, after_status, physics.Status.Ok);
		testing.expect_value(t, after_body, sibling_body);
		testing.expect_value(t, after, before);
		// accumulated health remains observable through later public damage calls
		for dose: int = 0; dose < 2; dose += 1
		{
			commands: [1]destruction.Session_Damage = {{bond=0, amount=2 if dose == 0 else 1}};
			_, status = destruction.session_submit_damage(&session, first, commands[:]);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
			{
				return;
			}
			_, status = destruction.session_commit(&session, 1);
			if !testing.expect_value(t, status, destruction.Session_Status.Ok)
			{
				return;
			}
			changes = destruction.session_changes(&session);
			testing.expect_value(t, len(changes[0].children), 0 if dose == 0 else 2);
			testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
		}
		after, _ = physics.body_get(&world, sibling_body);
		testing.expect_value(t, after, before);
		testing.expect_value(t, asset.bonds[1], bonds[1]);

		// a second recut removes real contacts without allocating a detached report
		session_test_contact_floor(t, &world, sibling_body);
		_, status = destruction.session_submit_cut(&session, sibling, {normal={1, 0, 0}}, 92, jobs_test_limits());
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_execute(&session), destruction.Session_Status.Ok)
		{
			return;
		}
		count, status = destruction.session_commit(&session, 1, .Reject_Connected);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) || !testing.expect_value(t, count, 1)
		{
			return;
		}
		changes = destruction.session_changes(&session);
		testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok);
		testing.expect_value(t, len(changes[0].children), 2);
		testing.expect_value(t, changes[0].output.detached_count, 0);
		testing.expect_value(t, session_test_identity_object(&session, sibling).detached.length, i32(0));
		testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok);
	}
}

when simulation.PRECISION_MODE == .Float_Coordinates
{
	@(test)
	session_member_fracture_recuts_children_preserving_interface_health :: proc (t: ^testing.T)
	{
		f: Revision_Lifecycle_Fixture;
		defer revision_lifecycle_destroy(t, &f);
		if !testing.expect_value(t, revision_lifecycle_init(t, &f, context.allocator, anchor=.World), destruction.Session_Status.Ok)
		{
			return;
		}
		damage: [1]destruction.Session_Damage = {{bond=0, amount=5}};
		_, status := destruction.session_submit_damage(&f.session, f.root, damage[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		planes: [4]cooking.Convex_Clip_Plane = {
			{normal={1, 0, 0}, offset=0.55}, {normal={-1, 0, 0}, offset=0.55},
			{normal={0, 1, 0}, offset=0.45}, {normal={0, -1, 0}, offset=0.45},
		};
		member_fracture_test_planes(&f.session, f.root, planes[:]);
		limits: destruction.Fracture_Limits = member_fracture_test_limits();
		_, status = destruction.session_submit_member_fracture(&f.session, f.root,
			{chunk=1, planes=planes[:], plane_id=39, cohesion_strength_per_area=10}, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		first: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		if !testing.expect_value(t, first.cut_status, destruction.Runtime_Cut_Status.Ok) ||
			!testing.expect_value(t, len(first.children), 2)
		{
			return;
		}
		chip: destruction.Fracture_Token = first.fracture_chip;
		chip_id: destruction.Chunk_ID = first.asset_revision.partition.chip;
		support: destruction.Fracture_Token = first.children[0] if first.children[0] != chip else first.children[1];
		view, _ := destruction.session_component_view(&f.session, support);
		support_object: ^destruction.Session_Object = session_test_identity_object(&f.session, support);
		testing.expect_value(t, support_object.cluster.surfaces.memory[0].depth, u32(0));
		testing.expect_value(t, support_object.cluster.surfaces.memory[1].depth, u32(1));
		inherited_health, inherited_area: f32;
		internal: destruction.Bond_ID = destruction.ASSET_BOND_PARENT_NONE;
		for parent, index in first.asset_revision.bond_parents
		{
			bond: destruction.Bond = view.geometry.asset.bonds[index];
			if parent == 0
			{
				inherited_health += view.bond_health[index];
				inherited_area += bond.area;
			}
			else if bond.a == 1 || bond.b == 1
			{
				internal = destruction.Bond_ID(index);
			}
		}
		testing.expect(t, abs(inherited_area - (4 - 1.1*0.9)) < 2e-5);
		testing.expect(t, abs(inherited_health - inherited_area * 0.75) < 2e-5);
		if !testing.expect(t, internal >= 0)
		{
			return;
		}
		dose: f32 = view.bond_health[int(internal)];
		chip_body, _ := destruction.session_body(&f.session, chip);
		testing.expect_value(t, physics.body_set_velocity(&f.world, chip_body, {linear={0, 0, 2}}), physics.Status.Ok);
		chip_before, _ := physics.body_get(&f.world, chip_body);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		damage[0] = {bond=internal, amount=dose};
		_, status = destruction.session_submit_damage(&f.session, support, damage[:]);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok) ||
			!testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		view, status = destruction.session_component_view(&f.session, support);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		testing.expect_value(t, view.bond_health[int(internal)], f32(0));
		planes = {
			{normal={-1, 0, 0}, offset=-0.55}, {normal={0, 0, -1}, offset=-1.1},
			{normal={0, 1, 0}, offset=0.63}, {normal={1, 0, 0}, offset=2},
		};
		member_fracture_test_planes(&f.session, support, planes[:]);
		_, status = destruction.session_submit_member_fracture(&f.session, support,
			{chunk=1, planes=planes[:], plane_id=39, cohesion_strength_per_area=10}, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		second: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		if !testing.expect_value(t, second.cut_status, destruction.Runtime_Cut_Status.Ok)
		{
			return;
		}
		replacement: destruction.Fracture_Token = second.children[0];
		view, _ = destruction.session_component_view(&f.session, replacement);
		for parent, index in second.asset_revision.bond_parents
		{
			if parent == internal
			{
				testing.expect_value(t, view.bond_health[index], f32(0));
			}
		}
		chip_after, _ := physics.body_get(&f.world, chip_body);
		testing.expect_value(t, chip_after, chip_before);
		identity, _ := destruction.session_body_identity(&f.session, chip_body);
		testing.expect_value(t, identity, chip);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);

		planes = {
			{normal={0, 0, 1}, offset=0.9}, {normal={1, 0, 0}, offset=2},
			{normal={0, 1, 0}, offset=2}, {normal={-1, 0, 0}, offset=2},
		};
		member_fracture_test_planes(&f.session, chip, planes[:]);
		_, status = destruction.session_submit_member_fracture(&f.session, chip,
			{chunk=chip_id, planes=planes[:], plane_id=39, cohesion_strength_per_area=10}, limits);
		if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
			!testing.expect_value(t, member_fracture_test_execute(&f.session), destruction.Session_Status.Ok)
		{
			return;
		}
		loose_change: destruction.Session_Change = destruction.session_changes(&f.session)[0];
		if !testing.expect_value(t, loose_change.cut_status, destruction.Runtime_Cut_Status.Ok)
		{
			return;
		}
		loose_body, _ := destruction.session_body(&f.session, loose_change.fracture_chip);
		loose_state, _ := physics.body_get(&f.world, loose_body);
		testing.expect_value(t, loose_state.velocity, chip_before.velocity);
		testing.expect_value(t, destruction.session_acknowledge_changes(&f.session), destruction.Session_Status.Ok);
		member_fracture_test_recut_narrow_cohesion(t);
	}

	member_fracture_test_recut_narrow_cohesion :: proc (t: ^testing.T)
	{
		fixture: Asset_Test_Fixture;
		if !testing.expect_value(t, asset_test_fixture_init(&fixture), physics.Status.Ok)
		{
			return;
		}
		defer asset_test_fixture_destroy(&fixture);
		chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
		chunks[0].local_pose.position, chunks[0].anchor = {0, 64, -1}, .World;
		chunks[1].local_pose.position = {0, 64, 1};
		bonds: [1]destruction.Bond = {{a=0, b=1, centroid={0, 64, 0}, normal={0, 0, 1}, area=4, strength=8}};
		asset, asset_status := destruction.asset_create(&fixture.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=fixture.slots[:]});
		if !testing.expect_value(t, asset_status, destruction.Asset_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.asset_destroy(&asset), destruction.Asset_Status.Ok);
		world: physics.World;
		description: physics.World_Description = physics.world_description_default();
		description.gravity, description.allocator = {}, context.allocator;
		if !testing.expect_value(t, physics.world_init_with_allocation_scope(&world, description, .All_Owned), physics.Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, physics.world_destroy(&world), physics.Status.Ok);
		session: destruction.Session;
		if !testing.expect_value(t, destruction.session_init(&session,
			{world=&world, allocator=context.allocator, worker_count=1, jobs_per_worker=8, bytes_per_worker=1 << 26}),
			destruction.Session_Status.Ok)
		{
			return;
		}
		defer testing.expect_value(t, destruction.session_destroy(&session), destruction.Session_Status.Ok);
		ring: [4]physics.Vector3 = {{-1, 63, 0}, {1, 63, 0}, {1, 65, 0}, {-1, 65, 0}};
		interfaces: [1]destruction.Bond_Interface = {{vertices=ring[:]}};
		support, status := destruction.session_create_compound(&session, {
			asset=&asset, interfaces=interfaces[:], pose=physics.pose({}), material=physics.material_default(),
		});
		if !testing.expect_value(t, status, destruction.Session_Status.Ok)
		{
			return;
		}
		source: destruction.Chunk_ID = 1;
		prior_bond: destruction.Bond_ID = destruction.ASSET_BOND_PARENT_NONE;
		prior_area, prior_strength, prior_health: f64;
		for pass: int = 0; pass < 3; pass += 1
		{
			// two clipped faces create an internal X cap with a 0.02 m
			// Y span. at Y=64.98 its stored coordinates round inward
			planes: [4]cooking.Convex_Clip_Plane = {
				{normal={1, 0, 0}}, {normal={0, 1, 0}, offset=64.98},
				{normal={0, 0, 1}, offset=4}, {normal={0, 0, -1}, offset=2},
			};
			if pass > 0
			{
				// remove successive Z slices and leave a piece of the same
				// real cohesive interface attached to the unchanged peer
				planes[0] = {normal={0, 0, -1}, offset=-2 + f64(pass) * 0.5};
				planes[1] = {normal={0, 1, 0}, offset=66};
			}
			member_fracture_test_planes(&session, support, planes[:]);
			_, status = destruction.session_submit_member_fracture(&session, support,
				{chunk=source, planes=planes[:], plane_id=51, cohesion_strength_per_area=10},
				member_fracture_test_limits());
			if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
				!testing.expect_value(t, member_fracture_test_execute(&session), destruction.Session_Status.Ok)
			{
				return;
			}
			changes: []destruction.Session_Change = destruction.session_changes(&session);
			if !testing.expect_value(t, len(changes), 1) ||
				!testing.expect_value(t, changes[0].cut_status, destruction.Runtime_Cut_Status.Ok)
			{
				return;
			}
			change: destruction.Session_Change = changes[0];
			next_support: destruction.Fracture_Token;
			for child in change.children
			{
				geometry, geometry_status := destruction.session_geometry(&session, child);
				if !testing.expect_value(t, geometry_status, destruction.Session_Status.Ok)
				{
					return;
				}
				for member in geometry.members
				{
					if member == source
					{
						next_support = child;
						break;
					}
				}
			}
			if !testing.expect(t, next_support.object != 0 && next_support != change.fracture_chip)
			{
				return;
			}
			support = next_support;
			view, view_status := destruction.session_component_view(&session, support);
			if !testing.expect_value(t, view_status, destruction.Session_Status.Ok)
			{
				return;
			}
			surviving: destruction.Bond_ID = destruction.ASSET_BOND_PARENT_NONE;
			for ancestor, index in change.asset_revision.bond_parents
			{
				bond: destruction.Bond = view.geometry.asset.bonds[index];
				if ancestor == prior_bond && (bond.a == source || bond.b == source)
				{
					if !testing.expect_value(t, surviving, destruction.ASSET_BOND_PARENT_NONE)
					{
						return;
					}
					surviving = destruction.Bond_ID(index);
				}
			}
			if !testing.expect(t, surviving >= 0)
			{
				return;
			}
			bond: destruction.Bond = view.geometry.asset.bonds[int(surviving)];
			interface: destruction.Bond_Interface = view.interfaces[int(surviving)];
			testing.expect_value(t, interface.numerics, destruction.Cut_Bond_Numerics.Partition);
			if !testing.expect(t, len(interface.vertices) >= 3)
			{
				return;
			}
			measured: f64 = cut_bonds_test_ring_area(interface.vertices, bond.normal);
			area, strength, health: f64 = f64(bond.area), f64(bond.strength), f64(view.bond_health[int(surviving)]);
			roundoff: f64 = 64 * f64(math.F32_EPSILON) * measured;
			if pass == 0
			{
				testing.expect(t, measured > 0.03 && measured < 0.05);
				testing.expectf(t, area > measured + roundoff,
					"produced narrow cohesion area %v, stored-ring area %v, relative tolerance %v", area, measured, roundoff);
			}
			else
			{
				testing.expect(t, area > 0 && area <= measured + roundoff && area < prior_area);
				testing.expect(t, strength > 0 && strength <= prior_strength * area / prior_area);
				testing.expect(t, health > 0 && health <= prior_health * area / prior_area);
			}
			prior_bond, prior_area, prior_strength, prior_health = surviving, area, strength, health;
			if !testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
			{
				return;
			}
			if pass == 0
			{
				damage: [1]destruction.Session_Damage = {{bond=prior_bond, amount=f32(health * 0.25)}};
				_, status = destruction.session_submit_damage(&session, support, damage[:]);
				if !testing.expect_value(t, status, destruction.Session_Status.Ok) ||
					!testing.expect_value(t, member_fracture_test_execute(&session), destruction.Session_Status.Ok) ||
					!testing.expect_value(t, destruction.session_acknowledge_changes(&session), destruction.Session_Status.Ok)
				{
					return;
				}
				view, view_status = destruction.session_component_view(&session, support);
				if !testing.expect_value(t, view_status, destruction.Session_Status.Ok)
				{
					return;
				}
				prior_health = f64(view.bond_health[int(prior_bond)]);
				testing.expect(t, prior_health > 0 && prior_health < health);
			}
		}
	}
}
