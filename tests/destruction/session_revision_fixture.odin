package destruction_tests

import "core:mem"
import destruction "entasis:destruction"
import "core:testing"
import physics "entasis:physics"
import memory "entasis:memory"
import threading "entasis:threading"

Revision_Lifecycle_Fixture :: struct
{
	source: Asset_Test_Fixture,
	asset: destruction.Asset,
	world: physics.World,
	session: destruction.Session,
	vertices: [4]physics.Vector3,
	interfaces: [1]destruction.Bond_Interface,
	root: destruction.Fracture_Token,
}

revision_lifecycle_init :: proc (
	t: ^testing.T, f: ^Revision_Lifecycle_Fixture, allocator: mem.Allocator, job_limit: int = 64,
	anchor: destruction.Chunk_Anchor = .Free, workers: int = 1,
	dispatcher: ^threading.Thread_Dispatcher = nil, pose: ^physics.Rigid_Pose = nil,
	world_pool: ^memory.Buffer_Pool = nil,
	storage: destruction.Session_Revision_Storage = .Inherited_Prefix,
) -> destruction.Session_Status
{
	if asset_test_fixture_init(&f.source) != .Ok
	{
		return .Capacity_Missing;
	}
	chunks: [2]destruction.Chunk = {asset_test_chunk(), asset_test_chunk()};
	chunks[0].local_pose.position.z, chunks[0].anchor = -1, anchor;
	chunks[1].local_pose.position.z = 1;
	bonds: [1]destruction.Bond = {{a=0, b=1, normal={0, 0, 1}, area=4, strength=8}};
	asset_status: destruction.Asset_Status;
	f.asset, asset_status = destruction.asset_create(&f.source.ctx, {chunks=chunks[:], bonds=bonds[:], shape_slots=f.source.slots[:]});
	if asset_status != .Ok
	{
		return .Capacity_Missing;
	}
	f.vertices = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
	f.interfaces[0] = {vertices=f.vertices[:]};
	description: physics.World_Description = physics.world_description_default();
	description.allocator, description.gravity = context.allocator, {};
	world_status: physics.Status;
	if world_pool == nil
	{
		world_status = physics.world_init_with_allocation_scope(&f.world, description, .All_Owned);
	}
	else
	{
		world_status = physics.world_init_with_pool_and_allocation_scope(&f.world, description, world_pool, .All_Owned);
	}
	if world_status != .Ok
	{
		return .Capacity_Missing;
	}
	status: destruction.Session_Status = destruction.session_init(&f.session,
		{world=&f.world, allocator=allocator, worker_count=workers, dispatcher=dispatcher, jobs_per_worker=job_limit,
		bytes_per_worker=1 << 28, revision_storage=storage});
	if status != .Ok
	{
		return status;
	}
	f.root, status = destruction.session_create_compound(&f.session, {asset=&f.asset, interfaces=f.interfaces[:],
		pose=pose^ if pose != nil else physics.pose({}), material=physics.material_default()});
	return status;
}

revision_lifecycle_destroy :: proc (t: ^testing.T, f: ^Revision_Lifecycle_Fixture)
{
	testing.expect_value(t, destruction.session_destroy(&f.session), destruction.Session_Status.Ok);
	if f.world != nil
	{
		testing.expect_value(t, physics.world_destroy(&f.world), physics.Status.Ok);
	}
	if f.asset.state == .Ready
	{
		testing.expect_value(t, destruction.asset_destroy(&f.asset), destruction.Asset_Status.Ok);
	}
	if f.source.ctx.state == .Ready
	{
		asset_test_fixture_destroy(&f.source);
	}
}
