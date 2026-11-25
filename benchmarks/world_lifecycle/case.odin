package world_lifecycle

import memory "entasis:memory"
import threading "entasis:threading"

import workload "entasis_tools:benchmark/workload"

import physics "entasis:physics"
import cook "entasis:cooking"

CYCLES :: 20;
BODY_COUNT :: 2048;
COMPONENTS :: [5]string{"initialization", "growth", "cooking_import", "clear_reuse", "destruction"};
Geometry :: struct
{
	points: [8]physics.Vector3,
	triangles: [2]physics.Triangle,
	children: [2]cook.Cooked_Compound_Child,
}
Owner :: struct
{
	world: physics.World,
	cooking: cook.Cooking_Context,
	hull: cook.Cooked_Hull,
	mesh: cook.Cooked_Mesh,
	compound: cook.Cooked_Compound,
	box: physics.Shape_Handle,
	imported: [3]physics.Shape_Handle,
}
Result :: struct
{
	elapsed: [5]f64,
	world_native_bytes, worker_native_bytes, cooking_native_bytes: u64,
}

// caller-owned status storage keeps result checking outside each timed region.
// shape/body inputs and operation counts are fixed by this fixture
populate :: proc(owner: ^Owner, statuses: ^[BODY_COUNT*2+2]physics.Status)
{
	value: physics.Box = physics.box(1, 1, 1);
	owner.box, statuses[0] = physics.shape_add(&owner.world, value);
	inertia: physics.Body_Inertia;
	inertia, statuses[1] = physics.shape_inertia(value, 1);
	constraint: physics.One_Body_Linear_Motor = {target_velocity={1, 0, 0}, settings={maximum_force=10, damping=1}};
	for i in 0..<BODY_COUNT
	{
		body: physics.Body_Handle;
		body, statuses[2+i*2] = physics.body_add(&owner.world, physics.body_dynamic(owner.box, inertia,
			physics.pose({f32(i%32)*2, 2, f32(i/32)*2}), {}, physics.body_activity(-1, 255)));
		_, statuses[3+i*2] = physics.constraint_add(&owner.world, []physics.Body_Handle{body}, constraint);
	}
}

validate_world :: proc(owner: ^Owner) -> physics.Status
{
	stats: physics.World_Stats;
	status: physics.Status;
	stats, status = physics.world_stats(&owner.world);
	if status != .Ok
	{
		return status;
	}
	if stats.active_bodies != BODY_COUNT || stats.active_constraints != BODY_COUNT || stats.sleeping_bodies != 0
	{
		return .Invalid_Argument;
	}
	return .Ok;
}

measure_pools :: proc(owner: ^Owner, result: ^Result)
{
	pool: ^physics.Buffer_Pool;
	pool_status: physics.Status;
	pool, pool_status = physics.world_borrow_pool(&owner.world);
	workload.extension_require(pool_status, "lifecycle pool");
	result.world_native_bytes = max(result.world_native_bytes, memory.buffer_pool_total_allocated_byte_count(pool));
	dispatcher: ^physics.Dispatcher;
	dispatcher_status: physics.Status;
	dispatcher, dispatcher_status = physics.world_borrow_dispatcher(&owner.world);
	workload.extension_require(dispatcher_status, "lifecycle dispatcher");
	worker_bytes: u64;
	if dispatcher != nil
	{
		for i in 0..<dispatcher.worker_count
		{
			worker: ^memory.Buffer_Pool;
			status: threading.Threading_Status;
			worker, status = dispatcher.worker_pool(dispatcher, i);
			if status != .Ok
			{
				panic("lifecycle worker pool");
			}
			worker_bytes += memory.buffer_pool_total_allocated_byte_count(worker);
		}
	}
	result.worker_native_bytes = max(result.worker_native_bytes, worker_bytes);
	result.cooking_native_bytes = max(result.cooking_native_bytes, memory.buffer_pool_total_allocated_byte_count(&owner.cooking.pool));
}

fixture_geometry :: proc() -> Geometry
{
	return {
		points={{-1, -1, -1}, {1, -1, -1}, {-1, 1, -1}, {1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, 1}},
		triangles={physics.triangle({-2, 0, -2}, {2, 0, -2}, {2, 0, 2}), physics.triangle({-2, 0, -2}, {2, 0, 2}, {-2, 0, 2})},
		children={{local_pose=physics.pose({-2, 0, 0}), shape_slot=0}, {local_pose=physics.pose({2, 0, 0}), shape_slot=1}},
	};
}

world_description :: proc(workers: int) -> physics.World_Description
{
	desc: physics.World_Description = physics.world_description_default();
	desc.threading.worker_count = i32(workers);
	desc.capacity.bodies = 128;
	desc.capacity.constraints = 128;
	desc.capacity.initial_constraints_per_type_batch = 128;
	return desc;
}

initialize :: proc(owner: ^Owner, desc: physics.World_Description, statuses: ^[2]physics.Status)
{
	statuses[0] = physics.world_init(&owner.world, desc);
	statuses[1] = cook.cooking_context_init(&owner.cooking);
}

import_cooked :: proc(owner: ^Owner, geometry: ^Geometry, statuses: ^[6]physics.Status)
{
	owner.hull, statuses[0] = cook.cook_hull(&owner.cooking, geometry.points[:]);
	owner.mesh, statuses[1] = cook.cook_mesh(&owner.cooking, geometry.triangles[:]);
	owner.compound, statuses[2] = cook.cook_compound(&owner.cooking, geometry.children[:]);
	owner.imported[0], statuses[3] = cook.cooked_hull_import(&owner.world, &owner.hull);
	owner.imported[1], statuses[4] = cook.cooked_mesh_import(&owner.world, &owner.mesh);
	slots: [2]physics.Shape_Handle = {owner.imported[0], owner.box};
	owner.imported[2], statuses[5] = cook.cooked_compound_import(&owner.world, &owner.compound, slots[:]);
}

clear_repopulate :: proc(owner: ^Owner, statuses: ^[BODY_COUNT*2+2]physics.Status) -> physics.Status
{
	status: physics.Status = physics.world_clear(&owner.world);
	populate(owner, statuses);
	return status;
}

destroy :: proc(owner: ^Owner, statuses: ^[5]physics.Status)
{
	statuses[0] = physics.world_destroy(&owner.world);
	statuses[1] = cook.cooked_compound_destroy(&owner.compound);
	statuses[2] = cook.cooked_mesh_destroy(&owner.mesh);
	statuses[3] = cook.cooked_hull_destroy(&owner.hull);
	statuses[4] = cook.cooking_context_destroy(&owner.cooking);
}
