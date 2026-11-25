package convex_shards

import math "entasis:math"
import memory "entasis:memory"
import threading "entasis:threading"
import wide "entasis:internal/wide"

import core_math "core:math"
import "core:mem"
import "core:simd"
import simulation "entasis:internal/simulation"

GROUP_COUNT :: 64;
PAIR_CAPACITY :: GROUP_COUNT * 8;
MEASURED_PASSES :: 32;
WARMUP_PASSES :: 4;
SEED :: u32(41006);
MARGIN :: f32(0.1);

Ownership :: enum u8
{
	Shared,
	Separate,
}
OWNERSHIP_NAMES :: [Ownership]string{.Shared="shared", .Separate="separate"};
Contact_State :: enum u8
{
	Separated,
	Near,
	Overlap,
	Resting,
}
STATE_NAMES :: [Contact_State]string{.Separated="separated", .Near="near", .Overlap="overlap", .Resting="resting"};
GAPS :: [Contact_State]f32{.Separated=0.35, .Near=0.025, .Overlap=-0.35, .Resting=-0.002};
LANE_COUNTS :: [2]int{3, 8};

Scene :: struct
{
	pool: memory.Buffer_Pool,
	clones: [PAIR_CAPACITY*2]simulation.Convex_Hull,
	created: int,
	records: [PAIR_CAPACITY]simulation.Narrow_Phase_Convex_Direct_Record,
	kind_a, kind_b: [PAIR_CAPACITY]int,
	separate_payload_bytes: u64,
}
Worker_Result :: struct #align(64)
{
	status: simulation.Physics_Status,
	contacts: u64,
	checksum: f64,
}
Work :: struct
{
	records: [^]simulation.Narrow_Phase_Convex_Direct_Record,
	lanes, passes, workers: int,
	results: [64]Worker_Result,
}

scene_create :: proc(scene: ^Scene, bank: ^Hull_Bank, geometry: Geometry) -> simulation.Physics_Status
{
	if memory.buffer_pool_initialize(&scene.pool, 4096) != .Ok
	{
		return .Capacity_Missing;
	}
	for index: int = 0; index < PAIR_CAPACITY; index += 1
	{
		a, b: int = int(geometry), int(geometry);
		if geometry == .Mixed
		{
			a, b = index % BANK_COUNT, (index*5+3) % BANK_COUNT;
		}
		scene.kind_a[index], scene.kind_b[index] = a, b;
		for side: int = 0; side < 2; side += 1
		{
			kind: int = a;
			if side == 1
			{
				kind = b;
			}
			clone: ^simulation.Convex_Hull = &scene.clones[index*2+side];
			original: ^simulation.Convex_Hull = &bank.hulls[kind];
			status: simulation.Physics_Status = hull_copy(clone, original, &scene.pool);
			if status != .Ok
			{
				return status;
			}
			scene.created += 1;
			// check all logical bytes, including SIMD padding. pool allocations cannot alias
			// another live allocation. checking each clone against its source catches header copies
			if clone.points.memory == original.points.memory ||
				clone.bounding_planes.memory == original.bounding_planes.memory ||
				clone.face_start_indices.memory == original.face_start_indices.memory ||
				clone.face_vertex_indices.memory == original.face_vertex_indices.memory ||
				mem.compare_ptrs(clone.points.memory, original.points.memory, int(original.points.length)*size_of(wide.Vector3_Wide)) != 0 ||
				mem.compare_ptrs(clone.bounding_planes.memory, original.bounding_planes.memory, int(original.bounding_planes.length)*size_of(simulation.Hull_Bounding_Plane_Bundle)) != 0 ||
				mem.compare_ptrs(clone.face_start_indices.memory, original.face_start_indices.memory, int(original.face_start_indices.length)*4) != 0 ||
				mem.compare_ptrs(clone.face_vertex_indices.memory, original.face_vertex_indices.memory, int(original.face_vertex_indices.length)*4) != 0
			{
				return .Invalid_Description;
			}
			scene.separate_payload_bytes += bank.info[kind].payload_bytes;
		}
	}
	return .Ok;
}

scene_dispose :: proc(scene: ^Scene)
{
	for index: int = 0; index < scene.created; index += 1
	{
		_ = simulation.convex_hull_dispose(&scene.clones[index], &scene.pool);
	}
	_ = memory.buffer_pool_dispose(&scene.pool);
}

scene_prepare :: proc "contextless" (scene: ^Scene, bank: ^Hull_Bank, ownership: Ownership, state: Contact_State)
{
	seed: u32 = SEED;
	gaps: [Contact_State]f32 = GAPS;
	for index: int = 0; index < PAIR_CAPACITY; index += 1
	{
		angles: [2]f32;
		for side: int = 0; side < 2; side += 1
		{
			seed = seed*1664525+1013904223;
			angles[side] = (f32(seed >> 8)/16777216-0.5)*1.1;
		}
		qa: math.Quaternion = {0, core_math.sin(angles[0]*0.5), 0, core_math.cos(angles[0]*0.5)};
		qb: math.Quaternion = {0, core_math.sin(angles[1]*0.5), 0, core_math.cos(angles[1]*0.5)};
		a, b: int = scene.kind_a[index], scene.kind_b[index];
		top: math.Vector3 = math.quaternion_transform(bank.info[a].top, qa);
		bottom: math.Vector3 = math.quaternion_transform(bank.info[b].bottom, qb);
		offset: math.Vector3 = math.vector3_subtract(top, bottom);
		offset.y += gaps[state];
		ha, hb: ^simulation.Convex_Hull = &bank.hulls[a], &bank.hulls[b];
		if ownership == .Separate
		{
			ha, hb = &scene.clones[index*2], &scene.clones[index*2+1];
		}
		scene.records[index] = {pair_id=i32(index), speculative_margin=MARGIN,
			shape_data_a=ha, shape_data_b=hb,
			pose_a={orientation=qa}, pose_b={position=offset, orientation=qb}};
	}
}

// static disjoint group ranges. each result cache line has exactly one writer. the
// existing dispatcher supplies start/completion synchronization. geometry is immutable
collision_worker :: proc "contextless" (worker_index: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	work: ^Work = (^Work)(boundary.unmanaged_context);
	start: int = GROUP_COUNT*worker_index/work.workers;
	end: int = GROUP_COUNT*(worker_index+1)/work.workers;
	result: Worker_Result;
	for pass: int = 0; pass < work.passes; pass += 1
	{
		for group: int = start; group < end; group += 1
		{
			// the production entry overwrites both complete outputs before returning
			offset: wide.Vector3_Wide = ---;
			wide_value: simulation.Convex_4_Contact_Manifold_Wide = ---;
			status: simulation.Physics_Status = simulation.narrow_phase_hull_direct_test_group(
				work.records, group*8, work.lanes, &offset, &wide_value);
			if status != .Ok
			{
				result.status = status;
				work.results[worker_index] = result;
				return;
			}
			counts: wide.I32x8 = -(wide_value.contact_0_exists+wide_value.contact_1_exists+wide_value.contact_2_exists+wide_value.contact_3_exists);
			// consume every returned lane without dynamic extraction or reading an
			// inactive depth. fixed f32 depth reduction is only a benchmark checksum.
			// geometric correctness is checked separately outside the timer
			result.contacts += u64(simd.reduce_add_bisect(counts));
			depths: wide.F32x8 = simd.select(transmute(wide.Mask32x8)wide_value.contact_0_exists, wide_value.depth_0, wide.F32x8(0));
			result.checksum += f64(simd.reduce_add_bisect(depths));
		}
	}
	work.results[worker_index] = result;
}

work_dispatch :: proc(work: ^Work, dispatcher: ^threading.Thread_Dispatcher) -> simulation.Physics_Status
{
	work.results = {};
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(dispatcher);
	if boundary.dispatch(boundary, collision_worker, work.workers, work) != .Ok
	{
		return .Invalid_Description;
	}
	for index: int = 0; index < work.workers; index += 1
	{
		if work.results[index].status != .Ok
		{
			return work.results[index].status;
		}
	}
	return .Ok;
}
