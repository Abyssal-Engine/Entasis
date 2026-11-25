package destruction_benchmark

import memory "entasis:memory"
import threading "entasis:threading"

import workload "entasis_tools:benchmark/workload"

import "base:runtime"
import "core:fmt"
import "core:math"
import "core:mem"
import "core:os"
import "core:time"
import cooking "entasis:cooking"
import destruction "entasis:destruction"
import physics "entasis:physics"
import simulation "entasis:internal/simulation"

FIXED_GROUPS :: 64;
FIXED_WARMUPS :: 4;
FIXED_PASSES :: 32;
Fixed_Phase :: enum u8
{
	None,
	Geometry,
	Job_Cook,
	Prepare,
}
FIXED_PHASE_NAMES :: [Fixed_Phase]string{.None="none", .Geometry="geometry", .Job_Cook="job_cook", .Prepare="prepare"};
FIXED_SCENES :: [7]Scene{.Geometry_Fixed, .Job_Cook_Fixed, .Prepare_Fixed,
	.Packing_Geometry_Fixed, .Packing_Job_Cook_Fixed, .Inertia_Job_Cook_Fixed, .Inertia_Prepare_Fixed};

fixed_phase :: proc "contextless" (scene: Scene) -> Fixed_Phase
{
	#partial switch scene
	{
	case .Geometry_Fixed, .Packing_Geometry_Fixed: return .Geometry;
	case .Job_Cook_Fixed, .Packing_Job_Cook_Fixed, .Inertia_Job_Cook_Fixed: return .Job_Cook;
	case .Prepare_Fixed, .Inertia_Prepare_Fixed: return .Prepare;
	}
	return .None;
}

// each worker owns its allocators, cooking contexts and idle one-worker World
Fixed_Worker :: struct
{
	probe: Representative_Allocation_Fault,
	ctx: cooking.Cooking_Context,
	cook: destruction.Fracture_Worker,
	metadata: cooking.Cooking_Context,
	pool: physics.Buffer_Pool,
	world: physics.World,
}
Fixed_Group :: struct
{
	points: [64]physics.Vector3,
	point_count: int,
	expected_volume: f64,
	hull: cooking.Cooked_Hull,
	job: destruction.Fracture_Job,
	publication: destruction.Fracture_Publication,
	cut: destruction.Runtime_Cut,
	shape: physics.Shape_Handle,
	parent: physics.Body_Handle,
	body: physics.Body_State,
	status: physics.Status,
	digest: u64,
}
Fixed_Work :: struct
{
	phase: Fixed_Phase,
	workers: []Fixed_Worker,
	groups: [FIXED_GROUPS]Fixed_Group,
	source: Runtime_Fixture,
	dispatcher: threading.Thread_Dispatcher,
}
Fixed_Sample :: struct
{
	elapsed_ns: i64,
	calls, groups, warmups, passes: int,
	digest, requests, backing_growth: u64,
	maximum_mass_error, maximum_center_error, maximum_tensor_error: f64,
}

// this is the Mixed_Thin cloud recipe used by representative_geometry, asset zero
fixed_geometry_cloud :: proc "contextless" (index: int, group: ^Fixed_Group)
{
	sides: [8]int = {4, 6, 8, 12, 16, 24, 32, 4};
	n: int = sides[index % 8];
	rx: f64 = 0.55 + 0.003 * f64(index);
	rz: f64 = rx * 0.8;
	half_y: f64 = 0.45;
	if index % 8 == 7
	{
		rx = 1.8 + 0.001 * f64(index);
		rz = 0.06;
		half_y = 0.06;
	}
	for vertex: int = 0; vertex < n; vertex += 1
	{
		angle: f64 = 2 * math.PI * f64(vertex) / f64(n) + 0.19;
		x, z: f32 = f32(rx * math.cos(angle)), f32(rz * math.sin(angle));
		group.points[2 * vertex] = {x, -f32(half_y), z};
		group.points[2 * vertex + 1] = {x, f32(half_y), z};
	}
	group.point_count = 2 * n;
	group.expected_volume = f64(n) * rx * rz * math.sin(2 * math.PI / f64(n)) * half_y;
}

fixed_worker_index :: proc "contextless" (work: ^Fixed_Work, group: int) -> int
{
	// use the same integer partitions as the dispatcher, including uneven counts
	return ((group + 1) * len(work.workers) - 1) / FIXED_GROUPS;
}

fixed_job_prepare :: proc (work: ^Fixed_Work, group_index: int, operations: u32) -> physics.Status
{
	group: ^Fixed_Group = &work.groups[group_index];
	worker: ^Fixed_Worker = &work.workers[fixed_worker_index(work, group_index)];
	request: destruction.Fracture_Request = {
		token={object=u64(group_index + 1), generation=1, revision=1},
		sequence=u64(group_index + 1), plane_id=u64(group_index + 1), mass=4,
		plane={normal={1, 0, 0}, offset=0.137}, source_depth=0,
	};
	limits: destruction.Fracture_Limits = {points=256, faces=128, indices=2048,
		cut_depth=2, fragments=2, output_bytes=1 << 20, working_bytes=1 << 20};
	if destruction.fracture_job_prepare(&worker.cook, &group.job,
		&work.source.roots[group_index], request, limits) != .Ok
	{
		return .Invalid_Description;
	}
	for operation: u32 = 0; operation < operations; operation += 1
	{
		status: destruction.Fracture_Job_Status;
		advanced: u32;
		status, advanced = destruction.fracture_job_advance(&group.job, 1);
		if advanced != 1 || (status != .Ok && status != .Pending)
		{
			return .Invalid_Description;
		}
	}
	return .Ok;
}

fixed_work_destroy :: proc (work: ^Fixed_Work) -> physics.Status
{
	result: physics.Status = .Ok;
	for &group, index in work.groups
	{
		worker: ^Fixed_Worker = &work.workers[fixed_worker_index(work, index)];
		if group.cut.state != .Empty && destruction.runtime_cut_discard(&worker.world, &group.cut) != .Ok
		{
			result = .Shape_In_Use;
		}
		if group.parent != physics.body_handle_invalid() && worker.world != nil
		{
			if physics.body_remove(&worker.world, group.parent) != .Ok
			{
				result = .Shape_In_Use;
			}
		}
		if group.shape != physics.shape_handle_invalid() && worker.world != nil
		{
			if physics.shape_remove(&worker.world, group.shape) != .Ok
			{
				result = .Shape_In_Use;
			}
		}
		if group.job.worker != nil && destruction.fracture_job_release(&group.job) != .Ok
		{
			result = .Shape_In_Use;
		}
		if group.hull.state == .Ready && cooking.cooked_hull_destroy(&group.hull) != .Ok
		{
			result = .Shape_In_Use;
		}
	}
	for &worker in work.workers
	{
		if worker.world != nil && physics.world_destroy(&worker.world) != .Ok
		{
			result = .Shape_In_Use;
		}
		if worker.pool.state == .Ready
		{
			_ = physics.buffer_pool_destroy(&worker.pool);
		}
		if worker.metadata.state == .Ready && cooking.cooking_context_destroy(&worker.metadata) != .Ok
		{
			result = .Shape_In_Use;
		}
		if worker.cook.ctx.state == .Ready && destruction.fracture_worker_destroy(&worker.cook) != .Ok
		{
			result = .Shape_In_Use;
		}
		if worker.ctx.state == .Ready && cooking.cooking_context_destroy(&worker.ctx) != .Ok
		{
			result = .Shape_In_Use;
		}
	}
	for index: int = 0; index < work.source.root_count; index += 1
	{
		if cooking.cooked_hull_destroy(&work.source.roots[index]) != .Ok
		{
			result = .Shape_In_Use;
		}
	}
	if work.source.source_context.state == .Ready
	{
		if cooking.cooking_context_destroy(&work.source.source_context) != .Ok
		{
			result = .Shape_In_Use;
		}
	}
	if threading.Dispatcher_Lifecycle(work.dispatcher.lifecycle) == .Ready
	{
		_ = threading.thread_dispatcher_shutdown(&work.dispatcher);
	}
	delete(work.workers);
	work.workers = nil;
	return result;
}

fixed_work_init :: proc (work: ^Fixed_Work, phase: Fixed_Phase, workers: int) -> physics.Status
{
	if phase == .None || workers < 1 || workers > 64
	{
		return .Invalid_Argument;
	}
	work.phase = phase;
	work.workers = make([]Fixed_Worker, workers);
	for &group, index in work.groups
	{
		group.parent = physics.body_handle_invalid();
		group.shape = physics.shape_handle_invalid();
		fixed_geometry_cloud(index, &group);
	}
	if phase != .Geometry
	{
		status: physics.Status = runtime_fixture_geometry(&work.source, FIXED_GROUPS, context.allocator);
		if status != .Ok
		{
			return status;
		}
	}
	for &worker, index in work.workers
	{
		worker.probe.backing = context.allocator;
		allocator: mem.Allocator = {procedure=representative_failure_allocator, data=&worker.probe};
		status: physics.Status = cooking.cooking_context_init_with_allocator(&worker.ctx, allocator, 4096);
		if status != .Ok
		{
			return status;
		}
		start: int = FIXED_GROUPS * index / workers;
		end: int = FIXED_GROUPS * (index + 1) / workers;
		if phase != .Geometry
		{
			status = destruction.fracture_worker_init(&worker.cook, allocator, end - start, u64(end - start) << 20, 4096);
			if status != .Ok
			{
				return status;
			}
		}
		if phase == .Prepare
		{
			status = cooking.cooking_context_init_with_allocator(&worker.metadata, allocator, 4096);
			if status != .Ok
			{
				return status;
			}
			status = physics.buffer_pool_init_with_allocator(&worker.pool, allocator, 4096, 1);
			if status != .Ok
			{
				return status;
			}
			description: physics.World_Description = physics.world_description_default();
			description.threading.worker_count = 1;
			description.allocator = allocator;
			description.gravity = {};
			description.capacity.bodies = i32(end - start);
			description.capacity.shapes_per_type = i32(3 * (end - start));
			status = physics.world_init_with_pool_and_allocation_scope(&worker.world, description, &worker.pool, .All_Owned);
			if status != .Ok
			{
				return status;
			}
		}
	}
	for &group, index in work.groups
	{
		if phase != .Prepare
		{
			continue;
		}
		worker: ^Fixed_Worker = &work.workers[fixed_worker_index(work, index)];
		status: physics.Status = fixed_job_prepare(work, index, 4);
		if status != .Ok
		{
			return status;
		}
		tokens: [1]destruction.Fracture_Token = {group.job.request.token};
		out: [1]destruction.Fracture_Publication;
		collection: destruction.Fracture_Collection = destruction.fracture_jobs_collect(
			mem.slice_ptr(&group.job, 1), tokens[:], 0, out[:], 1);
		if collection.status != .Ok || collection.count != 1
		{
			return .Invalid_Description;
		}
		group.publication = out[0];
		group.shape, status = physics.shape_import_convex_hull(&worker.world, &work.source.roots[index].hull);
		if status != .Ok
		{
			return status;
		}
		inertia: physics.Body_Inertia;
		inertia, status = simulation.convex_hull_inertia(&work.source.roots[index].hull, 4);
		if status != .Ok
		{
			return status;
		}
		angle: f64 = 0.015 * f64(index);
		group.body = physics.body_dynamic(group.shape, inertia,
			physics.pose({(f32(index % 8) - 3.5) * 2.1, 7, (f32(index / 8) - 3.5) * 2.1},
				{0, f32(math.sin(angle)), 0, f32(math.cos(angle))}),
			physics.velocity({0.1, 0, 0}, {0.02, 0.03, -0.015}), physics.body_activity(-1, 255));
		group.parent, status = physics.body_add(&worker.world, group.body);
		if status != .Ok
		{
			return status;
		}
	}
	if threading.thread_dispatcher_initialize(&work.dispatcher, workers) != .Ok
	{
		return .Capacity_Missing;
	}
	return .Ok;
}

fixed_worker :: proc "contextless" (worker_index: int, boundary: ^threading.Thread_Dispatcher_Boundary)
{
	context = runtime.default_context();
	work: ^Fixed_Work = (^Fixed_Work)(boundary.unmanaged_context);
	worker: ^Fixed_Worker = &work.workers[worker_index];
	start: int = FIXED_GROUPS * worker_index / len(work.workers);
	end: int = FIXED_GROUPS * (worker_index + 1) / len(work.workers);
	for index: int = start; index < end; index += 1
	{
		group: ^Fixed_Group = &work.groups[index];
		switch work.phase
		{
		case .None: group.status = .Invalid_Argument;
		case .Geometry:
			group.hull, group.status = cooking.cook_hull(&worker.ctx, group.points[:group.point_count]);
		case .Job_Cook:
			status: destruction.Fracture_Job_Status;
			operations: u32;
			status, operations = destruction.fracture_job_advance(&group.job, 1);
			group.status = .Ok if status == .Ok && operations == 1 && group.job.state == .Ready else .Invalid_Description;
		case .Prepare:
			status: destruction.Runtime_Cut_Status = destruction.runtime_cut_prepare(&worker.world, &worker.metadata,
				group.publication, group.publication.token, group.parent, physics.material_default(), &group.cut);
			group.status = .Ok if status == .Ok else .Invalid_Description;
		}
	}
}

fixed_digest_bytes :: proc "contextless" (digest: ^u64, data: []byte)
{
	for value in data
	{
		digest^ = (digest^ ~ u64(value)) * 1099511628211;
	}
}
fixed_digest_hull :: proc "contextless" (digest: ^u64, hull: ^cooking.Cooked_Hull)
{
	fixed_digest_bytes(digest, mem.slice_to_bytes(hull.hull.points.memory[:hull.hull.points.length]));
	fixed_digest_bytes(digest, mem.slice_to_bytes(hull.hull.bounding_planes.memory[:hull.hull.bounding_planes.length]));
	fixed_digest_bytes(digest, mem.slice_to_bytes(hull.hull.face_start_indices.memory[:hull.hull.face_start_indices.length]));
	fixed_digest_bytes(digest, mem.slice_to_bytes(hull.hull.face_vertex_indices.memory[:hull.hull.face_vertex_indices.length]));
}
// independent f64 inverse and parallel-axis accumulation against the analytic source prism
fixed_tensor :: proc "contextless" (inverse: physics.Symmetric3x3) -> [6]f64
{
	a, b, c: f64 = f64(inverse.xx), f64(inverse.yx), f64(inverse.yy);
	d, e, f: f64 = f64(inverse.zx), f64(inverse.zy), f64(inverse.zz);
	determinant: f64 = a * (c * f - e * e) - b * (b * f - d * e) + d * (b * e - c * d);
	return {(c * f - e * e) / determinant, (d * e - b * f) / determinant,
		(a * f - d * d) / determinant, (b * e - c * d) / determinant,
		(b * d - a * e) / determinant, (a * c - b * b) / determinant};
}

fixed_backing :: proc (worker: ^Fixed_Worker) -> u64
{
	return memory.buffer_pool_total_allocated_byte_count(&worker.ctx.pool) +
		memory.buffer_pool_total_allocated_byte_count(&worker.cook.ctx.pool) +
		memory.buffer_pool_total_allocated_byte_count(&worker.metadata.pool) +
		memory.buffer_pool_total_allocated_byte_count(&worker.pool);
}

// one pass admits/reset inputs, dispatches one API batch, observes and retires outside timing
fixed_pass :: proc (work: ^Fixed_Work, sample: ^Fixed_Sample, measured: Observation_Mode) -> physics.Status
{
	if work.phase == .Job_Cook
	{
		for index: int = 0; index < FIXED_GROUPS; index += 1
		{
			status: physics.Status = fixed_job_prepare(work, index, 3);
			if status != .Ok
			{
				return status;
			}
			if work.groups[index].job.state != .Clipped
			{
				return .Invalid_Description;
			}
		}
	}
	boundary: ^threading.Thread_Dispatcher_Boundary = threading.thread_dispatcher_boundary(&work.dispatcher);
	start: time.Tick;
	if measured == .Timing
	{
		start = time.tick_now();
	}
	status: threading.Threading_Status = boundary.dispatch(boundary, fixed_worker, len(work.workers), work);
	if status != .Ok
	{
		return .Invalid_Description;
	}
	if measured == .Timing
	{
		sample.elapsed_ns += i64(time.tick_diff(start, time.tick_now()));
	}
	digest: u64 = 14695981039346656037;
	for &group, index in work.groups
	{
		if group.status != .Ok
		{
			return group.status;
		}
		worker: ^Fixed_Worker = &work.workers[fixed_worker_index(work, index)];
		group.digest = 14695981039346656037;
		if work.phase == .Geometry
		{
			if cooking.cooked_hull_validate(&group.hull) != .Ok ||
				int(group.hull.hull.point_count) != group.point_count ||
				abs(representative_volume(&group.hull.hull) - group.expected_volume) > 2e-5 * group.expected_volume
			{
				return .Invalid_Description;
			}
			fixed_digest_hull(&group.digest, &group.hull);
			if cooking.cooked_hull_destroy(&group.hull) != .Ok
			{
				return .Shape_In_Use;
			}
		}
		else
		{
			halves: [2]^cooking.Cooked_Cut_Half = {&group.job.result.front, &group.job.result.back};
			mass: f64;
			center: [3]f64;
			tensor: [6]f64;
			for half in halves
			{
				if cooking.cooked_hull_validate(&half.cooked) != .Ok || half.mass <= 0 ||
					abs(representative_volume(&half.cooked.hull) - half.volume) > 2e-5 * half.volume
				{
					return .Invalid_Description;
				}
				mass += f64(half.mass);
				center[0] += f64(half.mass) * f64(half.cooked.center.x);
				center[1] += f64(half.mass) * f64(half.cooked.center.y);
				center[2] += f64(half.mass) * f64(half.cooked.center.z);
				local: [6]f64 = fixed_tensor(half.inertia.inverse_inertia_tensor);
				x, y, z: f64 = f64(half.cooked.center.x), f64(half.cooked.center.y), f64(half.cooked.center.z);
				parallel: [6]f64 = {y * y + z * z, -x * y, x * x + z * z, -x * z, -y * z, x * x + y * y};
				for value, component in local
				{
					tensor[component] += value + f64(half.mass) * parallel[component];
				}
				fixed_digest_hull(&group.digest, &half.cooked);
				fixed_digest_bytes(&group.digest, mem.slice_to_bytes(mem.slice_ptr(&half.inertia, 1)));
			}
			mass_error: f64 = abs(mass - 4);
			center_error: f64 = max(abs(center[0]), abs(center[1]), abs(center[2]));
			sides: [4]int = {4, 6, 8, 12};
			n: int = sides[index % 4];
			radius: f64 = 0.72 + 0.002 * f64(index);
			variance: f64 = radius * radius * (2 + math.cos(2 * math.PI / f64(n))) / 12;
			expected: [6]f64 = {4 * (0.7 * 0.7 / 3 + variance), 0, 8 * variance, 0, 0, 4 * (0.7 * 0.7 / 3 + variance)};
			for value, component in tensor
			{
				error: f64 = abs(value - expected[component]) / max(1, abs(expected[component]));
				if math.is_nan(error) || math.is_inf(error) || error > 2e-4
				{
					return .Invalid_Description;
				}
				sample.maximum_tensor_error = max(sample.maximum_tensor_error, error);
			}
			sample.maximum_mass_error = max(sample.maximum_mass_error, mass_error);
			sample.maximum_center_error = max(sample.maximum_center_error, center_error);
			if mass_error > 2e-4 || center_error > 2e-4
			{
				return .Invalid_Description;
			}
			if work.phase == .Prepare
			{
				body: physics.Body_State;
				body_status: physics.Status;
				body, body_status = physics.body_get(&worker.world, group.parent);
				if body_status != .Ok || body != group.body || group.cut.state != .Ready ||
					group.cut.stage.body_count != 2
				{
					return .Invalid_Description;
				}
				before_moments: [10]f64 = representative_moments(group.body, group.body.pose.position);
				after_moments: [10]f64;
				for &child in group.cut.stage.bodies[:2]
				{
					moments: [10]f64 = representative_moments(child, group.body.pose.position);
					for value, component in moments
					{
						after_moments[component] += value;
					}
					fixed_digest_bytes(&group.digest, mem.slice_to_bytes(mem.slice_ptr(&child.pose, 1)));
					fixed_digest_bytes(&group.digest, mem.slice_to_bytes(mem.slice_ptr(&child.velocity, 1)));
					fixed_digest_bytes(&group.digest, mem.slice_to_bytes(mem.slice_ptr(&child.local_inertia, 1)));
				}
				for value, component in after_moments
				{
					if abs(value - before_moments[component]) > 3e-4 * max(1, abs(before_moments[component]))
					{
						return .Invalid_Description;
					}
				}
				if destruction.runtime_cut_discard(&worker.world, &group.cut) != .Ok ||
					group.cut.state != .Empty || group.cut.stage.shape_count != 0 || group.cut.stage.new_count != 0 ||
					group.job.state != .Published
				{
					return .Invalid_Description;
				}
			}
			else if destruction.fracture_job_release(&group.job) != .Ok
			{
				return .Shape_In_Use;
			}
		}
		fixed_digest_bytes(&digest, mem.slice_to_bytes(mem.slice_ptr(&group.digest, 1)));
	}
	for &worker in work.workers
	{
		if worker.ctx.live_assets != 0 || worker.metadata.live_assets != 0
		{
			return .Shape_In_Use;
		}
		if work.phase == .Job_Cook && (worker.cook.job_count != 0 || worker.cook.reserved_bytes != 0 ||
			worker.cook.ctx.live_assets != 0)
		{
			return .Shape_In_Use;
		}
	}
	if sample.digest != 0 && sample.digest != digest
	{
		return .Invalid_Description;
	}
	sample.digest = digest;
	return .Ok;
}

fixed_run :: proc (scene: Scene, workers, warmups, passes: int, sample: ^Fixed_Sample, observation: Observation_Mode = .Timing) -> physics.Status
{
	work: ^Fixed_Work = new(Fixed_Work);
	defer free(work);
	status: physics.Status = fixed_work_init(work, fixed_phase(scene), workers);
	if status != .Ok
	{
		_ = fixed_work_destroy(work);
		return status;
	}
	for pass: int = 0; pass < warmups + passes; pass += 1
	{
		before_requests, before_backing: u64;
		for &worker in work.workers
		{
			before_requests += u64(worker.probe.requests);
			before_backing += fixed_backing(&worker);
		}
		status = fixed_pass(work, sample, .Timing if pass >= warmups && observation == .Timing else .Memory);
		if status != .Ok
		{
			break;
		}
		after_requests, after_backing: u64;
		for &worker in work.workers
		{
			after_requests += u64(worker.probe.requests);
			after_backing += fixed_backing(&worker);
		}
		if pass >= warmups && warmups > 0
		{
			sample.requests += after_requests - before_requests;
			sample.backing_growth += after_backing - before_backing;
			if after_requests != before_requests || after_backing != before_backing
			{
				status = .Capacity_Missing;
				break;
			}
		}
	}
	sample.calls = FIXED_GROUPS * passes;
	sample.groups = FIXED_GROUPS;
	sample.warmups = warmups;
	sample.passes = passes;
	cleanup: physics.Status = fixed_work_destroy(work);
	return cleanup if status == .Ok else status;
}

fixed_main :: proc (args: workload.Extension_Arguments, scene: Scene)
{
	scene_names: [Scene]string = SCENE_NAMES;
	phase_names: [Fixed_Phase]string = FIXED_PHASE_NAMES;
	sample: Fixed_Sample;
	status: physics.Status = fixed_run(scene, args.workers, FIXED_WARMUPS, FIXED_PASSES, &sample);
	if status != .Ok
	{
		fmt.eprintfln("destruction fixed scene=%s status=%v", scene_names[scene], status);
		os.exit(1);
	}
	file: ^os.File;
	state: workload.Extension_CSV_State;
	file, state = workload.extension_csv_open(args.output);
	defer workload.extension_csv_close(file);
	if state == .Empty
	{
		fmt.fprintln(file, "worker_count,case_status,metric_status,physics_elapsed_ms,domain_elapsed_ms,scene,precision,phase,recipe,warmup_passes,measured_passes,group_count,measured_production_calls,work_digest,quality_status,allocation_requests,backing_growth_bytes,maximum_mass_error,maximum_center_error,maximum_tensor_error");
	}
	phase: Fixed_Phase = fixed_phase(scene);
	recipe: string = "mixed_thin64" if phase == .Geometry else "runtime_prisms64_x0137";
	elapsed: f64 = f64(sample.elapsed_ns) / 1e6;
	if fmt.fprintfln(file, "%d,ok,ok,%.12g,%.12g,%s,%s,%s,%s,%d,%d,%d,%d,%d,pass,%d,%d,%.12g,%.12g,%.12g",
		args.workers, elapsed, elapsed, scene_names[scene], simulation.PRECISION_NAME, phase_names[phase], recipe,
		sample.warmups, sample.passes, sample.groups, sample.calls, sample.digest, sample.requests, sample.backing_growth,
		sample.maximum_mass_error, sample.maximum_center_error, sample.maximum_tensor_error) <= 0
	{
		panic("fixed CSV output");
	}
	fmt.printfln("destruction fixed scene=%s status=ok production_calls=%d workers=%d", scene_names[scene], sample.calls, args.workers);
}
