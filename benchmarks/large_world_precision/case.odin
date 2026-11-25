package large_world_precision

import workload "entasis_tools:benchmark/workload"
import geometry "entasis_tools:benchmark/geometry"

import physics "entasis:physics"

POOL_MINIMUM_BLOCK_SIZE :: 65_536;
BODY_CAPACITY :: 10_000;
CONSTRAINT_CAPACITY :: 50;
COMPACT_BODY_COUNT :: 10_000;
COMPACT_STATIC_COUNT :: 5;
CROSSING_BODY_COUNT :: 1_000;
CROSSING_STATIC_COUNT :: 1;
CROSSING_JOINT_COUNT :: 50;
QUERY_STATIC_COUNT :: 3;
QUERY_REGISTERED_SHAPE_COUNT :: 5;
MEASURED_STEPS :: 512;
WARMUP_STEPS :: 30;
POSITION_TOLERANCE :: 0.001;
MAINTENANCE_SHIFT :: physics.Vector3{256, 0, 0};

Owner_State :: enum u8
{
	Empty,
	Ready,
}

Benchmark_Storage :: struct
{
	bodies: [BODY_CAPACITY]physics.Body_Handle,
	constraints: [CONSTRAINT_CAPACITY]physics.Constraint_Handle,
	expected_global_positions: [BODY_CAPACITY]physics.Global_Position,
	exported_global_positions: [BODY_CAPACITY]physics.Global_Position,
	frame_nanoseconds: [MEASURED_STEPS]i64,
	sorted_frame_nanoseconds: [MEASURED_STEPS]i64,
	maintenance_nanoseconds: [MEASURED_STEPS]i64,
}

benchmark_storage: Benchmark_Storage;

Benchmark_Owner :: struct
{
	world: physics.World,
	narrow_policy: physics.Default_Narrow_Policy,
	bodies: []physics.Body_Handle,
	constraints: []physics.Constraint_Handle,
	expected_global_positions: []physics.Global_Position,
	exported_global_positions: []physics.Global_Position,
	frame_nanoseconds: []i64,
	sorted_frame_nanoseconds: []i64,
	maintenance_nanoseconds: []i64,
	state: Owner_State,
	options: workload.Options,
	precision_case: Precision_Case,
	frame: physics.Origin_Frame,
	registered_shapes: int,
	shapes: geometry.Shape_Cache,
	export_checksum: f64,
	frame_median_ms: f64,
	frame_max_ms: f64,
	maintenance_max_ms: f64,
	maintenance_count: int,
	sampling_mode: Sampling_Mode,
	memory: ^Precision_Memory,
	query: Query_Local_Owner,
	spanning: Global_Spanning_Owner,
}
