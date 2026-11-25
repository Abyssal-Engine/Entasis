package large_world_precision

import workload "entasis_tools:benchmark/workload"


PRECISION_CANDIDATE :: #config(ENTASIS_PRECISION_CANDIDATE, "baseline");
PRECISION_NATIVE_GLOBAL :: PRECISION_CANDIDATE == "mixed64";
#assert(PRECISION_CANDIDATE == "baseline" || PRECISION_CANDIDATE == "origin" || PRECISION_NATIVE_GLOBAL);

Precision_Admission :: enum u8
{
	Rejected,
	Accepted,
}

Precision_Case :: enum u8
{
	Compact_Near,
	Compact_10km,
	Compact_1000km,
	Compact_1gm,
	Shift_Sparse,
	Shift_Stress,
	Distributed,
	Crossing,
	Queries_Local,
	Queries_Spanning,
	Holdout_Small,
	Holdout_Mixed,
}

Precision_Fixture :: enum u8
{
	Compact,
	Crossing,
	Query_Local,
	Distributed,
	Query_Spanning,
}

Precision_Profile :: struct
{
	fixture: Precision_Fixture,
	body_count: int,
	static_count: int,
	joint_count: int,
	shape_count: int,
	offset_x: f64,
}

precision_profile :: #force_inline proc "contextless" (
	value: Precision_Case,
) -> Precision_Profile
{
	switch value
	{
		case .Compact_Near:
			return {.Compact, COMPACT_BODY_COUNT, COMPACT_STATIC_COUNT, 0, 4, 0};
		case .Compact_10km:
			return {.Compact, COMPACT_BODY_COUNT, COMPACT_STATIC_COUNT, 0, 4, 10_000};
		case .Compact_1000km:
			return {.Compact, COMPACT_BODY_COUNT, COMPACT_STATIC_COUNT, 0, 4, 1_000_000};
		case .Compact_1gm, .Shift_Sparse, .Shift_Stress:
			return {.Compact, COMPACT_BODY_COUNT, COMPACT_STATIC_COUNT, 0, 4, 1_000_000_000};
		case .Crossing:
			return {
				.Crossing,
				CROSSING_BODY_COUNT,
				CROSSING_STATIC_COUNT,
				CROSSING_JOINT_COUNT,
				2,
				1_000_000_512,
			};
		case .Queries_Local:
			return {.Query_Local, 0, QUERY_STATIC_COUNT, 0, QUERY_REGISTERED_SHAPE_COUNT, 1_000_000_000};
		case .Distributed, .Queries_Spanning:
			shapes: int = 2 * DISTRIBUTED_WORLD_COUNT;
			when PRECISION_NATIVE_GLOBAL
			{
				shapes = 2;
			}
			fixture: Precision_Fixture = .Distributed;
			if value == .Queries_Spanning
			{
				fixture = .Query_Spanning;
			}
			return {fixture, DISTRIBUTED_WORLD_COUNT*DISTRIBUTED_BODY_COUNT, DISTRIBUTED_WORLD_COUNT, 0, shapes, DISTRIBUTED_OFFSET};
		case .Holdout_Small:
			return {.Compact, 1_000, 5, 0, 4, 1_000_000};
		case .Holdout_Mixed:
			return {.Compact, 1_000, 5, 0, 8, 1_000_000};
	}
	unreachable();
}

precision_fixture_text :: #force_inline proc "contextless" (
	value: Precision_Case,
) -> string
{
	profile := precision_profile(value);
	if value == .Holdout_Mixed
	{
		return "mixed-shape-holdout";
	}
	if value == .Holdout_Small
	{
		return "small-compact-holdout";
	}
	switch profile.fixture
	{
		case .Compact: return "compact-container";
		case .Crossing: return "crossing-pairs";
		case .Query_Local: return "local-query-probes";
		case .Distributed:
			when PRECISION_NATIVE_GLOBAL
			{
				return "single-world-distributed";
			}
			return "distributed-single-world-groups";
		case .Query_Spanning:
			when PRECISION_NATIVE_GLOBAL
			{
				return "single-world-spanning-rays";
			}
			return "distributed-spanning-rays";
	}
	unreachable();
}

precision_case_parse :: proc(value: string) -> (Precision_Case, Precision_Admission)
{
	switch value
	{
		case "compact-near":     return .Compact_Near, .Accepted;
		case "compact-10km":     return .Compact_10km, .Accepted;
		case "compact-1000km":   return .Compact_1000km, .Accepted;
		case "compact-1gm":      return .Compact_1gm, .Accepted;
		case "shift-sparse":     return .Shift_Sparse, .Accepted;
		case "shift-stress":     return .Shift_Stress, .Accepted;
		case "distributed":      return .Distributed, .Accepted;
		case "crossing":         return .Crossing, .Accepted;
		case "queries-local":    return .Queries_Local, .Accepted;
		case "queries-spanning": return .Queries_Spanning, .Accepted;
		case "holdout-small":    return .Holdout_Small, .Accepted;
		case "holdout-mixed":    return .Holdout_Mixed, .Accepted;
	}
	return {}, .Rejected;
}

precision_case_text :: proc(value: Precision_Case) -> string
{
	switch value
	{
		case .Compact_Near: return "compact-near";
		case .Compact_10km: return "compact-10km";
		case .Compact_1000km: return "compact-1000km";
		case .Compact_1gm: return "compact-1gm";
		case .Shift_Sparse: return "shift-sparse";
		case .Shift_Stress: return "shift-stress";
		case .Distributed: return "distributed";
		case .Crossing: return "crossing";
		case .Queries_Local: return "queries-local";
		case .Queries_Spanning: return "queries-spanning";
		case .Holdout_Small: return "holdout-small";
		case .Holdout_Mixed: return "holdout-mixed";
	}
	unreachable();
}

precision_case_supported :: #force_inline proc "contextless" (
	value: Precision_Case,
) -> Precision_Admission
{

	when PRECISION_NATIVE_GLOBAL
	{
		switch value
		{
			case .Compact_Near, .Compact_10km, .Compact_1000km, .Compact_1gm,
				.Shift_Sparse, .Shift_Stress, .Distributed, .Crossing, .Queries_Local, .Queries_Spanning,
				.Holdout_Small, .Holdout_Mixed:
				return .Accepted;
		}
	}
	else when PRECISION_CANDIDATE == "origin"
	{
		switch value
		{
			case .Compact_Near, .Compact_10km, .Compact_1000km, .Compact_1gm,
				.Shift_Sparse, .Shift_Stress, .Crossing, .Queries_Local, .Holdout_Small, .Holdout_Mixed:
				return .Accepted;
			case .Distributed, .Queries_Spanning:
				return .Rejected;
		}
	}
	else
	{
		switch value
		{
			case .Compact_Near, .Compact_10km, .Compact_1000km, .Compact_1gm:
				return .Accepted;
			case .Shift_Sparse, .Shift_Stress, .Distributed, .Crossing,
				.Queries_Local, .Queries_Spanning, .Holdout_Small, .Holdout_Mixed:
				return .Rejected;
		}
	}
	unreachable();
}

precision_case_offset :: #force_inline proc "contextless" (value: Precision_Case) -> f64
{
	return precision_profile(value).offset_x;
}

precision_case_maintenance_interval :: #force_inline proc "contextless" (
	value: Precision_Case,
) -> int
{
	// absolute-position candidates track the same application frame changes
	// without translating their live world or charging fictional maintenance
	when PRECISION_NATIVE_GLOBAL
	{
		return 0;
	}
	switch value
	{
		case .Shift_Sparse: return 256;
		case .Shift_Stress: return 16;
		case .Compact_Near, .Compact_10km, .Compact_1000km, .Compact_1gm,
			.Distributed, .Crossing, .Queries_Local, .Queries_Spanning,
			.Holdout_Small, .Holdout_Mixed:
			return 0;
	}
	return 0;
}

precision_options :: proc(
	worker_count: int,
	output: string,
	precision_case: Precision_Case,
) -> workload.Options
{
	profile := precision_profile(precision_case);
	if profile.fixture == .Distributed || profile.fixture == .Query_Spanning
	{
		return distributed_options(worker_count, output, precision_case);
	}
	if profile.fixture == .Query_Local
	{
		return {
			workload=.Container,
			shape=.Sphere,
			static_shape=.Box,
			shape_size={0.5, 0.5, 0.5},
			density=1,
			layout_scale=1,
			steps=QUERY_PASS_COUNT,
			timestep_hz=60,
			warmup_steps=QUERY_WARMUP_COUNT,
			velocity_iterations=1,
			substeps=4,
			sleep=.Disabled,
			worker_count=worker_count,
			output=output,
			population_count=profile.static_count,
			body_count=0,
			static_count=profile.static_count,
		};
	}
	if profile.fixture == .Crossing
	{
		return {
			workload=.Container,
			shape=.Box,
			static_shape=.Box,
			shape_size={1, 1, 1},
			density=1,
			layout_scale=1,
			steps=MEASURED_STEPS,
			timestep_hz=60,
			warmup_steps=WARMUP_STEPS,
			velocity_iterations=1,
			substeps=4,
			sleep=.Disabled,
			grid={2, 10, 50},
			spacing={1.2, 1.5, 1.5},
			spawn_height=0,
			container_size={32, 32, 80},
			worker_count=worker_count,
			output=output,
			population_count=profile.body_count + profile.static_count,
			body_count=profile.body_count,
			static_count=profile.static_count,
		};
	}
	if precision_case == .Holdout_Small || precision_case == .Holdout_Mixed
	{
		return holdout_options(worker_count, output, precision_case);
	}
	return {
		workload=.Container,
		shape=.Box,
		static_shape=.Box,
		shape_size={1, 1, 1},
		density=1,
		layout_scale=1,
		steps=MEASURED_STEPS,
		timestep_hz=60,
		warmup_steps=WARMUP_STEPS,
		velocity_iterations=1,
		substeps=4,
		sleep=.Disabled,
		grid={25, 16, 25},
		spacing={1.02, 1.02, 1.02},
		spawn_height=24.51,
		container_size={29, 24.5, 29},
		worker_count=worker_count,
		output=output,
		population_count=profile.body_count + profile.static_count,
		body_count=profile.body_count,
		static_count=profile.static_count,
	};
}
