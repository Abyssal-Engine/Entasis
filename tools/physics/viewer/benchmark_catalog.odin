package physics_viewer

Benchmark_Capability :: enum
{
	Workload_Settings,
	Windows_Components,
}
Benchmark_Host :: enum
{
	Windows, Linux,
}
when ODIN_OS == .Windows
{
	BENCHMARK_HOST :: Benchmark_Host.Windows;
}
else
{
	BENCHMARK_HOST :: Benchmark_Host.Linux;
}

Benchmark_Definition :: struct
{
	package_name: string,
	label: cstring,
	capabilities: bit_set[Benchmark_Capability; u8],
	hosts: bit_set[Benchmark_Host; u8],
}
BENCHMARKS :: [?]Benchmark_Definition{
	{"awakening_duplicate_sets", "Awakening duplicate sets", {}, {.Windows, .Linux}},
	{"container", "Container", {.Workload_Settings}, {.Windows, .Linux}},
	{"contact_churn_grid_4k", "Contact churn grid 4k", {}, {.Windows, .Linux}},
	{"noncontact_constraint_mix", "Noncontact constraint mix", {}, {.Windows, .Linux}},
	{"noncontact_fallback_smoke", "Noncontact fallback smoke", {}, {.Windows, .Linux}},
	{"shape_mixed_bounds", "Shape mixed bounds", {}, {.Windows, .Linux}},
	{"spatial_query_trace", "Spatial query trace", {}, {.Windows, .Linux}},
	{"spatial_query_batch", "Spatial query batch", {}, {.Windows, .Linux}},
	{"custom_extensions", "Custom extensions", {.Windows_Components}, {.Windows}},
	{"query_extensions", "Query extensions", {.Windows_Components}, {.Windows}},
	{"world_lifecycle", "World lifecycle", {}, {.Windows}},
	{"contact_islands", "Contact islands", {.Workload_Settings, .Windows_Components}, {.Windows, .Linux}},
	{"ragdoll_stair_tumble", "Ragdoll stair tumble", {}, {.Windows, .Linux}},
	{"pyramid", "Pyramid", {.Workload_Settings}, {.Windows, .Linux}},
};

benchmark_package :: proc(index: i32) -> string
{
	packages: [len(BENCHMARKS)]Benchmark_Definition = BENCHMARKS;
	return packages[index].package_name;
}

benchmark_label :: proc(package_name: string) -> string
{
	definitions: [len(BENCHMARKS)]Benchmark_Definition = BENCHMARKS;
	for definition in definitions
	{
		if definition.package_name == package_name
		{
			return string(definition.label);
		}
	}
	return package_name;
}
