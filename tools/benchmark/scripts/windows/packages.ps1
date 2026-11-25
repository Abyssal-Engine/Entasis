$script:BenchmarkPackages = @(
    "awakening_duplicate_sets",
    "container",
    "contact_churn_grid_4k",
    "noncontact_constraint_mix",
    "noncontact_fallback_smoke",
    "shape_mixed_bounds", "spatial_query_trace", "spatial_query_batch",
    "custom_extensions", "query_extensions", "world_lifecycle",
    "contact_islands", "ragdoll_stair_tumble", "pyramid"
)
$script:BenchmarkRecordingPackages = @("container", "contact_islands", "pyramid", "ragdoll_stair_tumble", "noncontact_constraint_mix", "noncontact_fallback_smoke")
$script:BenchmarkComponentPackages = @("custom_extensions", "query_extensions", "contact_islands")

function Assert-BenchmarkPackage([string]$Package)
{
    if ($script:BenchmarkPackages -notcontains $Package -and $Package -notin @("destruction", "convex_shards", "pyramid_wall", "large_world_precision", "solver_joint_angular", "solver_fixed_work", "solver_contact_work", "simulation_stage_work"))
    {
        throw "Unknown benchmark package: $Package"
    }
}

function Assert-WorkerCount([int]$WorkerCount)
{
    if ($WorkerCount -lt 1 -or $WorkerCount -gt $script:AvailableWorkerCount)
    {
        throw "Worker count $WorkerCount exceeds the $script:AvailableWorkerCount CPUs available to this process."
    }
}
