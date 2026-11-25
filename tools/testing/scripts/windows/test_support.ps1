$script:TestThreads = $script:AvailableWorkerCount
$script:TestPackages = @(
    "root", "scene_stability", "benchmark_quality", "benchmark_support", "benchmark_abi_overhead", "benchmark_query", "benchmark_spatial_query", "benchmark_report", "benchmark_world_lifecycle", "physics_visuals", "cooking", "destruction", "destruction_boundary", "destruction_physical_boundary", "fracture_jobs_boundary", "fracture_activation_boundary", "bodies", "broadphase", "collections", "collision_batching",
    "collision_pairs", "contact_optimization", "constraints", "intrinsics", "islands", "layout",
    "narrowphase_integration", "queries", "public_api", "release_parity", "shapes",
    "simulation", "solver_kernels", "sweeps", "tasking_multi", "tasking_single",
    "threading", "trees", "utilities_bundles", "utilities_math", "utilities_memory"
)
$script:CodegenPackages = @(
    "bodies/codegen", "simulation/codegen", "solver_kernels/codegen"
)
$script:TestScopeToPackage = @{
    "precision-bounds" = "precision_bounds"
    "precision-broadphase" = "precision_broadphase"
    "precision-storage" = "precision_storage"
    "precision-collisions" = "precision_collisions"
    "precision-constraints" = "precision_constraints"
    "precision-targets" = "precision_targets"
    "precision-mutations" = "precision_mutations"
    "precision-callbacks" = "precision_callbacks"
    "precision-queries" = "precision_queries"
    "precision-snapshots" = "precision_snapshots"
    "benchmark-precision" = "benchmark_precision"

    "root" = "root"
    "scene-stability" = "scene_stability"
    "benchmark-solver-contacts" = "solver_contacts"
    "benchmark-stage-work" = "simulation_stage_work"
    "benchmark-fixed-work" = "solver_fixed_work"
    "benchmark-support" = "benchmark_support"
    "benchmark-report" = "benchmark_report"
    "benchmark-abi-overhead" = "benchmark_abi_overhead"
    "benchmark-quality" = "benchmark_quality"
    "benchmark-query" = "benchmark_query"
    "benchmark-spatial-query" = "benchmark_spatial_query"
    "benchmark-world-lifecycle" = "benchmark_world_lifecycle"
    "physics-visuals" = "physics_visuals"
    "physics-viewer" = "physics_viewer"
    "destruction" = "destruction"
    "destruction-benchmark" = "destruction_benchmark"
    "convex-shards" = "convex_shards"
    "destruction-boundary" = "destruction_boundary"
    "destruction-physical-boundary" = "destruction_physical_boundary"
    "fracture-jobs-boundary" = "fracture_jobs_boundary"
    "fracture-activation-boundary" = "fracture_activation_boundary"
    "cooking" = "cooking"
    "bodies" = "bodies"
    "broadphase" = "broadphase"
    "collections" = "collections"
    "collision-batching" = "collision_batching"
    "collision-pairs" = "collision_pairs"
    "contact-optimization" = "contact_optimization"
    "constraints" = "constraints"
    "intrinsics" = "intrinsics"
    "islands" = "islands"
    "layout" = "layout"
    "narrowphase-integration" = "narrowphase_integration"
    "queries" = "queries"
    "public-api" = "public_api"
    "release-parity" = "release_parity"
    "shapes" = "shapes"
    "simulation" = "simulation"
    "solver-kernels" = "solver_kernels"
    "sweeps" = "sweeps"
    "tasking-multi" = "tasking_multi"
    "tasking-single" = "tasking_single"
    "threading" = "threading"
    "trees" = "trees"
    "utilities-bundles" = "utilities_bundles"
    "utilities-math" = "utilities_math"
    "utilities-memory" = "utilities_memory"
}


function Get-TestPackagePath([string]$Package)
{
    if ($Package -eq "root")
    {
        return (Join-Path $script:Root "tests")
    }
    if ($Package -eq "destruction_benchmark")
    {
        return (Join-Path $script:Root "benchmarks/destruction")
    }
    if ($Package -eq "convex_shards")
    {
        return (Join-Path $script:Root "benchmarks/convex_shards")
    }
    if ($Package -in @("destruction_boundary", "destruction_physical_boundary", "fracture_jobs_boundary", "fracture_activation_boundary"))
    {
        return (Join-Path $script:Root "tests/c_abi/${Package}_test.odin")
    }
    if ($Package -eq "benchmark_abi_overhead")
    {
        return (Join-Path $script:Root "benchmarks/c_abi_overhead")
    }
    if ($Package -eq "benchmark_quality")
    {
        return (Join-Path $script:Root "tools/benchmark/quality")
    }
    if ($Package -eq "benchmark_query")
    {
        return (Join-Path $script:Root "benchmarks/query_extensions")
    }
    if ($Package -eq "benchmark_spatial_query")
    {
        return (Join-Path $script:Root "benchmarks/spatial_query_batch")
    }
    if ($Package -eq "benchmark_world_lifecycle")
    {
        return (Join-Path $script:Root "benchmarks/world_lifecycle")
    }
    if ($Package.StartsWith("benchmark_precision"))
    {
        return (Join-Path $script:Root "benchmarks/large_world_precision")
    }
    if ($Package -eq "benchmark_report")
    {
        return (Join-Path $script:Root "tools/benchmark/report")
    }
    if ($Package -eq "physics_viewer")
    {
        return (Join-Path $script:Root "tools/physics/viewer")
    }
    if ($Package -eq "benchmark_support")
    {
        return (Join-Path $script:Root "tools/benchmark/workload")
    }
    if ($Package -eq "solver_contacts")
    {
        return (Join-Path $script:Root "tools/benchmark/solver_contacts")
    }
    if ($Package -eq "scene_stability")
    {
        return (Join-Path $script:Root "tools/physics/diagnostics/scene_stability")
    }
    if ($Package -in @("simulation_stage_work", "solver_fixed_work"))
    {
        return (Join-Path $script:Root "benchmarks\$Package")
    }
    return (Join-Path $script:Root "tests\$Package")
}

function Get-TestPackageForScope([string]$Scope)
{
    if (-not $script:TestScopeToPackage.ContainsKey($Scope))
    {
        throw "Unknown test scope: $Scope"
    }
    return $script:TestScopeToPackage[$Scope]
}

function Resolve-TestSelectorList([string]$Tests)
{
    if ($Tests -notmatch '^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)?(,[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)?)*$')
    {
        throw "Invalid test selector list: $Tests"
    }
    return $Tests
}

function Resolve-TestThreadCount([string]$Threads)
{
    if ($Threads -notmatch '^[1-9][0-9]*$')
    {
        throw "Test thread count must be a positive integer: $Threads"
    }
    $threadCount = [int]::Parse($Threads, [Globalization.CultureInfo]::InvariantCulture)
    if ($threadCount -gt $script:AvailableWorkerCount)
    {
        throw "Test thread count $threadCount exceeds the $script:AvailableWorkerCount CPUs available to this process."
    }
    return $threadCount
}

function Invoke-TestPackage(
    [string]$OdinExe,
    [string]$Package,
    [string]$Configuration,
    [string]$Tests = "",
    [int]$Threads = $script:TestThreads,
    [string]$Precision = "Float32",
    [string]$MathChecks = "Off",
    [string]$PrecisionCandidate = "",
    [int]$TimeoutSeconds = 0,
    [string]$DestructionApi = "session"
)
{
    if ($Package -eq "benchmark_precision")
    {
        $Package = "benchmark_precision/$PrecisionCandidate"
    }
    Initialize-OdinProfile "tests" $Package $Configuration $Precision $MathChecks
    if ($Package -notin @("benchmark_report", "collections", "utilities_bundles", "utilities_math", "utilities_memory", "tasking_multi", "tasking_single", "intrinsics", "layout"))
    {
        $script:OdinProfileArguments += "-define:ENTASIS_PRECISION=$($Precision.ToLowerInvariant())"
    }
    if ($MathChecks -eq "On" -and $Package -notin @("collections", "utilities_memory", "tasking_multi", "tasking_single"))
    {
        $script:OdinProfileArguments += "-define:CHECKMATH=1"
    }
    Write-Host "[test] $Package"
    $arguments = @(
        "test", (Get-TestPackagePath $Package), "-out:$script:OdinProfileOutput", "-keep-executable",
        "-collection:entasis=$(Join-Path $script:Root 'src')", "-target:$script:OdinTarget",
        "-microarch:$script:OdinMicroarch"
    )
    if ($Package -in @("public_api", "destruction", "physics_visuals", "physics_viewer", "scene_stability", "solver_contacts", "simulation_stage_work", "solver_fixed_work", "destruction_benchmark", "convex_shards") -or $Package.StartsWith("benchmark_"))
    {
        $arguments += @("-collection:entasis_tools=$(Join-Path $script:Root 'tools')", "-collection:entasis_examples=$(Join-Path $script:Root 'examples')")
    }
    if ($Package -in @("destruction_boundary", "destruction_physical_boundary", "fracture_jobs_boundary", "fracture_activation_boundary"))
    {
        $arguments += "-file"
    }
    if ($PrecisionCandidate.Length -gt 0)
    {
        $arguments += "-define:ENTASIS_PRECISION_CANDIDATE=$PrecisionCandidate"
    }
    if ($Package -eq "scene_stability")
    {
        $arguments += "-define:ENTASIS_BENCHMARK_COMPONENTS=common"
    }
    if ($Package -eq "physics_viewer")
    {
        # keep raylib's CRT inside its provided DLL when the Odin test runner links libc
        $arguments += @("-define:RAYLIB_SHARED=true", "-define:RAYGUI_SHARED=true")
        # lz4 suppresses libcmt and shared raylib suppresses msvcrt defaults
        # retain the dynamic CRT startup required by lz4 through an explicit input
        $arguments += "-extra-linker-flags:msvcrt.lib"
        [string]$runtimeDirectory = Join-Path $env:ODIN_ROOT "vendor/raylib/windows"
        [string]$outputDirectory = Split-Path $script:OdinProfileOutput -Parent
        foreach ($library in @("raylib.dll", "raygui.dll"))
        {
            Copy-Item -LiteralPath (Join-Path $runtimeDirectory $library) -Destination (Join-Path $outputDirectory $library) -Force
        }
    }
    if ($Package -eq "destruction_benchmark")
    {
        $arguments += "-define:ENTASIS_DESTRUCTION_API=$DestructionApi"
    }
    $arguments += $script:OdinProfileArguments
    $arguments += @(
        "-vet",
        "-warnings-as-errors", "-thread-count:$script:OdinThreadCount", "-linker:lld",
        "-define:ODIN_TEST_THREADS=$Threads", "-define:ODIN_TEST_FANCY=false"
    )
    if ($Tests.Length -gt 0)
    {
        $arguments += "-define:ODIN_TEST_NAMES=$Tests"
    }
    if ($TimeoutSeconds -gt 0 -or $Tests.Length -gt 0)
    {
        [string]$logPrefix = "$([IO.Path]::ChangeExtension($script:OdinProfileOutput, 'test')).$([DateTime]::UtcNow.ToString('yyyyMMddTHHmmssfffffffZ'))"
        Write-Host "TEST_LOG prefix=$logPrefix deadline_seconds=$TimeoutSeconds"
        [IO.File]::WriteAllText("$logPrefix.arguments.txt", ($arguments -join "`n"))
        if ($TimeoutSeconds -gt 0)
        {
            Invoke-BoundedProcess $OdinExe $arguments $TimeoutSeconds $logPrefix "test-$Package"
        }
        else
        {
            $global:LASTEXITCODE = 0
            & $OdinExe @arguments 1> "$logPrefix.stdout.txt" 2> "$logPrefix.stderr.txt"
            [int]$exitCode = $LASTEXITCODE
            [Console]::Out.Write([IO.File]::ReadAllText("$logPrefix.stdout.txt"))
            [Console]::Error.Write([IO.File]::ReadAllText("$logPrefix.stderr.txt"))
            if ($exitCode -ne 0)
            {
                exit $exitCode
            }
        }
        if ((Select-String -LiteralPath "$logPrefix.stdout.txt" -Pattern '^No test found for the name: "' -Quiet) -or
            (Select-String -LiteralPath "$logPrefix.stderr.txt" -Pattern '^No test found for the name: "' -Quiet))
        {
            [Console]::Error.WriteLine("TEST_SELECTION_INVALID package=$Package requested=$Tests log_prefix=$logPrefix")
            exit 2
        }
    }
    else
    {
        Invoke-Checked $OdinExe $arguments
    }
}

function Invoke-CodegenPackage([string]$OdinExe, [string]$Package, [string]$Configuration)
{
    Initialize-OdinProfile "codegen" $Package $Configuration
    $script:OdinProfileArguments += "-define:ENTASIS_PRECISION=float32"
    Write-Host "[codegen] $Package"
    $arguments = @(
        "build", (Join-Path $script:Root "tests\$Package"), "-out:$script:OdinProfileOutput",
        "-collection:entasis=$(Join-Path $script:Root 'src')", "-target:$script:OdinTarget",
        "-microarch:$script:OdinMicroarch"
    )
    $arguments += $script:OdinProfileArguments
    $arguments += @(
        "-vet", "-warnings-as-errors",
        "-thread-count:$script:OdinThreadCount", "-linker:lld"
    )
    Invoke-Checked $OdinExe $arguments
    Invoke-Checked $script:OdinProfileOutput @()
}
