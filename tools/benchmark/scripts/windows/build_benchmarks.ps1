[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateNotNullOrEmpty()]
    [string]$OdinExe,
    [ValidateSet("Development", "Release")]
    [string]$Configuration = "Release",
    [ValidateSet(
        "destruction", "convex_shards",
        "awakening_duplicate_sets", "container", "contact_churn_grid_4k",
        "noncontact_constraint_mix", "noncontact_fallback_smoke", "shape_mixed_bounds", "spatial_query_trace", "spatial_query_batch",
        "custom_extensions", "query_extensions", "world_lifecycle",
        "contact_islands", "ragdoll_stair_tumble", "pyramid", "pyramid_wall", "large_world_precision", "solver_joint_angular", "solver_fixed_work", "solver_contact_work", "simulation_stage_work"
    )]
    [string]$Package,
    [ValidateSet("conserving", "convex", "cached-convex", "nonconvex", "joints", "nonconserving", "pose", "constrained-final", "free-final", "kinematic", IgnoreCase = $false)]
    [string]$Case,
    [ValidateSet("Caller", "Mailbox")]
    [string]$QueryExecution = "Caller",
    [ValidateSet("lowlevel", "session", IgnoreCase = $false)]
    [string]$DestructionApi = "session",
    [string]$Precision = "Float32",
    [string]$PrecisionCandidate = "",
    [string]$Components = "All",
    [ValidateSet("Executable", "Assembly")]
    [string]$Emit = "Executable",
    [string]$Record = "Off",
    [ValidateSet("Off", "On")]
    [string]$Symbols = "Off",
    [ValidateNotNullOrEmpty()]
    [string]$HarnessRoot
)
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
. (Join-Path $PSScriptRoot "packages.ps1")
. (Join-Path $PSScriptRoot "build_support.ps1")
if (($Package -eq "solver_fixed_work" -and [string]::IsNullOrEmpty($Case)) -or
    ($Package -ne "solver_fixed_work" -and $PSBoundParameters.ContainsKey("Case")))
{
    [Console]::Error.WriteLine("An explicit supported Case is required only for solver_fixed_work")
    exit 2
}
if ($PSBoundParameters.ContainsKey("DestructionApi") -and $Package -ne "destruction")
{
    [Console]::Error.WriteLine("DestructionApi requires destruction")
    exit 2
}
if ($PSBoundParameters.ContainsKey("QueryExecution") -and $Package -ne "spatial_query_batch")
{
    [Console]::Error.WriteLine("QueryExecution requires spatial_query_batch")
    exit 2
}
if ($Package -in @("solver_contact_work", "simulation_stage_work") -and
    ($Precision -ne "Float32" -or $Record -ne "Off"))
{
    [Console]::Error.WriteLine("Contact/stage work requires Float32 and Record Off")
    exit 2
}
if ($Package -eq "solver_fixed_work" -and $Case -ne "conserving" -and
    ($Precision -ne "Float32" -or $Record -ne "Off"))
{
    [Console]::Error.WriteLine("New domain workloads require Float32 and Record Off")
    exit 2
}
if ($Precision -notin @("Float32", "Mixed64"))
{
    [Console]::Error.WriteLine("Precision must be Float32 or Mixed64")
    exit 2
}
if ($Package -in @("destruction", "convex_shards") -and $Precision -ne "Float32")
{
    [Console]::Error.WriteLine("Destruction and convex_shards require Float32")
    exit 2
}
if ($Package -eq "large_world_precision")
{
    if ($PrecisionCandidate -cnotin @("baseline", "origin", "mixed64") -or
        $Record -ne "Off" -or $PSBoundParameters.ContainsKey("Components"))
    {
        [Console]::Error.WriteLine("Precision package requires a supported candidate, Record Off and no Components")
        exit 2
    }
    $selectedPrecision = if ($PrecisionCandidate -eq "mixed64")
    {
        "Mixed64"
    }
    else
    {
        "Float32"
    }
    if ($PSBoundParameters.ContainsKey("Precision") -and $Precision -ne $selectedPrecision)
    {
        [Console]::Error.WriteLine("Precision conflicts with candidate")
        exit 2
    }
    $Precision = $selectedPrecision
}
elseif ($PSBoundParameters.ContainsKey("PrecisionCandidate"))
{
    [Console]::Error.WriteLine("PrecisionCandidate requires large_world_precision")
    exit 2
}
if ($Symbols -eq "On" -and ($Configuration -ne "Release" -or $Emit -ne "Executable" -or
    -not $PSBoundParameters.ContainsKey("Package") -or $Record -ne "Off"))
{
    [Console]::Error.WriteLine("Symbols On requires Release, Executable, one explicit Package and Record Off.")
    exit 2
}
if ($Components -notin @("Common", "All"))
{
    [Console]::Error.WriteLine("Components must be Common or All.")
    exit 2
}
if ($PSBoundParameters.ContainsKey("Components") -and $PSBoundParameters.ContainsKey("Package") -and
    $Package -notin $script:BenchmarkComponentPackages)
{
    [Console]::Error.WriteLine("Components is not applicable to $Package.")
    exit 2
}
if ($Emit -eq "Assembly" -and ($Configuration -ne "Release" -or -not $PSBoundParameters.ContainsKey("Package")))
{
    [Console]::Error.WriteLine("Assembly output requires Release and one explicit Package.")
    exit 2
}
if ($Record -notin @("Off", "On") -or
    ($Record -eq "On" -and ($Package -notin $script:BenchmarkRecordingPackages -or $Emit -ne "Executable")))
{
    [Console]::Error.WriteLine("Record must be Off or On; On requires one eligible package and executable output.")
    exit 2
}
[string]$script:BenchmarkHarnessRoot = $script:Root
if ($PSBoundParameters.ContainsKey("HarnessRoot"))
{
    if (-not [IO.Path]::IsPathFullyQualified($HarnessRoot) -or -not (Test-Path -LiteralPath $HarnessRoot -PathType Container))
    {
        [Console]::Error.WriteLine("HarnessRoot must be an existing absolute native project root.")
        exit 2
    }
    $script:BenchmarkHarnessRoot = [IO.Path]::GetFullPath($HarnessRoot)
}
[string[]]$required = @("tools/benchmark/workload", "tools/benchmark/results", "tools/physics/scenarios", "examples", "tools/benchmark/report")
if ($PSBoundParameters.ContainsKey("Package"))
{
    $required += "benchmarks/$Package"
}
foreach ($directory in $required)
{
    if (-not (Test-Path -LiteralPath (Join-Path $script:BenchmarkHarnessRoot $directory) -PathType Container))
    {
        [Console]::Error.WriteLine("HarnessRoot is missing $directory.")
        exit 2
    }
}
[Diagnostics.Stopwatch]$script:BenchmarkBuildClock = [Diagnostics.Stopwatch]::StartNew()
$odin = Resolve-OdinBinary $OdinExe
$packages = $script:BenchmarkPackages
if ($PSBoundParameters.ContainsKey("Package"))
{
    $packages = @($Package)
}
Invoke-BoundedProcess $odin @("version") 600
Write-Host "BENCHMARK_BUILD_INPUTS engine=$(Join-Path $script:Root 'src') harness=$script:BenchmarkHarnessRoot compiler=$odin target=$script:OdinTarget microarch=$script:OdinMicroarch deadline_seconds=600"
Write-Host "BENCHMARK_BUILD_CONFIG configuration=$($Configuration.ToLowerInvariant()) packages=$($packages -join ',') emit=$($Emit.ToLowerInvariant()) components=$($Components.ToLowerInvariant()) symbols=$($Symbols.ToLowerInvariant())"

foreach ($selectedPackage in $packages)
{
    Build-Benchmark $odin $selectedPackage $Configuration $Emit $Components $Record $Symbols $Precision $PrecisionCandidate $QueryExecution $Case $DestructionApi
}
if ($Emit -eq "Executable")
{
    Build-BenchmarkReporter $odin $Configuration
}
Write-Host "BUILD_BENCHMARKS_OK"
