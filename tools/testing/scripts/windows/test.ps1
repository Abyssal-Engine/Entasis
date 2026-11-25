[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateNotNullOrEmpty()]
    [string]$OdinExe,
    [Parameter(Mandatory = $true)]
    [ValidateSet(
        "precision-bounds", "precision-broadphase", "precision-storage", "precision-collisions", "precision-constraints", "precision-targets", "precision-mutations", "precision-callbacks", "precision-queries", "precision-snapshots", "benchmark-precision",
        "destruction", "destruction-benchmark", "convex-shards", "destruction-boundary", "destruction-physical-boundary", "fracture-jobs-boundary", "fracture-activation-boundary",
        "root", "scene-stability", "benchmark-solver-contacts", "benchmark-stage-work", "benchmark-fixed-work", "benchmark-support", "benchmark-report", "benchmark-abi-overhead", "benchmark-quality", "benchmark-query", "benchmark-spatial-query", "benchmark-world-lifecycle", "physics-visuals", "physics-viewer", "cooking", "bodies", "broadphase", "collections", "collision-batching",
        "collision-pairs", "contact-optimization", "constraints", "intrinsics", "islands", "layout",
        "narrowphase-integration", "queries", "public-api", "release-parity", "shapes",
        "simulation", "solver-kernels", "sweeps", "tasking-multi", "tasking-single",
        "threading", "trees", "utilities-bundles", "utilities-math", "utilities-memory"
    )]
    [string]$Scope,
    [ValidateSet("Development", "Release")]
    [string]$Configuration = "Development",
    [string]$Tests,
    [string]$Threads,
    [ValidateSet("Float32", "Mixed64")]
    [string]$Precision = "Float32",
    [ValidateSet("lowlevel", "session", IgnoreCase = $false)]
    [string]$DestructionApi = "session",
    [ValidateSet("Off", "On")]
    [string]$MathChecks = "Off",
    [ValidateSet("baseline", "origin", "mixed64")]
    [string]$PrecisionCandidate,
    [ValidateRange(1, 3600)]
    [int]$TimeoutSeconds
)
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "test_support.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
$testNames = ""
$testDisplay = "all"
if ($PSBoundParameters.ContainsKey("Tests"))
{
    $testNames = Resolve-TestSelectorList $Tests
    $testDisplay = $testNames
}
$testThreads = $script:TestThreads
if ($PSBoundParameters.ContainsKey("Threads"))
{
    $testThreads = Resolve-TestThreadCount $Threads
}
if ($Scope -eq "benchmark-precision")
{
    if (-not $PSBoundParameters.ContainsKey("PrecisionCandidate"))
    {
        [Console]::Error.WriteLine("benchmark-precision requires -PrecisionCandidate")
        exit 2
    }
    [string]$candidatePrecision = if ($PrecisionCandidate -eq "mixed64")
    {
        "Mixed64"
    }
    else
    {
        "Float32"
    }
    if ($PSBoundParameters.ContainsKey("Precision") -and $Precision -ne $candidatePrecision)
    {
        [Console]::Error.WriteLine("Conflicting precision and candidate")
        exit 2
    }
    $Precision = $candidatePrecision
}
elseif ($PSBoundParameters.ContainsKey("PrecisionCandidate"))
{
    [Console]::Error.WriteLine("-PrecisionCandidate is only valid for benchmark-precision")
    exit 2
}
if ($Scope.StartsWith("precision-") -and $Precision -ne "Mixed64")
{
    [Console]::Error.WriteLine("Precision scopes require Mixed64")
    exit 2
}
if ($Scope -in @("benchmark-stage-work", "benchmark-fixed-work") -and $Precision -ne "Float32")
{
    [Console]::Error.WriteLine("New benchmark test scopes require Float32")
    exit 2
}
if ($PSBoundParameters.ContainsKey("DestructionApi") -and ($Scope -ne "destruction-benchmark" -or $Precision -ne "Float32"))
{
    [Console]::Error.WriteLine("DestructionApi requires destruction-benchmark and Float32")
    exit 2
}
$odin = Resolve-OdinBinary $OdinExe
$package = Get-TestPackageForScope $Scope
Write-Host "TEST_CONFIG scope=$Scope tests=$testDisplay threads=$testThreads"
Invoke-TestPackage $odin $package $Configuration $testNames $testThreads $Precision $MathChecks $PrecisionCandidate $TimeoutSeconds $DestructionApi
Write-Host "TEST_OK scope=$Scope"
