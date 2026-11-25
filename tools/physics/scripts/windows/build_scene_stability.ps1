[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateSet("Development", "Release")]
    [string]$Configuration = "Release",
    [ValidateSet("Float32", "Mixed64")]
    [string]$Precision = "Float32"
)
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
[string]$odin = Resolve-OdinBinary ""
Initialize-OdinProfile "tools/scene-stability" "scene_stability" $Configuration $Precision
[string[]]$arguments = @(
    "build", (Join-Path $script:Root "tools/physics/diagnostics/scene_stability"),
    "-out:$script:OdinProfileOutput",
    "-collection:entasis=$(Join-Path $script:Root 'src')",
    "-collection:entasis_tools=$(Join-Path $script:Root 'tools')",
    "-collection:entasis_examples=$(Join-Path $script:Root 'examples')",
    "-define:ENTASIS_PRECISION=$($Precision.ToLowerInvariant())",
    "-define:ENTASIS_BENCHMARK_COMPONENTS=common",
    "-target:$script:OdinTarget", "-microarch:$script:OdinMicroarch",
    "-vet", "-warnings-as-errors", "-thread-count:$script:OdinThreadCount", "-linker:lld"
) + $script:OdinProfileArguments
Invoke-BoundedProcess $odin $arguments 600
Write-Host "SCENE_STABILITY_BUILD_OK executable=$script:OdinProfileOutput"
