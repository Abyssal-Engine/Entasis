[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateSet("Development", "Release")]
    [string]$Configuration = "Release"
)
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
[string]$odin = Resolve-OdinBinary ""
Initialize-OdinProfile "tools/solver-contact-capture" "solver_contact_capture" $Configuration "Float32"
[string[]]$arguments = @(
    "build", (Join-Path $script:Root "tools/benchmark/solver_contacts/capture"),
    "-out:$script:OdinProfileOutput",
    "-collection:entasis=$(Join-Path $script:Root 'src')",
    "-collection:entasis_tools=$(Join-Path $script:Root 'tools')",
    "-collection:entasis_examples=$(Join-Path $script:Root 'examples')",
    "-define:ENTASIS_PRECISION=float32",
    "-target:$script:OdinTarget", "-microarch:$script:OdinMicroarch",
    "-vet", "-warnings-as-errors", "-thread-count:$script:OdinThreadCount", "-linker:lld"
) + $script:OdinProfileArguments
Invoke-BoundedProcess $odin $arguments 600
Write-Host "SOLVER_CONTACT_CAPTURE_BUILD_OK executable=$script:OdinProfileOutput"
