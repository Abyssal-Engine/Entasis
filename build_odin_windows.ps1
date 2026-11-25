[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateNotNullOrEmpty()]
    [string]$OdinExe,
    [ValidateSet("Development", "Release", "All")]
    [string]$Configuration = "Development",
    [ValidateSet("Float32", "Mixed64")]
    [string]$Precision = "Float32",
    [ValidateSet("Api", "Showcase")]
    [string]$Category = "Api",
    [ValidateNotNullOrEmpty()]
    [string]$Package
)
. (Join-Path $PSScriptRoot "tools/build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "tools/build/scripts/windows/process.ps1")
. (Join-Path $PSScriptRoot "tools/examples/scripts/windows/example_packages.ps1")
if ($PSBoundParameters.ContainsKey("Package"))
{
    Assert-ExamplePackage $Package $Category
}
[string[]]$packages = @()
if ($PSBoundParameters.ContainsKey("Package"))
{
    $packages = @($Package)
}
else
{
    $packages = @(Get-ExamplePackages $Category)
}
if ($Precision -eq "Mixed64" -and ($packages -contains "destruction_cook" -or $packages -contains "destruction_prefractured" -or $packages -contains "destruction_citadel" -or $packages -contains "destruction_slice" -or $packages -contains "destruction_connectivity" -or $packages -contains "destruction_blast_cover" -or $packages -contains "destruction_moving_front" -or $packages -contains "destruction_precision_breach"))
{
    [Console]::Error.WriteLine("Destruction examples require Float32")
    exit 2
}
$odin = Resolve-OdinBinary $OdinExe
$configurations = @($Configuration)
if ($Configuration -eq "All")
{
    $configurations = @("Development", "Release")
}
[string]$sourceGroup = if ($Category -eq "Showcase")
{
    "showcases"
}
else
{
    "api"
}
[string]$artifactGroup = if ($Category -eq "Showcase")
{
    "showcases"
}
else
{
    "examples"
}
Write-Host "EXAMPLE_BUILD_CONFIG configuration=$($Configuration.ToLowerInvariant()) category=$($Category.ToLowerInvariant()) packages=$($packages -join ',')"

function Build-Example([string]$SelectedPackage, [string]$SelectedConfiguration)
{
    Initialize-OdinProfile $artifactGroup $SelectedPackage $SelectedConfiguration $Precision
    $script:OdinProfileArguments += "-define:ENTASIS_PRECISION=$($Precision.ToLowerInvariant())"
    $configurationName = $SelectedConfiguration.ToLowerInvariant()
    Write-Host "[example build] $SelectedPackage configuration=$configurationName executable=$script:OdinProfileOutput"
    $arguments = @(
        "build", (Join-Path $script:Root "examples/$sourceGroup/$SelectedPackage"),
        "-out:$script:OdinProfileOutput", "-collection:entasis=$(Join-Path $script:Root 'src')", "-collection:entasis_examples=$(Join-Path $script:Root 'examples')",
        "-target:$script:OdinTarget", "-microarch:$script:OdinMicroarch"
    )
    $arguments += $script:OdinProfileArguments
    $arguments += @(
        "-vet", "-warnings-as-errors", "-thread-count:$script:OdinThreadCount", "-linker:lld"
    )
    Invoke-BoundedProcess $odin $arguments 600
}

foreach ($selectedConfiguration in $configurations)
{
    foreach ($selectedPackage in $packages)
    {
        Build-Example $selectedPackage $selectedConfiguration
    }
}
Write-Host "BUILD_EXAMPLES_OK"
