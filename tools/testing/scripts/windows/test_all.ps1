[CmdletBinding(PositionalBinding = $false)]
param(
    [ValidateNotNullOrEmpty()]
    [string]$OdinExe,
    [ValidateSet("Development", "Release", "All")]
    [string]$Configuration = "All",
    [string]$StartPackage
)
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "test_support.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
[string[]]$packages = @($script:TestPackages) + @($script:CodegenPackages)
[int]$startIndex = 0
if ($PSBoundParameters.ContainsKey("StartPackage"))
{
    $startIndex = [Array]::IndexOf($packages, $StartPackage)
    if ($startIndex -lt 0)
    {
        [Console]::Error.WriteLine("Unknown or empty start package: $StartPackage")
        exit 2
    }
}
$odin = Resolve-OdinBinary $OdinExe

$configurations = if ($Configuration -eq "All")
{
    @("Development", "Release")
}
else
{
    @($Configuration)
}
foreach ($selectedConfiguration in $configurations)
{
    Write-Host "TEST_ALL_CONFIG configuration=$($selectedConfiguration.ToLowerInvariant()) start_package=$($packages[$startIndex])"
    for ([int]$packageIndex = $startIndex; $packageIndex -lt $packages.Count; $packageIndex++)
    {
        [string]$package = $packages[$packageIndex]
        if ($packageIndex -lt $script:TestPackages.Count)
        {
            [string]$tests = switch ($package)
            {
                "benchmark_query"
                {
                    "visual_query_extension_observations"
                }
                "benchmark_spatial_query"
                {
                    "visual_query_validation_observations,spatial_query_ray_pattern_arguments_preserve_default_and_reject_invalid_values,spatial_query_oblique_generation_preserves_constructed_hits_and_misses"
                }
                default
                {
                    ""
                }
            }
            Invoke-TestPackage $odin $package $selectedConfiguration $tests
        }
        else
        {
            Invoke-CodegenPackage $odin $package $selectedConfiguration
        }
    }
    $startIndex = 0
}
Write-Host "TEST_ALL_OK"
