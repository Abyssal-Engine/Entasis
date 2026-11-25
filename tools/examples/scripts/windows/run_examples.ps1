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
    [string]$Package,
    [ValidateNotNullOrEmpty()]
    [string]$InputPath,
    [ValidateNotNullOrEmpty()]
    [string]$OutputPath,
    [switch]$SkipBuild
)
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
. (Join-Path $PSScriptRoot "example_packages.ps1")
if ($PSBoundParameters.ContainsKey("InputPath") -and $PSBoundParameters.ContainsKey("OutputPath"))
{
    [Console]::Error.WriteLine("InputPath and OutputPath cannot be combined")
    exit 2
}
if (($PSBoundParameters.ContainsKey("InputPath") -and $Package -cne "destruction_prefractured") -or
    ($PSBoundParameters.ContainsKey("OutputPath") -and ($Package -cne "destruction_cook" -or $Configuration -eq "All")) -or
    ($Category -ne "Api" -and ($PSBoundParameters.ContainsKey("InputPath") -or $PSBoundParameters.ContainsKey("OutputPath"))))
{
    [Console]::Error.WriteLine("InputPath requires explicit destruction_prefractured and OutputPath requires destruction_cook with one configuration")
    exit 2
}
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
$configurations = @($Configuration)
if ($Configuration -eq "All")
{
    $configurations = @("Development", "Release")
}

if (-not $SkipBuild)
{
    $buildArguments = @{
        Configuration = $Configuration
        Precision = $Precision
        Category = $Category
    }
    if ($PSBoundParameters.ContainsKey("OdinExe"))
    {
        $buildArguments.OdinExe = $OdinExe
    }
    if ($PSBoundParameters.ContainsKey("Package"))
    {
        $buildArguments.Package = $Package
    }
    & (Join-Path $script:Root "build_odin_windows.ps1") @buildArguments
    if ($LASTEXITCODE -ne 0)
    {
        exit $LASTEXITCODE
    }
}

foreach ($selectedConfiguration in $configurations)
{
    foreach ($selectedPackage in $packages)
    {
        $binary = Get-ExampleBinary $selectedPackage $selectedConfiguration $Precision $Category
        if (-not (Test-Path -LiteralPath $binary -PathType Leaf))
        {
            throw "Missing example binary: $binary"
        }
        $configurationName = $selectedConfiguration.ToLowerInvariant()
        Write-Host "[example run] $selectedPackage configuration=$configurationName executable=$binary"
        [string[]]$runArguments = @()
        if ($PSBoundParameters.ContainsKey("InputPath"))
        {
            [string]$resolvedInput = [IO.Path]::GetFullPath($InputPath, $script:Root)
            $runArguments = @("--input", $resolvedInput)
        }
        elseif ($PSBoundParameters.ContainsKey("OutputPath"))
        {
            [string]$resolvedOutput = [IO.Path]::GetFullPath($OutputPath, $script:Root)
            $runArguments = @("--output", $resolvedOutput)
        }
        Invoke-BoundedProcess $binary $runArguments 120
    }
}
Write-Host "RUN_EXAMPLES_OK"
