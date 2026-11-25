$ErrorActionPreference = "Stop"
$script:Root = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot "../../../.."))
$script:OdinTarget = "windows_amd64"
$script:OdinMicroarch = "x86-64-v3"
$script:AvailableWorkerCount = [Math]::Min([Math]::Max([Environment]::ProcessorCount, 1), 64)
$script:OdinThreadCount = [Math]::Min($script:AvailableWorkerCount, 8)

function Resolve-OdinBinary([string]$OdinExe)
{
    . (Join-Path $PSScriptRoot "../../../toolchains/scripts/windows/toolchain_common.ps1")
    return (Resolve-ToolchainOdin $OdinExe)
}

function Get-SafeName([string]$Value)
{
    return ($Value -replace '[\\/]', '__')
}

function Initialize-OdinProfile(
    [string]$ArtifactGroup, [string]$Package, [string]$Configuration,
    [string]$Precision = "Float32", [string]$MathChecks = "Off")
{
    $configurationName = $Configuration.ToLowerInvariant()
    $profileBuild = Join-Path $script:Root "build\$ArtifactGroup\$configurationName"
    if ($Precision -eq "Mixed64")
    {
        $profileBuild = Join-Path $profileBuild "mixed64"
    }
    if ($MathChecks -eq "On")
    {
        $profileBuild = Join-Path $profileBuild "math-checks"
    }
    New-Item -ItemType Directory -Force -Path $profileBuild | Out-Null
    $script:OdinProfileOutput = Join-Path $profileBuild "$(Get-SafeName $Package).exe"
    $script:OdinProfilePdb = [System.IO.Path]::ChangeExtension($script:OdinProfileOutput, ".pdb")
    Remove-Item -LiteralPath $script:OdinProfileOutput, "$script:OdinProfileOutput.obj", $script:OdinProfilePdb -Force -ErrorAction SilentlyContinue
    $script:OdinProfileArguments = @(Get-OdinProfileArguments $Configuration)
    $symbols = "none"
    if ($Configuration -eq "Development")
    {
        $script:OdinProfileArguments += "-pdb-name:$script:OdinProfilePdb"
        $symbols = $script:OdinProfilePdb
    }
    Write-Host "BUILD_PROFILE package=$Package configuration=$configurationName precision=$Precision math_checks=$MathChecks executable=$script:OdinProfileOutput symbols=$symbols"
}


function Get-OdinProfileArguments([ValidateSet("Development", "Release")][string]$Configuration)
{
    switch ($Configuration)
    {
        "Development"
        {
            return @("-debug", "-o:none", "-source-code-locations:normal")
        }
        "Release"
        {
            return @("-o:speed", "-no-bounds-check", "-disable-assert", "-source-code-locations:none")
        }
    }
}
