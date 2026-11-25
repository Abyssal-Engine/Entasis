. (Join-Path $PSScriptRoot "../../../toolchains/scripts/windows/toolchain_common.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
$ErrorActionPreference = "Stop"
$script:Root = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot "../../../.."))
$script:OdinTarget = "windows_amd64"
$script:OdinMicroarch = "x86-64-v3"
$script:OdinThreadCount = [Math]::Min([Math]::Max([Environment]::ProcessorCount, 1), 8)

function Resolve-RequiredFile([string]$PathText, [string]$Owner)
{
    if ([string]::IsNullOrWhiteSpace($PathText))
    {
        throw "$Owner is required."
    }
    if (-not [System.IO.Path]::IsPathRooted($PathText))
    {
        throw "$Owner must be an absolute path: $PathText"
    }
    if (-not (Test-Path -LiteralPath $PathText -PathType Leaf))
    {
        throw "$Owner was not found: $PathText"
    }
    return (Resolve-Path -LiteralPath $PathText).Path
}

function Invoke-CapturedToFile([string]$FilePath, [string[]]$Arguments, [string]$OutputPath)
{
    $start = [Diagnostics.ProcessStartInfo]::new()
    $start.FileName = $FilePath
    $start.UseShellExecute = $false
    $start.RedirectStandardOutput = $true
    $start.RedirectStandardError = $true
    foreach ($argument in $Arguments)
    {
        $start.ArgumentList.Add($argument)
    }
    $process = [Diagnostics.Process]::new()
    $process.StartInfo = $start
    if (-not $process.Start())
    {
        throw "Failed to start: $FilePath"
    }
    $stdoutTask = $process.StandardOutput.ReadToEndAsync()
    $stderrTask = $process.StandardError.ReadToEndAsync()
    $process.WaitForExit()
    $stdout = $stdoutTask.GetAwaiter().GetResult()
    $stderr = $stderrTask.GetAwaiter().GetResult()
    if (-not [string]::IsNullOrEmpty($stderr))
    {
        [Console]::Error.Write($stderr)
    }
    if ($process.ExitCode -ne 0)
    {
        throw "Command failed ($($process.ExitCode)): $FilePath $($Arguments -join ' ')"
    }
    [System.IO.File]::WriteAllText($OutputPath, $stdout, [System.Text.UTF8Encoding]::new($false))
}

function Get-CAbiBuildRoot([string]$Configuration, [string]$Precision = "Float32")
{
    $buildPath = "build/c_abi/windows/$($Configuration.ToLowerInvariant())"
    if ($Precision -eq "Mixed64")
    {
        $buildPath = Join-Path $buildPath "mixed64"
    }
    return (Join-Path $script:Root $buildPath)
}

function Assert-CAbiBuildArtifacts(
    [string]$BuildRoot, [string]$Configuration,
    [ValidateSet("Runtime", "Cooking", "All")][string]$Library = "All",
    [ValidateSet("Shared", "Static", "All")][string]$Linkage = "All")
{
    [string[]]$names = @("entasis", "entasis_cooking")
    if ($Library -eq "Runtime")
    {
        $names = @("entasis")
    }
    elseif ($Library -eq "Cooking")
    {
        $names = @("entasis_cooking")
    }
    foreach ($name in $names)
    {
        [string[]]$required = @()
        if ($Linkage -ne "Static")
        {
            $required += @("$name.dll", "$name.lib")
            [string]$pdb = Join-Path $BuildRoot "$name.pdb"
            if ($Configuration -eq "Development")
            {
                $required += "$name.pdb"
            }
            elseif (Test-Path -LiteralPath $pdb)
            {
                throw "Release build produced a forbidden PDB: $pdb"
            }
        }
        if ($Linkage -ne "Shared")
        {
            $required += "${name}_static.lib"
        }
        foreach ($artifact in $required)
        {
            [string]$path = Join-Path $BuildRoot $artifact
            if (-not (Test-Path -LiteralPath $path -PathType Leaf))
            {
                throw "Missing C ABI build artifact: $path"
            }
        }
    }
}
