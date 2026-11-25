$ErrorActionPreference = "Stop"
function Stop-ViewerUsage([string]$Message)
{
    [Console]::Error.WriteLine("error: $Message")
    exit 2
}
$names = @{
    "-renderer" = "renderer"
    "-configuration" = "configuration"
    "-scenario" = "scenario"
    "-input" = "input"
    "-workers" = "workers"
    "-recipe" = "recipe"
    "-replay" = "replay"
    "-results" = "results"
    "-compare" = "compare"
    "-package" = "package"
    "-frame" = "frame"
    "-screenshot" = "screenshot"
    "-memorymib" = "memory-mib"
    "-windowsize" = "window-size"
    "-diagnosticframes" = "diagnostic-frames"
    "-timingoutput" = "timing-output"
    "-framepacing" = "frame-pacing"
    "-builddirectory" = "build-directory"
    "-timeoutseconds" = "timeout-seconds"
}
$options = @{}
for ($index = 0; $index -lt $args.Count; $index += 2)
{
    $key = ([string]$args[$index]).ToLowerInvariant()
    if (-not $names.ContainsKey($key) -or $options.ContainsKey($key))
    {
        Stop-ViewerUsage "unknown or duplicate option: $key"
    }
    if ($index + 1 -ge $args.Count -or [string]::IsNullOrWhiteSpace($args[$index + 1]) -or ([string]$args[$index + 1]).StartsWith("-"))
    {
        Stop-ViewerUsage "$key requires a value"
    }
    $options[$key] = [string]$args[$index + 1]
}
$configuration = "development"
if ($options.ContainsKey("-configuration"))
{
    $configuration = $options["-configuration"].ToLowerInvariant()
}
if ($configuration -notin @("development", "release"))
{
    Stop-ViewerUsage "configuration must be development|release"
}
$selections = @($options.Keys | Where-Object { $_ -in @("-scenario", "-recipe", "-replay", "-results") })
if ($selections.Count -gt 1 -or ($options.ContainsKey("-compare") -and -not $options.ContainsKey("-replay")) -or
    ($options.ContainsKey("-package") -and -not $options.ContainsKey("-results")))
{
    Stop-ViewerUsage "conflicting selection, compare requires replay, package requires results"
}
if ($options.ContainsKey("-input") -and
    ($options["-input"] -cnotin @("live", "scripted") -or -not $options.ContainsKey("-scenario") -or
        $options.ContainsKey("-diagnosticframes") -or $options.ContainsKey("-timingoutput") -or $options.ContainsKey("-framepacing")))
{
    Stop-ViewerUsage "input requires live|scripted and ordinary scenario startup"
}
if ($options.ContainsKey("-workers") -and
    ($options["-workers"] -notmatch '^[0-9]{1,2}$' -or [int]$options["-workers"] -lt 1 -or
        [int]$options["-workers"] -gt 32 -or -not $options.ContainsKey("-scenario")))
{
    Stop-ViewerUsage "workers must be 1..32 and requires scenario startup"
}
if ($options.ContainsKey("-frame") -and
    ($options["-frame"] -notmatch '^[0-9]{1,7}$' -or [int]$options["-frame"] -gt 1000000 -or
        (-not $options.ContainsKey("-replay") -and -not $options.ContainsKey("-screenshot"))))
{
    Stop-ViewerUsage "frame must be 0..1000000 and requires replay or screenshot"
}
if ($options.ContainsKey("-memorymib") -and
    ($options["-memorymib"] -notmatch '^[0-9]{2,5}$' -or [int]$options["-memorymib"] -lt 64 -or [int]$options["-memorymib"] -gt 16384))
{
    Stop-ViewerUsage "MemoryMiB must be 64..16384"
}
if ($options.ContainsKey("-windowsize"))
{
    if ($options["-windowsize"] -notmatch '^([0-9]{3,4}),([0-9]{3,4})$' -or
        [int]$Matches[1] -lt 640 -or [int]$Matches[1] -gt 7680 -or [int]$Matches[2] -lt 480 -or [int]$Matches[2] -gt 4320)
    {
        Stop-ViewerUsage "WindowSize must be 640..7680 by 480..4320"
    }
}
if ($options.ContainsKey("-diagnosticframes") -ne $options.ContainsKey("-timingoutput") -or
    ($options.ContainsKey("-framepacing") -and -not $options.ContainsKey("-diagnosticframes")))
{
    Stop-ViewerUsage "diagnostic frames and timing output are paired; frame pacing requires diagnostics"
}
if ($options.ContainsKey("-diagnosticframes"))
{
    if ($options["-diagnosticframes"] -notmatch '^[0-9]{1,5}$' -or
        [int]$options["-diagnosticframes"] -lt 2 -or [int]$options["-diagnosticframes"] -gt 10000 -or
        $selections.Count -ne 1 -or $options.ContainsKey("-results") -or $options.ContainsKey("-compare") -or
        $options.ContainsKey("-frame") -or $options.ContainsKey("-screenshot"))
    {
        Stop-ViewerUsage "diagnostics require 2..10000 frames and one live/replay selection without seek, comparison or screenshot"
    }
}
if ($options.ContainsKey("-framepacing") -and $options["-framepacing"] -cnotin @("capped", "uncapped"))
{
    Stop-ViewerUsage "frame pacing must be capped|uncapped"
}
if ($options.ContainsKey("-timeoutseconds") -and
    ($options["-timeoutseconds"] -notmatch '^[0-9]{1,4}$' -or [int]$options["-timeoutseconds"] -lt 1 -or
        [int]$options["-timeoutseconds"] -gt 3600 -or
        (-not $options.ContainsKey("-diagnosticframes") -and -not $options.ContainsKey("-screenshot"))))
{
    Stop-ViewerUsage "timeout must be 1..3600 seconds and requires diagnostics or screenshot"
}
if ($options.ContainsKey("-renderer") -and $options["-renderer"] -cnotin @("instanced", "indirect"))
{
    Stop-ViewerUsage "renderer must be instanced|indirect"
}
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/odin_build.ps1")
. (Join-Path $PSScriptRoot "../../../build/scripts/windows/process.ps1")
[string]$buildDirectory = Join-Path $script:Root "build/physics-viewer/windows/$configuration"
if ($options.ContainsKey("-builddirectory"))
{
    $buildDirectory = $options["-builddirectory"]
    if (-not [IO.Path]::IsPathRooted($buildDirectory))
    {
        $buildDirectory = Join-Path $script:Root $buildDirectory
    }
}
$exe = Join-Path $buildDirectory "physics_viewer.exe"
if (-not (Test-Path -LiteralPath $exe -PathType Leaf))
{
    Stop-ViewerUsage "build viewer first: $exe"
}
$arguments = @()
foreach ($key in $options.Keys)
{
    if ($key -in @("-configuration", "-builddirectory", "-timeoutseconds"))
    {
        continue
    }
    $value = $options[$key]
    if ($key -in @("-recipe", "-replay", "-results", "-compare", "-screenshot", "-timingoutput") -and -not [IO.Path]::IsPathRooted($value))
    {
        $value = Join-Path $script:Root $value
    }
    if ($key -in @("-screenshot", "-timingoutput") -and ((Test-Path -LiteralPath $value) -or -not (Test-Path -LiteralPath (Split-Path $value -Parent) -PathType Container)))
    {
        Stop-ViewerUsage "output must be new and its parent must exist"
    }
    $arguments += "--$($names[$key])=$value"
}
Push-Location -LiteralPath $script:Root
try
{
if ($options.ContainsKey("-screenshot") -or $options.ContainsKey("-diagnosticframes"))
{
    [int]$timeout = 60
    if ($options.ContainsKey("-diagnosticframes"))
    {
        $timeout = [int][Math]::Ceiling([int]$options["-diagnosticframes"] / 60.0) + 30
    }
    if ($options.ContainsKey("-timeoutseconds"))
    {
        $timeout = [int]$options["-timeoutseconds"]
    }
    Invoke-BoundedProcess $exe $arguments $timeout
}
else
{
    Invoke-Checked $exe $arguments
}

}
finally
{
    Pop-Location
}
