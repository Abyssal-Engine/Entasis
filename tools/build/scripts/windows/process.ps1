
function Invoke-Checked([string]$FilePath, [string[]]$Arguments)
{
    $global:LASTEXITCODE = 0
    & $FilePath @Arguments
    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0)
    {
        [Console]::Error.WriteLine("Command failed ($exitCode): $FilePath $($Arguments -join ' ')")
        exit $exitCode
    }
}

function Invoke-BoundedProcess(
    [string]$FilePath, [string[]]$Arguments, [int]$TimeoutSeconds,
    [string]$LogPrefix = "", [string]$Stage = "process")
{
    [Diagnostics.Stopwatch]$clock = [Diagnostics.Stopwatch]::StartNew()
    [long]$budgetMilliseconds = [long]$TimeoutSeconds * 1000
    [Diagnostics.ProcessStartInfo]$start = [Diagnostics.ProcessStartInfo]::new($FilePath)
    $start.UseShellExecute = $false
    $start.WorkingDirectory = $script:Root
    if ($LogPrefix.Length -gt 0)
    {
        $start.RedirectStandardOutput = $true
        $start.RedirectStandardError = $true
    }
    foreach ($argument in $Arguments)
    {
        $start.ArgumentList.Add($argument)
    }
    [Threading.CancellationTokenSource]$copyCancellation = [Threading.CancellationTokenSource]::new()
    [IO.FileStream]$stdout = $null
    [IO.FileStream]$stderr = $null
    [Threading.Tasks.Task]$stdoutTask = $null
    [Threading.Tasks.Task]$stderrTask = $null
    [Diagnostics.Process]$process = $null
    [int]$exitCode = 124
    [long]$observedPeak = 0
    try
    {
        if ($LogPrefix.Length -gt 0)
        {
            $stdout = [IO.File]::Create("$LogPrefix.stdout.txt")
            $stderr = [IO.File]::Create("$LogPrefix.stderr.txt")
        }
        $process = [Diagnostics.Process]::Start($start)
        if ($LogPrefix.Length -gt 0)
        {
            $stdoutTask = $process.StandardOutput.BaseStream.CopyToAsync($stdout, 4096, $copyCancellation.Token)
            $stderrTask = $process.StandardError.BaseStream.CopyToAsync($stderr, 4096, $copyCancellation.Token)
        }
        while (-not $process.HasExited)
        {
            $observedPeak = Get-ProcessPeakWorkingSet $process $observedPeak
            [long]$remaining = $budgetMilliseconds - $clock.ElapsedMilliseconds
            if ($remaining -le 0)
            {
                break
            }
            [void]$process.WaitForExit([int][Math]::Min($remaining, 100))
        }
        if ($process.HasExited -and $clock.ElapsedMilliseconds -lt $budgetMilliseconds)
        {
            $exitCode = $process.ExitCode
            if ($LogPrefix.Length -gt 0)
            {
                foreach ($task in @($stdoutTask, $stderrTask))
                {
                    [long]$remaining = $budgetMilliseconds - $clock.ElapsedMilliseconds
                    if ($remaining -le 0 -or -not $task.Wait([int][Math]::Min($remaining, [int]::MaxValue)))
                    {
                        $exitCode = 124
                        break
                    }
                }
            }
        }
        if ($exitCode -eq 124)
        {
            [string]$message = "PROCESS_TIMEOUT stage=$Stage timeout_seconds=$TimeoutSeconds elapsed_ms=$($clock.ElapsedMilliseconds)"
            [Console]::Error.WriteLine($message)
            if ($LogPrefix.Length -gt 0)
            {
                [IO.File]::WriteAllText("$LogPrefix.timeout.txt", $message)
            }
        }
    }
    finally
    {
        $copyCancellation.Cancel()
        try
        {
            if ($null -ne $process -and -not $process.HasExited)
            {
                try
                {
                    $process.Kill($true)
                }
                catch [InvalidOperationException]
                {
                    if (-not $process.HasExited)
                    {
                        throw
                    }
                }
                [long]$remaining = $budgetMilliseconds - $clock.ElapsedMilliseconds
                if ($remaining -gt 0)
                {
                    [void]$process.WaitForExit([int][Math]::Min($remaining, [int]::MaxValue))
                }
            }
        }
        finally
        {
            if ($null -ne $process)
            {
                $process.Dispose()
            }
            if ($null -ne $stdout)
            {
                $stdout.Dispose()
            }
            if ($null -ne $stderr)
            {
                $stderr.Dispose()
            }
            $copyCancellation.Dispose()
        }
    }
    if ($LogPrefix.Length -gt 0)
    {
        Write-ProcessObservation $clock $LogPrefix $Stage $observedPeak
        [Console]::Out.Write([IO.File]::ReadAllText("$LogPrefix.stdout.txt"))
        [Console]::Error.Write([IO.File]::ReadAllText("$LogPrefix.stderr.txt"))
    }
    if ($exitCode -ne 0)
    {
        exit $exitCode
    }
}

function Get-ProcessPeakWorkingSet([Diagnostics.Process]$Process, [long]$PreviousPeak)
{
    try
    {
        $Process.Refresh()
        return [Math]::Max($PreviousPeak, $Process.PeakWorkingSet64)
    }
    catch [InvalidOperationException]
    {
        return $PreviousPeak
    }
    catch [ComponentModel.Win32Exception]
    {
        return $PreviousPeak
    }
}

function Write-ProcessObservation(
    [Diagnostics.Stopwatch]$Clock, [string]$LogPrefix, [string]$Stage, [long]$ObservedPeak = 0)
{
    [string]$memoryState = "unavailable"
    [string]$peak = ""
    if ($ObservedPeak -gt 0)
    {
        $memoryState = "available"
        $peak = $ObservedPeak.ToString([Globalization.CultureInfo]::InvariantCulture)
    }
    [Diagnostics.Process]$parent = [Diagnostics.Process]::GetCurrentProcess()
    try
    {
        [string]$placement = "cpu=$([Environment]::GetEnvironmentVariable('PROCESSOR_IDENTIFIER')) logical_cpus=$([Environment]::ProcessorCount) inherited_affinity=$($parent.ProcessorAffinity.ToInt64())"
        [string]$line = "PROCESS_OBSERVATION stage=$Stage elapsed_ms=$($Clock.ElapsedMilliseconds) memory=$memoryState peak_working_set_bytes=$peak peak_scope=observed_while_running $placement"
        [IO.File]::AppendAllText("$LogPrefix.stdout.txt", "$line`n")
    }
    finally
    {
        $parent.Dispose()
    }
}
