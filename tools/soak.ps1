# Run the ignored renderer endurance test on Windows. The executable is the
# sim-app test binary printed by cargo test --profile quick -p sim-app --bin sim-app --no-run.
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Executable,
    [Parameter(Mandatory)][string]$OutputDirectory,
    [ValidateRange(1, 86400)][int]$Seconds = 50,
    [ValidateRange(1, 500)][int]$Rounds = 4,
    [ValidateRange(0, 1000)][int]$Machines = 0,
    [string]$Subjects = '',
    [ValidateRange(1, 600)][int]$SampleSeconds = 5,
    [ValidateRange(256, 262144)][int]$PrivateLimitMiB = 8192
)
$ErrorActionPreference = 'Stop'
if ($Subjects -and $Machines) { throw 'Choose -Subjects or -Machines.' }
$exe = (Resolve-Path -LiteralPath $Executable).Path
$out = (New-Item -ItemType Directory -Path $OutputDirectory).FullName
$work = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../crates/sim-app')).Path
$log = Join-Path $out 'renderer.log'
$memory = Join-Path $out 'memory.csv'
$instance = Join-Path $out 'renderer-test.exe'
# Keep the Cargo build tree free for relinking during a long test.
Copy-Item -LiteralPath $exe -Destination $instance
$old = @{}
$settings = @{
    SIM_SOAK_SECONDS = $Seconds
    SIM_SOAK_ROUNDS = $Rounds
    SIM_SOAK_MACHINES = $Machines
    SIM_SOAK_OF = $Subjects
    SIM_PICTURES_WINDOW = '1440x900'
    RUST_LOG = 'error'
}
# A plain $null sets an empty variable since .NET 9, which the test cannot read as a number.
if (-not $Machines) { $settings['SIM_SOAK_MACHINES'] = [NullString]::Value }
foreach ($key in $settings.Keys) {
    $old[$key] = [Environment]::GetEnvironmentVariable($key)
    [Environment]::SetEnvironmentVariable($key, $settings[$key])
}
try {
    $start = [Diagnostics.Stopwatch]::StartNew()
    $app = Start-Process -FilePath $instance -WorkingDirectory $work -PassThru -WindowStyle Hidden -ArgumentList @(
        '--exact', 'pictures::repeated_machine_changes_in_one_renderer', '--ignored', '--nocapture'
    ) -RedirectStandardOutput $log -RedirectStandardError (Join-Path $out 'stderr.log')
    "pid=$($app.Id) start=$([DateTime]::UtcNow.ToString('o')) sha256=$((Get-FileHash -LiteralPath $exe).Hash)" |
        Set-Content -LiteralPath (Join-Path $out 'process.txt') -Encoding ascii
    'elapsed_ms,private_bytes,working_bytes,handles,threads,cpu_ms' | Set-Content -LiteralPath $memory -Encoding ascii
    while (-not $app.HasExited) {
        $app.Refresh()
        if ($app.HasExited) { break }
        $bytes = $app.PrivateMemorySize64
        "$($start.ElapsedMilliseconds),$bytes,$($app.WorkingSet64),$($app.HandleCount),$($app.Threads.Count),$([long]$app.TotalProcessorTime.TotalMilliseconds)" |
            Add-Content -LiteralPath $memory -Encoding ascii
        if ($bytes -gt $PrivateLimitMiB * 1MB) {
            $app.Kill()
            throw "Private memory exceeded $PrivateLimitMiB MiB"
        }
        [void]$app.WaitForExit($SampleSeconds * 1000)
    }
    $app.WaitForExit()
    Get-Content -LiteralPath $log -Tail 6
    if ($app.ExitCode -ne 0 -or -not (Select-String -LiteralPath $log -SimpleMatch '1 passed' -Quiet)) {
        throw "Endurance test failed. See $out"
    }
} finally {
    foreach ($key in $old.Keys) { [Environment]::SetEnvironmentVariable($key, $old[$key] ?? [NullString]::Value) }
    if ($app -and $app.HasExited) { Remove-Item -LiteralPath $instance }
}
