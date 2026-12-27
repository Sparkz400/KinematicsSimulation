# Run against a sim-app test executable printed by:
# cargo test --profile quick --locked -p sim-app --bin sim-app --no-run
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Executable,
    [Parameter(Mandatory)][string]$OutputDirectory,
    [switch]$Candidate,
    [ValidateRange(0, 100000)][int]$Frames = 0,
    [string]$Subjects = '',
    [ValidateSet('low','medium','high')][string]$Quality = 'high',
    [switch]$Adaptive,
    [ValidateRange(0, 10000)][double]$MaxP99Ms = 0,
    [ValidateRange(0, 60000)][double]$MaxSetupMs = 0
)
$ErrorActionPreference = 'Stop'
if ($Frames -and ($Frames -lt 100 -or $Candidate)) {
    throw 'Use at least 100 frames for timing, without -Candidate.'
}
if (-not $Frames -and ($Subjects -or $MaxP99Ms -or $MaxSetupMs -or $Adaptive)) {
    throw 'Timing options require -Frames.'
}
$exe = (Resolve-Path -LiteralPath $Executable).Path
$out = (New-Item -ItemType Directory -Path $OutputDirectory).FullName
$work = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../crates/sim-app')).Path
$log = Join-Path $out 'renderer.log'
$old = @{}
# Avoid inheriting a filter, a moving view or an export from another test.
foreach ($item in (Get-ChildItem Env: | Where-Object { $_.Name -like 'SIM_PICTURES*' -or $_.Name -in 'SIM_RECORD_REFERENCE','RUST_LOG' })) {
    $old[$item.Name] = $item.Value
}
Push-Location $work
try {
    foreach ($key in $old.Keys) { [Environment]::SetEnvironmentVariable($key,[NullString]::Value) }
    $env:SIM_PICTURES = $out
    $env:SIM_PICTURES_WINDOW = '1440x900'
    $env:SIM_PICTURES_AT = '0'
    $env:SIM_PICTURES_SHOW = 'medium'
    $env:RUST_LOG = 'error'
    if ($Frames) {
        $env:SIM_PICTURES_WINDOW = '3840x2160'
        $env:SIM_PICTURES_AT = '1'
        $env:SIM_PICTURES_FRAMES = "$Frames"
        $env:SIM_PICTURES_SHOW = "$Quality;planned"
        if ($Adaptive) { $env:SIM_PICTURES_SHOW += ';adaptive' }
        $env:SIM_PICTURES_TIMING_ONLY = '1'
        if ($Subjects) { $env:SIM_PICTURES_OF = $Subjects }
    }
    & $exe --exact pictures::every_machine_from_two_sides --ignored --nocapture *> $log
    if ($LASTEXITCODE -ne 0 -or -not (Select-String -LiteralPath $log -SimpleMatch '1 passed' -Quiet) -or
        (Select-String -LiteralPath $log -Pattern 'ERROR ' -Quiet)) { throw "Renderer failed. See $log" }
    if ($Frames) {
        $prepare = $null
        $targets = @{}
        $scales = @{}
        $rows = foreach ($line in (Get-Content -LiteralPath $log)) {
            if ($line -match '^subject (.+)$') { $subject = $Matches[1]; $view = 'front' }
            if ($line -match '^view preparation ([0-9.]+) ms') { $prepare = [double]$Matches[1] }
            if ($line -match '^setup GPU wait ([0-9.]+) ms') { $setup = [double]$Matches[1] }
            if ($line -match '^target (setup|start|end) (\d+x\d+) scale ([0-9.]+)$') {
                $targets[$Matches[1]] = $Matches[2]
                $scales[$Matches[1]] = [double]$Matches[3]
            }
            if ($line -match '^frames: median ([0-9.]+) ms, 95 % within ([0-9.]+) ms, 99 % within ([0-9.]+) ms, max ([0-9.]+) ms, over 1/60 s: (\d+)/(\d+)') {
                if ($null -eq $setup -or $targets.Count -ne 3 -or $Frames -ne [int]$Matches[6]) { throw "Incomplete timings. See $log" }
                [pscustomobject]@{
                    subject=$subject; view=$view; setup_ms=$setup; median_ms=[double]$Matches[1]
                    p95_ms=[double]$Matches[2]; p99_ms=[double]$Matches[3]; worst_ms=[double]$Matches[4]
                    late=[int]$Matches[5]; frames=$Frames
                    preparation_ms=$prepare; switch_ms=if ($null -ne $prepare) { $prepare+$setup }
                    setup_target=$targets.setup; start_target=$targets.start; end_target=$targets.end
                    setup_scale=$scales.setup; start_scale=$scales.start; end_scale=$scales.end
                }
                $targets.Clear()
                $scales.Clear()
                $setup = $null
                $prepare = $null
                $view = 'back'
            }
        }
        $count = @(Select-String -LiteralPath $log -Pattern '^subject ').Count
        if (!$count -or @($rows).Count -ne 2*$count -or ($Subjects -and $Subjects.Split(',').Count -ne $count)) {
            throw "Missing views. See $log"
        }
        $rows | Export-Csv -LiteralPath (Join-Path $out 'timings.csv') -NoTypeInformation
        $rows | Format-Table
        $slow = $rows | Where-Object {
            ($MaxP99Ms -and $_.p99_ms -gt $MaxP99Ms) -or ($MaxSetupMs -and $_.setup_ms -gt $MaxSetupMs)
        }
        if ($slow) { throw "Frame or setup budget missed. See $log" }
    } else {
        if ($Candidate) { $env:SIM_RECORD_REFERENCE = '1' }
        $report = Join-Path $out 'comparison.log'
        & $exe --exact pictures::visual::compare_all_views --ignored --nocapture *> $report
        if ($LASTEXITCODE -ne 0 -or -not (Select-String -LiteralPath $report -SimpleMatch '1 passed' -Quiet)) {
            throw "Image comparison failed. See $report"
        }
        Get-Content -LiteralPath $report -Tail 4
    }
} finally {
    Pop-Location
    foreach ($item in (Get-ChildItem Env: | Where-Object { $_.Name -like 'SIM_PICTURES*' -or $_.Name -in 'SIM_RECORD_REFERENCE','RUST_LOG' })) {
        [Environment]::SetEnvironmentVariable($item.Name,[NullString]::Value)
    }
    foreach ($key in $old.Keys) { [Environment]::SetEnvironmentVariable($key,$old[$key]) }
}
