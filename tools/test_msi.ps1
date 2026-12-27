# Installs, tries, upgrades and removes the MSI on this computer, silently: for the throwaway Windows runner of
# .github/workflows/packages.yml, so it refuses to run anywhere else. Zip: the release's zip with the same files.
#   pwsh tools/test_msi.ps1 -Msi NEW.msi -Zip NEW.zip [-Previous PUBLISHED.msi] [-Trusted]
# With -Previous the published version is installed first and the new one over it. -Trusted: where the files are signed,
# Windows must trust the certificate (a dry run may be signed with a test certificate).
param(
    [Parameter(Mandatory)][string]$Msi,
    [Parameter(Mandatory)][string]$Zip,
    [string]$Previous,
    [switch]$Trusted
)
$ErrorActionPreference = 'Stop'
if ($env:GITHUB_ACTIONS -ne 'true') { throw 'installs and removes the program on this computer: only on a GitHub runner' }

$product = 'Kinematics Simulation'
$folder = Join-Path $env:ProgramFiles $product
$bin = Join-Path $folder 'bin'
$shortcut = Join-Path $env:ProgramData "Microsoft\Windows\Start Menu\Programs\$product.lnk"
$key = "HKLM:\SOFTWARE\$product"
$version = (Split-Path -Leaf $Msi) -replace '^kinematics-simulation-(.+)-windows-x64\.msi$', '$1'

function Confirm-That($what, [bool]$holds) {
    if (-not $holds) { throw "FAILED: $what" }
    Write-Output "ok: $what"
}

function Invoke-Installer($verb, $file) {
    $log = Join-Path $env:RUNNER_TEMP 'msi.log'
    $run = Start-Process msiexec -ArgumentList $verb, "`"$(Resolve-Path $file)`"", '/qn', '/norestart', '/l*v', "`"$log`"" -Wait -PassThru
    if ($run.ExitCode -ne 0) { Get-Content $log -Tail 80; throw "msiexec $verb $file ended with $($run.ExitCode)" }
}

function Get-Entries {
    @(Get-ChildItem 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall' | Get-ItemProperty |
            Where-Object { $_.PSObject.Properties['DisplayName'] -and $_.DisplayName -eq $product })
}

function Get-MachinePath { [Environment]::GetEnvironmentVariable('Path', 'Machine') -split ';' | ForEach-Object { $_.TrimEnd('\') } }

function Test-Installed($ofVersion) {
    $entries = Get-Entries
    Confirm-That "one entry under the installed apps" ($entries.Count -eq 1)
    Confirm-That "of version $ofVersion ($($entries[0].DisplayVersion))" ($entries[0].DisplayVersion -eq ($ofVersion -split '-')[0])
    Confirm-That 'the start menu entry leads to the app' `
        ((New-Object -ComObject WScript.Shell).CreateShortcut($shortcut).TargetPath -eq (Join-Path $bin 'sim-app.exe'))
    $values = Get-ItemProperty $key
    Confirm-That 'the registry entries' ($values.StartMenu -eq 1 -and $values.Path -eq 1)
    Confirm-That 'bin on the PATH, once' (@(Get-MachinePath | Where-Object { $_ -eq $bin }).Count -eq 1)
}

function Test-Removed {
    Confirm-That 'no entry under the installed apps' ((Get-Entries).Count -eq 0)
    foreach ($left in $folder, $shortcut, $key) { Confirm-That "$left is gone" (-not (Test-Path $left)) }
    Confirm-That 'bin is off the PATH' (-not ((Get-MachinePath) -contains $bin))
}

# The new version's files are the zip's, no more and no fewer.
function Test-Files {
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $archive = [IO.Compression.ZipFile]::OpenRead((Resolve-Path $Zip))
    $packed = $archive.Entries.FullName | ForEach-Object { $_ -replace '\\', '/' -replace '^[^/]+/', '' } | Where-Object { $_ -and $_ -notlike '*/' }
    $archive.Dispose()
    $there = Get-ChildItem $folder -Recurse -File | ForEach-Object { $_.FullName.Substring($folder.Length + 1) -replace '\\', '/' }
    $differ = Compare-Object @($packed) @($there)
    if ($differ) { $differ | Out-String | Write-Output }
    Confirm-That "$(@($there).Count) files, as in the zip" (-not $differ)
}

# Signed, all of them are, with a timestamp; unsigned, none is, and it is said.
function Test-Signatures {
    $files = @(Resolve-Path $Msi) + @(Get-ChildItem $bin -File | ForEach-Object FullName)
    $signatures = @($files | ForEach-Object { Get-AuthenticodeSignature $_ })
    if (-not ($signatures | Where-Object Status -ne 'NotSigned')) {
        Write-Output '::notice::the Windows files are not signed'
        return
    }
    foreach ($s in $signatures) {
        $whole = $s.TimeStamperCertificate -and $s.Status -notin 'NotSigned', 'HashMismatch'
        Confirm-That "$(Split-Path -Leaf $s.Path) is signed ($($s.Status), $($s.SignerCertificate.Subject))" `
            ($whole -and (-not $Trusted -or $s.Status -eq 'Valid'))
    }
}

# The programs run on a Windows without the Visual C++ redistributable, which a runner does have: the C runtime must be
# linked in, not a DLL to be found.
function Test-Imports {
    foreach ($file in Get-ChildItem $bin -File) {
        $text = [Text.Encoding]::ASCII.GetString([IO.File]::ReadAllBytes($file.FullName))
        Confirm-That "$($file.Name) needs no Visual C++ redistributable" ($text -notmatch '(?i)(vcruntime|msvcp)\d+\w*\.dll')
    }
}

# As somebody who is no administrator: a user made for this, who owns nothing but the work folder.
function Test-AsUser {
    $name = 'kinsim-test'
    $password = ConvertTo-SecureString "Aa1!$([guid]::NewGuid())" -AsPlainText -Force
    New-LocalUser $name -Password $password | Out-Null
    $work = New-Item -ItemType Directory -Force (Join-Path $env:PUBLIC 'kinsim-test')
    try {
        # "Users" by its number: the name is translated.
        Add-LocalGroupMember -SID 'S-1-5-32-545' -Member $name
        icacls $work /grant "${name}:(OI)(CI)M" /q | Out-Null
        $credential = [pscredential]::new($name, $password)
        $config = Join-Path $folder 'configs\single-axis\default.toml'
        $commands = @(
            @('--version'),
            @('run', 'single-axis', '--config', "`"$config`"", '--move', '0.5', '--time', '0.5', '--out', "`"$work\run.csv`"")
        )
        foreach ($words in $commands) {
            $run = Start-Process (Join-Path $bin 'sim-cli.exe') -ArgumentList $words -Credential $credential -LoadUserProfile `
                -WorkingDirectory $work -RedirectStandardOutput "$work\out.txt" -RedirectStandardError "$work\err.txt" -Wait -PassThru
            Get-Content "$work\err.txt"
            Confirm-That "a normal user runs sim-cli $($words[0])" ($run.ExitCode -eq 0)
            if ($words[0] -eq '--version') {
                # The commit comes after the version.
                $said = Get-Content "$work\out.txt" -Raw
                Confirm-That "it is $version ($($said.Trim()))" ("$said " -match "^sim-cli $([regex]::Escape($version))\s")
            }
        }
        Confirm-That 'the run wrote its trace' ((Get-Content "$work\run.csv").Count -gt 100)
    } finally {
        Remove-LocalUser $name
        Remove-Item -Recurse -Force $work -ErrorAction SilentlyContinue
    }
}

# The app without a person or a graphics card: Windows' own software renderer draws the window, the app takes a picture
# of it and ends (SIM_APP_SCREENSHOT in crates/sim-app/src/main.rs).
function Test-App {
    $picture = Join-Path $env:RUNNER_TEMP 'sim-app.png'
    $env:SIM_APP_SCREENSHOT = $picture
    $env:SIM_APP_VIEW_ONLY = '1'
    $env:SIM_APP_QUALITY = 'low'
    # The software renderer draws a frame in a second or more: not the usual 600.
    $env:SIM_APP_SOON = '1'
    $env:SIM_APP_SIZE = '960x600'
    $env:WGPU_BACKEND = 'dx12'
    $env:WGPU_FORCE_FALLBACK_ADAPTER = '1'
    $run = Start-Process (Join-Path $bin 'sim-app.exe') -PassThru -RedirectStandardError "$env:RUNNER_TEMP\app.txt"
    # Without it the exit code is gone with the process.
    $null = $run.Handle
    if (-not $run.WaitForExit(1200000)) { $run.Kill(); Get-Content "$env:RUNNER_TEMP\app.txt" -Tail 40; throw 'sim-app did not end within 20 minutes' }
    # A black one of this size has 10 kB, the drawn one 360.
    $drawn = (Test-Path $picture) -and (Get-Item $picture).Length -gt 100000
    if ($run.ExitCode -ne 0 -or -not $drawn) {
        # The first message is the cause; the many of the last kind are from its own end.
        Get-Content "$env:RUNNER_TEMP\app.txt" | Where-Object { $_ -notmatch "command_queue" } | Select-Object -First 40
    }
    Confirm-That "sim-app starts and ends ($($run.ExitCode))" ($run.ExitCode -eq 0)
    Confirm-That 'it drew its window' $drawn
}

if ($Previous) {
    $before = (Split-Path -Leaf $Previous) -replace '^kinematics-simulation-(.+)-windows-x64\.msi$', '$1'
    Write-Output "== the published $before"
    Invoke-Installer '/i' $Previous
    Test-Installed $before
    Write-Output "== $version over it"
} else {
    Write-Output "== $version"
}
Invoke-Installer '/i' $Msi
Test-Installed $version
Test-Files
Test-Signatures
Test-Imports
Test-AsUser
Test-App
Write-Output '== removed'
Invoke-Installer '/x' $Msi
Test-Removed
