# Builds the release binaries (the profile `release` as Cargo.toml has it) and packs them into
# dist/kinematics-simulation-<version>-windows-x64.zip with README, licences, docs, the three example configs and
# THIRD-PARTY-LICENSES.md, and the MSI from the same folder (tools/installer.wxs), when WiX 5 is installed:
# dotnet tool install --global wix --version 5.0.2
# Run from anywhere: pwsh tools/package.ps1 [build|sign|pack|sign-msi]. Honours CARGO_TARGET_DIR. One step alone, for the
# release workflow, which signs on a machine that compiled nothing (docs/development/signing.md): build leaves the
# programs in the target folder's release\, sign signs them there, pack packs them, sign-msi signs the MSI in dist. Without
# a word: all four. The two that sign take WINDOWS_CERTIFICATE (a PFX in base64) and WINDOWS_CERTIFICATE_PASSWORD, and
# start signtool alone; where they are not set, the files stay unsigned.
param([ValidateSet('all', 'build', 'sign', 'pack', 'sign-msi')][string]$Step = 'all')
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

$version = (Select-String -Path Cargo.toml -Pattern '^version = "(.+)"').Matches[0].Groups[1].Value
$numbers = ($version -split '-')[0]
$target = if ($env:CARGO_TARGET_DIR) { $env:CARGO_TARGET_DIR } else { Join-Path $root 'target' }

function Get-SdkTool($name) {
    $found = Get-ChildItem "${env:ProgramFiles(x86)}\Windows Kits\10\bin\10.*\x64\$name" | Sort-Object { [version]$_.Directory.Parent.Name }
    if (-not $found) { throw "$name not found: it comes with the Windows SDK" }
    $found[-1].FullName
}

# The C runtime is linked in: a Windows without the Visual C++ redistributable has no vcruntime140.dll. The version
# resource is what Explorer shows and what a signing service holds against the project's name and version.
$programs = [ordered]@{
    'sim-app' = '--bin sim-app', 'sim-app.exe', 'Kinematics Simulation'
    'sim-cli' = '--bin sim-cli', 'sim-cli.exe', 'Kinematics Simulation, command line'
    'sim-opcua' = '--bin sim-opcua', 'sim-opcua.exe', 'Kinematics Simulation, OPC UA server'
    'sim-fmi' = '--lib --crate-type cdylib', 'sim_fmi.dll', 'Kinematics Simulation, FMI library'
}
$name = "kinematics-simulation-$version-windows-x64"
$msi = Join-Path $root "dist/$name.msi"

# Signs with a timestamp, so that the signature outlives the certificate.
function Add-Signature([string[]]$files) {
    if (-not $env:WINDOWS_CERTIFICATE) {
        Write-Output "$($env:GITHUB_ACTIONS ? '::notice::' : '')no WINDOWS_CERTIFICATE: signtool leaves these unsigned: $($files | Split-Path -Leaf)"
        return
    }
    $pfx = New-TemporaryFile
    try {
        [IO.File]::WriteAllBytes($pfx, [Convert]::FromBase64String($env:WINDOWS_CERTIFICATE))
        & (Get-SdkTool signtool.exe) sign /q /fd sha256 /f $pfx /p $env:WINDOWS_CERTIFICATE_PASSWORD `
            /tr http://timestamp.digicert.com /td sha256 /d 'Kinematics Simulation' $files
        if ($LASTEXITCODE -ne 0) { throw "signtool failed" }
    } finally {
        Remove-Item -Force $pfx
    }
}

if ($Step -in 'all', 'build') {
    $rc = Get-SdkTool rc.exe
    $resources = New-Item -ItemType Directory -Force (Join-Path $target 'version-resources')
    $flags = $env:RUSTFLAGS
    $env:RUSTFLAGS = "$flags -C target-feature=+crt-static".Trim()
    try {
        foreach ($package in $programs.Keys) {
            $what, $file, $description = $programs[$package]
            $numeric = ($numbers -replace '\.', ',') + ',0'
            Set-Content -Encoding ascii "$resources/$package.rc" @"
1 VERSIONINFO
FILEVERSION $numeric
PRODUCTVERSION $numeric
FILETYPE $(if ($file -like '*.dll') { 2 } else { 1 })
{
  BLOCK "StringFileInfo" { BLOCK "040904B0" {
    VALUE "CompanyName", "Kinematics Simulation"
    VALUE "FileDescription", "$description"
    VALUE "FileVersion", "$version"
    VALUE "LegalCopyright", "MIT OR Apache-2.0"
    VALUE "OriginalFilename", "$file"
    VALUE "ProductName", "Kinematics Simulation"
    VALUE "ProductVersion", "$version"
  } }
  BLOCK "VarFileInfo" { VALUE "Translation", 0x0409, 1200 }
}
"@
            & $rc /nologo /fo "$resources/$package.res" "$resources/$package.rc"
            if ($LASTEXITCODE -ne 0) { throw "rc failed for $package" }
            cargo rustc --release --locked -p $package @($what -split ' ') -- -C "link-arg=$resources\$package.res"
            if ($LASTEXITCODE -ne 0) { throw "cargo build failed for $package" }
        }
    } finally {
        $env:RUSTFLAGS = $flags
    }
}
if ($Step -in 'all', 'sign') { Add-Signature ($programs.Values | ForEach-Object { Join-Path $target "release/$($_[1])" }) }
if ($Step -eq 'sign-msi') { Add-Signature $msi }
if ($Step -notin 'all', 'pack') { return }

$stage = Join-Path $root "dist/$name"
if (Test-Path $stage) { Remove-Item -Recurse -Force $stage }
New-Item -ItemType Directory -Force "$stage/bin", "$stage/configs/t-gantry", "$stage/configs/single-axis" | Out-Null

foreach ($package in $programs.Keys) {
    Copy-Item (Join-Path $target "release/$($programs[$package][1])") "$stage/bin/"
}
Copy-Item README.md, CHANGELOG.md, LICENSE-MIT, LICENSE-APACHE, THIRD-PARTY-LICENSES.md $stage
Copy-Item -Recurse docs "$stage/docs"
# File names kept: the app picks CAD meshes by config file name. The meshes themselves (vendor CAD, not in the
# repository) are not packed.
Copy-Item crates/machine-t-gantry/default.toml, crates/machine-t-gantry/exct-30.toml "$stage/configs/t-gantry/"
Copy-Item crates/machine-single-axis/default.toml "$stage/configs/single-axis/"

$zip = Join-Path $root "dist/$name.zip"
if (Test-Path $zip) { Remove-Item $zip }
Compress-Archive -Path $stage -DestinationPath $zip
Write-Output $zip

# The stage folder goes in any case, also when the MSI step throws.
try {
    if (Get-Command wix -ErrorAction SilentlyContinue) {
        # An MSI version is numbers only: 1.0.0-rc.1 installs as 1.0.0.
        wix build tools/installer.wxs -arch x64 -d "Version=$numbers" -d "Stage=$stage" -o $msi
        if ($LASTEXITCODE -ne 0) { throw "wix build failed" }
        Remove-Item (Join-Path $root "dist/$name.wixpdb") -ErrorAction SilentlyContinue
        if ($Step -eq 'all') { Add-Signature $msi }
        Write-Output $msi
    } else {
        # A release must not ship without its MSI: on CI (GitHub sets CI=true) a missing wix is an error, locally a warning.
        if ($env:CI -in "true", "1") { throw "wix not found: the release needs the MSI (dotnet tool install --global wix --version 5.0.2)" }
        Write-Warning "wix not found: no MSI (dotnet tool install --global wix --version 5.0.2)"
    }
} finally {
    Remove-Item -Recurse -Force $stage
}
