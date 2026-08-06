<#
.SYNOPSIS
    Fetch the pinned prebuilt MuJoCo Windows release into vendor/mujoco.

.DESCRIPTION
    Reads MUJOCO_* variables from versions.lock, downloads the pinned archive,
    verifies its SHA256, and extracts it into vendor/mujoco/ with the layout the
    build system expects:
        vendor/mujoco/include/mujoco/mujoco.h
        vendor/mujoco/lib/mujoco.lib
        vendor/mujoco/bin/mujoco.dll

    SECURITY: The first time you run this, MUJOCO_SHA256 in versions.lock is
    empty ("unverified"). The script downloads, prints the computed SHA256, and
    STOPS. Confirm the release authenticity out-of-band, paste the printed hash
    into versions.lock, and re-run. Subsequent runs verify against it and refuse
    to proceed on mismatch. This does not install anything system-wide.

.EXAMPLE
    pwsh tools/bootstrap/fetch_mujoco.ps1
    pwsh tools/bootstrap/fetch_mujoco.ps1 -Force   # re-extract even if present
#>
[CmdletBinding()]
param(
    [switch]$Force
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest
# Windows PowerShell 5.1 renders a live progress bar for Invoke-WebRequest that
# makes large downloads extremely slow; silence it.
$ProgressPreference = 'SilentlyContinue'

# Repo root is two levels up from tools/bootstrap/. Use a single ChildPath so
# this works on both Windows PowerShell 5.1 and PowerShell 7+ (5.1's Join-Path
# does not accept the 3-argument form).
$RepoRoot = Resolve-Path (Join-Path $PSScriptRoot '..\..')
$LockFile = Join-Path $RepoRoot 'versions.lock'
$VendorDir = Join-Path $RepoRoot 'vendor\mujoco'

if (-not (Test-Path $LockFile)) { throw "versions.lock not found at $LockFile" }

# --- Parse versions.lock (KEY=VALUE, ignore comments/blanks) ----------------
$lock = @{}
foreach ($line in Get-Content $LockFile) {
    $t = $line.Trim()
    if ($t -eq '' -or $t.StartsWith('#')) { continue }
    $kv = $t -split '=', 2
    if ($kv.Count -eq 2) { $lock[$kv[0].Trim()] = $kv[1].Trim() }
}

$version = $lock['MUJOCO_VERSION']
$url     = $lock['MUJOCO_WINDOWS_URL']
$archive = $lock['MUJOCO_WINDOWS_ARCHIVE']
$expected = if ($lock.ContainsKey('MUJOCO_SHA256')) { $lock['MUJOCO_SHA256'] } else { '' }

if ([string]::IsNullOrWhiteSpace($url))     { throw 'MUJOCO_WINDOWS_URL missing in versions.lock' }
if ([string]::IsNullOrWhiteSpace($archive)) { throw 'MUJOCO_WINDOWS_ARCHIVE missing in versions.lock' }

Write-Host "MuJoCo version : $version"
Write-Host "Archive URL    : $url"

if ((Test-Path (Join-Path $VendorDir 'include\mujoco\mujoco.h')) -and -not $Force) {
    Write-Host "vendor/mujoco already populated. Use -Force to re-fetch." -ForegroundColor Yellow
    return
}

$downloadDir = Join-Path $RepoRoot 'vendor\.download'
New-Item -ItemType Directory -Force -Path $downloadDir | Out-Null
$archivePath = Join-Path $downloadDir $archive

if (-not (Test-Path $archivePath) -or $Force) {
    Write-Host "Downloading $archive ..."
    Invoke-WebRequest -Uri $url -OutFile $archivePath
}

# --- Verify SHA256 ----------------------------------------------------------
$actual = (Get-FileHash -Algorithm SHA256 -Path $archivePath).Hash.ToLowerInvariant()
Write-Host "Computed SHA256: $actual"

if ([string]::IsNullOrWhiteSpace($expected)) {
    Write-Warning @"
MUJOCO_SHA256 is empty (unverified) in versions.lock.
Confirm the release authenticity, then set:
    MUJOCO_SHA256=$actual
in versions.lock and re-run this script. Stopping without extracting.
"@
    return
}

if ($actual -ne $expected.ToLowerInvariant()) {
    throw "SHA256 mismatch! expected=$expected actual=$actual. Refusing to extract."
}
Write-Host "SHA256 verified." -ForegroundColor Green

# --- Extract and normalize layout ------------------------------------------
$extractTmp = Join-Path $downloadDir 'extract'
if (Test-Path $extractTmp) { Remove-Item -Recurse -Force $extractTmp }
New-Item -ItemType Directory -Force -Path $extractTmp | Out-Null

Write-Host "Extracting ..."
Expand-Archive -Path $archivePath -DestinationPath $extractTmp -Force

# The archive usually contains a top-level mujoco-<version> directory. Find the
# directory that actually contains include/mujoco/mujoco.h and treat it as root.
$src = Get-ChildItem -Recurse -Path $extractTmp -Filter 'mujoco.h' |
    Where-Object { $_.FullName -match 'include[\\/]mujoco[\\/]mujoco\.h$' } |
    Select-Object -First 1
if (-not $src) { throw "Could not locate include/mujoco/mujoco.h in the extracted archive." }
$mujocoRoot = Split-Path (Split-Path (Split-Path $src.FullName -Parent) -Parent) -Parent

if (Test-Path $VendorDir) { Remove-Item -Recurse -Force $VendorDir }
New-Item -ItemType Directory -Force -Path $VendorDir | Out-Null
Copy-Item -Recurse -Force (Join-Path $mujocoRoot '*') $VendorDir

# Sanity-check the expected files.
$need = @('include\mujoco\mujoco.h', 'lib\mujoco.lib', 'bin\mujoco.dll')
foreach ($n in $need) {
    $p = Join-Path $VendorDir $n
    if (-not (Test-Path $p)) {
        Write-Warning "Expected file not found after extract: $n (archive layout may differ; check vendor/mujoco)"
    }
}

Write-Host "MuJoCo ready at $VendorDir" -ForegroundColor Green
Write-Host "Next: cmake --preset windows-prebuilt-release && cmake --build --preset windows-prebuilt-release"
