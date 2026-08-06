<#
.SYNOPSIS
    Fetch the pinned MyoSuite model tree into vendor/myosuite (deterministic).

.DESCRIPTION
    MyoSuite is a *source of models only* — never a runtime dependency. This
    script vendors an exact, reproducible checkout so the model progression
    (myoElbow / myoHand / myoArmNoHandMuscles / myoArm) packages identically on
    any machine, without a mutable global pip install.

    Reads MYOSUITE_* variables from versions.lock and:
      1. clones MyoSuite at MYOSUITE_COMMIT into vendor/myosuite (blob-filtered),
      2. initializes ONLY the myo_sim (SimHive) submodule at
         MYOSUITE_SIMHIVE_COMMIT — the only submodule the packager needs,
      3. verifies both HEADs match the pinned commits and refuses otherwise.

    The task-object submodules (MPL_sim, YCB_sim, object_sim, furniture_sim) are
    deliberately NOT initialized: the neutral anatomical entries do not reference
    them, and they are large. This installs nothing system-wide.

    After it runs, set MYOSUITE_ROOT to the printed path (or pass --source-root
    to the packager):
        $env:MYOSUITE_ROOT = "<repo>\vendor\myosuite"

.EXAMPLE
    pwsh tools/bootstrap/fetch_myosuite.ps1
    pwsh tools/bootstrap/fetch_myosuite.ps1 -Force   # re-clone from scratch
#>
[CmdletBinding()]
param(
    [switch]$Force
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

# Repo root is two levels up from tools/bootstrap/. Single ChildPath so this
# works on both Windows PowerShell 5.1 and PowerShell 7+.
$RepoRoot  = Resolve-Path (Join-Path $PSScriptRoot '..\..')
$LockFile  = Join-Path $RepoRoot 'versions.lock'
$VendorDir = Join-Path $RepoRoot 'vendor\myosuite'

if (-not (Test-Path $LockFile)) { throw "versions.lock not found at $LockFile" }

# --- Parse versions.lock (KEY=VALUE, ignore comments/blanks) ----------------
$lock = @{}
foreach ($line in Get-Content $LockFile) {
    $t = $line.Trim()
    if ($t -eq '' -or $t.StartsWith('#')) { continue }
    $kv = $t -split '=', 2
    if ($kv.Count -eq 2) { $lock[$kv[0].Trim()] = $kv[1].Trim() }
}

$repo        = $lock['MYOSUITE_REPO']
$commit      = $lock['MYOSUITE_COMMIT']
$simhivePath = 'myosuite/simhive/myo_sim'
$simhiveWant = $lock['MYOSUITE_SIMHIVE_COMMIT']

foreach ($pair in @(@('MYOSUITE_REPO',$repo), @('MYOSUITE_COMMIT',$commit),
                    @('MYOSUITE_SIMHIVE_COMMIT',$simhiveWant))) {
    if ([string]::IsNullOrWhiteSpace($pair[1]) -or $pair[1] -eq 'PIN_ME') {
        throw "$($pair[0]) is not pinned in versions.lock (got '$($pair[1])')."
    }
}

Write-Host "MyoSuite repo   : $repo"
Write-Host "MyoSuite commit : $commit"
Write-Host "myo_sim commit  : $simhiveWant"

if ((Test-Path (Join-Path $VendorDir '.git')) -and -not $Force) {
    $have = (git -C $VendorDir rev-parse HEAD).Trim()
    if ($have -ne $commit) {
        Write-Warning "vendor/myosuite is at $have, want $commit. Use -Force to re-fetch."
    } else {
        Write-Host "vendor/myosuite already at the pinned commit. Use -Force to re-fetch." -ForegroundColor Yellow
    }
} else {
    if (Test-Path $VendorDir) { Remove-Item -Recurse -Force $VendorDir }
    Write-Host "Cloning MyoSuite (blob-filtered) ..."
    git clone --filter=blob:limit=20m $repo $VendorDir
    git -C $VendorDir checkout --detach $commit
}

# --- Initialize ONLY the myo_sim submodule at its pinned commit -------------
Write-Host "Initializing submodule $simhivePath ..."
git -C $VendorDir submodule update --init --recursive $simhivePath

# --- Verify pinned HEADs ----------------------------------------------------
$topHead = (git -C $VendorDir rev-parse HEAD).Trim()
if ($topHead -ne $commit) {
    throw "MyoSuite HEAD $topHead != pinned $commit"
}
$simDir  = Join-Path $VendorDir ($simhivePath -replace '/', '\')
$simHead = (git -C $simDir rev-parse HEAD).Trim()
if ($simHead -ne $simhiveWant) {
    throw "myo_sim HEAD $simHead != pinned $simhiveWant"
}

Write-Host "MyoSuite pinned checkout verified." -ForegroundColor Green
Write-Host "Set MYOSUITE_ROOT to: $VendorDir"
Write-Host '  $env:MYOSUITE_ROOT = "' -NoNewline; Write-Host "$VendorDir`""
Write-Host "Then package, e.g.:"
Write-Host "  python tools/model_packager/package_model.py --model myoElbow --source-root `$env:MYOSUITE_ROOT --output models/packaged/myoElbow --emit-mjb --force"
