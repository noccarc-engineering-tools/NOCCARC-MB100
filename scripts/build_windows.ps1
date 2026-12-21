# Build NOCCARC-MB100 for Windows (PyInstaller onedir).
# Run from anywhere:  powershell -ExecutionPolicy Bypass -File scripts/build_windows.ps1

$ErrorActionPreference = "Stop"
$Packaging = Split-Path -Parent $MyInvocation.MyCommand.Path
$Root = Split-Path -Parent $Packaging
if (Test-Path (Join-Path $Root "src\six_step_sim.py")) {
  # EngineeringTool repo: scripts/ beside src/, one requirements.txt
  $Repo = $Root
  $Requirements = @(Join-Path $Repo "requirements.txt")
} else {
  # Lab repo: sim/packaging/, sim/ and tools/st_foc_monitor/
  $Repo = Split-Path -Parent $Root
  $Requirements = @(
    (Join-Path $Root "requirements.txt"),
    (Join-Path $Repo "tools\st_foc_monitor\requirements.txt")
  )
}
# Short local paths avoid WinError 206 under deep OneDrive folders.
$Stage = Join-Path $env:LOCALAPPDATA "NOCCARC\pyi-stage"
$Dist = Join-Path $Stage "dist"
$Work = Join-Path $Stage "build"
$Mirror = Join-Path $Packaging "dist"

Set-Location $Repo
Write-Host "Repo: $Repo"
Write-Host "Stage: $Stage"
Write-Host "Installing build deps..."
python -m pip install -q --upgrade pip
foreach ($req in $Requirements) {
  python -m pip install -q -r $req
}
python -m pip install -q "pyinstaller>=6.0"

if (Test-Path $Stage) { Remove-Item -Recurse -Force $Stage }
New-Item -ItemType Directory -Path $Dist -Force | Out-Null
New-Item -ItemType Directory -Path $Work -Force | Out-Null

Write-Host "Building..."
python -m PyInstaller --noconfirm --clean `
  --distpath $Dist `
  --workpath $Work `
  (Join-Path $Packaging "NOCCARC-MB100.spec")

$App = Join-Path $Dist "NOCCARC-MB100"
$Exe = Join-Path $App "NOCCARC-MB100.exe"
$Internal = Join-Path $App "_internal"
if (-not (Test-Path $Exe)) {
  throw "Build failed: NOCCARC-MB100.exe not found in $App"
}
if (-not (Test-Path $Internal)) {
  throw "Build failed: incomplete COLLECT (no _internal). Check path length / disk."
}

# Remember last successful build for install_windows.ps1
# Do not mirror into the OneDrive repo tree (Win long-path issues with numpy licenses).
Set-Content -Path (Join-Path $Packaging "last_dist.txt") -Value $App -Encoding utf8

Write-Host ""
Write-Host "OK: $App"
Write-Host "Next: powershell -ExecutionPolicy Bypass -File sim/packaging/install_windows.ps1"
