# Build a single clickable installer: NOCCARC-MB100-Setup.exe
# Requires a successful build_windows.ps1 first.
#
# After the build, the new Setup.exe replaces the asset on the GitHub release
# tagged "installer" (one file only, never committed to git history).
# Repo comes from -Repo, else release_repo.txt beside this script,
# else ../config/release_repo.txt (NOCCARC-MB100 repo layout).
# -SkipPublish builds locally without uploading (bench test builds).

param(
  [string]$Repo = "",
  [switch]$SkipPublish
)

$ErrorActionPreference = "Stop"
$Packaging = Split-Path -Parent $MyInvocation.MyCommand.Path
$LastFile = Join-Path $Packaging "last_dist.txt"
if (-not (Test-Path $LastFile)) {
  throw "No last_dist.txt — run build_windows.ps1 first."
}
$App = (Get-Content -Path $LastFile -Raw).Trim()
$Exe = Join-Path $App "NOCCARC-MB100.exe"
if (-not (Test-Path $Exe)) {
  throw "App not found: $Exe — run build_windows.ps1 first."
}

$Stage = Join-Path $env:LOCALAPPDATA "NOCCARC\setup-stage"
$OutDir = Join-Path $Stage "out"
$Work = Join-Path $Stage "work"
$PayloadZip = Join-Path $Stage "app_payload.zip"
$SetupSpecDir = Join-Path $Stage "specdir"

if (Test-Path $Stage) { Remove-Item -Recurse -Force $Stage }
New-Item -ItemType Directory -Path $OutDir, $Work, $SetupSpecDir -Force | Out-Null

Write-Host "Zipping app payload (short path)..."
# Zip from parent so archive root is NOCCARC-MB100/
$Parent = Split-Path -Parent $App
Push-Location $Parent
try {
  if (Test-Path $PayloadZip) { Remove-Item -Force $PayloadZip }
  Compress-Archive -Path (Split-Path -Leaf $App) -DestinationPath $PayloadZip -Force
} finally {
  Pop-Location
}

Copy-Item (Join-Path $Packaging "setup_entry_windows.py") (Join-Path $SetupSpecDir "setup_entry_windows.py")
Copy-Item $PayloadZip (Join-Path $SetupSpecDir "app_payload.zip")

Write-Host "Building Setup.exe (onefile)..."
python -m pip install -q "pyinstaller>=6.0"
python -m PyInstaller --noconfirm --clean --onefile --windowed `
  --name "NOCCARC-MB100-Setup" `
  --distpath $OutDir `
  --workpath $Work `
  --specpath $Work `
  --add-data "$PayloadZip;." `
  (Join-Path $SetupSpecDir "setup_entry_windows.py")

$SetupExe = Join-Path $OutDir "NOCCARC-MB100-Setup.exe"
if (-not (Test-Path $SetupExe)) {
  throw "Setup.exe was not created."
}

# Copy installer next to packaging (small enough; single file)
$Deliver = Join-Path $Packaging "NOCCARC-MB100-Setup.exe"
Copy-Item $SetupExe $Deliver -Force
Set-Content -Path (Join-Path $Packaging "last_setup.txt") -Value $Deliver -Encoding utf8

Write-Host ""
Write-Host "Clickable installer ready:"
Write-Host "  $Deliver"
Write-Host "Double-click NOCCARC-MB100-Setup.exe to install."

# ---------------------------------------------------------------------------
# Publish: replace the single installer asset on the "installer" release.
# A publish problem never deletes the local exe; it prints NOT PUBLISHED.
# ---------------------------------------------------------------------------
$Tag = "installer"
$AssetName = "NOCCARC-MB100-Setup.exe"

function Write-NotPublished([string]$Why) {
  Write-Host ""
  Write-Warning "NOT PUBLISHED: $Why"
  Write-Host "  The team still has the previous installer. Local exe: $Deliver"
}

if ($SkipPublish) {
  Write-Host ""
  Write-Host "Publish skipped (-SkipPublish)."
  return
}

if ($Repo -eq "") {
  $RepoFile = Join-Path $Packaging "release_repo.txt"
  if (-not (Test-Path $RepoFile)) {
    $RepoFile = Join-Path (Split-Path -Parent $Packaging) "config\release_repo.txt"
  }
  if (Test-Path $RepoFile) {
    $Repo = (Get-Content -Path $RepoFile -Raw).Trim()
  }
}
if ($Repo -eq "") {
  Write-NotPublished "no repo set. Put owner/name in sim/packaging/release_repo.txt or pass -Repo."
  return
}
if (-not (Get-Command gh -ErrorAction SilentlyContinue)) {
  Write-NotPublished "GitHub CLI (gh) is not installed."
  return
}

# Native gh writes to stderr; under "Stop" PowerShell 5.1 would throw on it.
$ErrorActionPreference = "Continue"

& gh auth status *> $null
if ($LASTEXITCODE -ne 0) {
  Write-NotPublished "gh is not logged in. Run: gh auth login"
  return
}

$Hash = (Get-FileHash -Path $Deliver -Algorithm SHA256).Hash
$SizeMb = [math]::Round((Get-Item $Deliver).Length / 1MB, 1)
$Ist = [System.TimeZoneInfo]::ConvertTimeBySystemTimeZoneId((Get-Date), "India Standard Time")
$Stamp = $Ist.ToString("dd-MM-yyyy HH:mm") + " IST"
$Commit = (& git -C $Packaging rev-parse --short HEAD 2>$null)
if ($LASTEXITCODE -ne 0 -or -not $Commit) { $Commit = "unknown" }
$Dirty = (& git -C $Packaging status --porcelain 2>$null)
if ($Dirty) { $Commit = "$Commit + local changes" }

$Notes = @"
Latest NOCCARC-MB100 Windows installer (Drive Link + Studio).
Download $AssetName and double-click to install. Each new build replaces this file.

Built: $Stamp
Source commit: $Commit
Size: $SizeMb MB
SHA-256: $Hash
"@
$NotesFile = Join-Path $Stage "release_notes.txt"
Set-Content -Path $NotesFile -Value $Notes -Encoding utf8

Write-Host ""
Write-Host "Publishing to $Repo (release '$Tag')..."
& gh release view $Tag --repo $Repo *> $null
if ($LASTEXITCODE -ne 0) {
  & gh release create $Tag $Deliver --repo $Repo --title "NOCCARC-MB100 Windows Installer" --notes-file $NotesFile --latest
} else {
  & gh release upload $Tag $Deliver --repo $Repo --clobber
  if ($LASTEXITCODE -eq 0) {
    & gh release edit $Tag --repo $Repo --notes-file $NotesFile
  }
}
if ($LASTEXITCODE -ne 0) {
  Write-NotPublished "gh upload failed (exit $LASTEXITCODE). Check repo name and write access for $Repo."
  return
}

Write-Host "Published. Old installer replaced."
Write-Host "  Download: https://github.com/$Repo/releases/download/$Tag/$AssetName"
Write-Host "  SHA-256:  $Hash"
