# Install NOCCARC-MB100 for the current user and create Desktop + Start Menu shortcuts.
# Prerequisites: run build_windows.ps1 first (or point -DistDir at an existing build).

param(
  [string]$DistDir = ""
)

$ErrorActionPreference = "Stop"
$Packaging = Split-Path -Parent $MyInvocation.MyCommand.Path
if (-not $DistDir) {
  $Last = Join-Path $Packaging "last_dist.txt"
  if (Test-Path $Last) {
    $DistDir = (Get-Content -Path $Last -Raw).Trim()
  }
}
if (-not $DistDir -or -not (Test-Path $DistDir)) {
  $DistDir = Join-Path $env:LOCALAPPDATA "NOCCARC\pyi-stage\dist\NOCCARC-MB100"
}
if (-not (Test-Path $DistDir)) {
  $DistDir = Join-Path $Packaging "dist\NOCCARC-MB100"
}
$Exe = Join-Path $DistDir "NOCCARC-MB100.exe"
if (-not (Test-Path $Exe)) {
  throw "Built app not found: $Exe`nRun build_windows.ps1 first."
}

$InstallRoot = Join-Path $env:LOCALAPPDATA "NOCCARC\NOCCARC-MB100"
Write-Host "Installing to $InstallRoot ..."
if (Test-Path $InstallRoot) {
  Remove-Item -Recurse -Force $InstallRoot
}
New-Item -ItemType Directory -Path $InstallRoot -Force | Out-Null
Copy-Item -Path (Join-Path $DistDir "*") -Destination $InstallRoot -Recurse -Force

$Target = Join-Path $InstallRoot "NOCCARC-MB100.exe"
$Wsh = New-Object -ComObject WScript.Shell

function New-AppShortcut([string]$Path) {
  $sc = $Wsh.CreateShortcut($Path)
  $sc.TargetPath = $Target
  $sc.WorkingDirectory = $InstallRoot
  $sc.WindowStyle = 1
  $sc.Description = "NOCCARC-MB100 Drive Link + Studio"
  $iconPng = Join-Path $InstallRoot "assets\noccarc_logo.png"
  if (Test-Path $iconPng) {
    # .lnk prefers .ico; exe icon still works as fallback
    $sc.IconLocation = "$Target,0"
  } else {
    $sc.IconLocation = "$Target,0"
  }
  $sc.Save()
}

$Desktop = [Environment]::GetFolderPath("Desktop")
$DesktopLnk = Join-Path $Desktop "NOCCARC-MB100.lnk"
New-AppShortcut $DesktopLnk
Write-Host "Desktop shortcut: $DesktopLnk"

$StartMenu = Join-Path ([Environment]::GetFolderPath("StartMenu")) "Programs\NOCCARC"
New-Item -ItemType Directory -Path $StartMenu -Force | Out-Null
$StartLnk = Join-Path $StartMenu "NOCCARC-MB100.lnk"
New-AppShortcut $StartLnk
Write-Host "Start Menu shortcut: $StartLnk"

Write-Host ""
Write-Host "Install complete. Launch from Desktop: NOCCARC-MB100"
