# Build (and optionally flash) kiln_matrix_controller for the Waveshare ESP32-S3-Matrix.
#
#   .\build.ps1                     compile only
#   .\build.ps1 -Upload -Port COM82 compile and flash
#   add -FromHwCdc for the one flash that moves a board still running the old
#   Hardware-CDC build (v2.1 and earlier) onto this TinyUSB build.
#
# Writes kiln_matrix_controller/build_version.h (gitignored) so the firmware can say
# which commit it was built from: "<short commit> <commit date>[+<uncommitted changes>]".
param(
  [switch]$Upload,
  [string]$Port = "COM82",
  [switch]$FromHwCdc
)
$ErrorActionPreference = "Stop"
$root   = $PSScriptRoot
$sketch = Join-Path $root "kiln_matrix_controller"
$build  = Join-Path $root "build2"
$cli    = "C:\Program Files\Arduino CLI\arduino-cli.exe"
if (-not (Test-Path $cli)) { $cli = "arduino-cli" }

# USB-OTG (TinyUSB) instead of the S3's Hardware CDC/JTAG: with Hardware CDC, opening the
# serial port could restart the board.
$fqbn   = "esp32:esp32:esp32s3:USBMode=default,CDCOnBoot=cdc,UploadMode=cdc"
$upFqbn = if ($FromHwCdc) { "esp32:esp32:esp32s3:USBMode=default,CDCOnBoot=cdc,UploadMode=default" } else { $fqbn }

$hash  = (git -C $root rev-parse --short HEAD).Trim()
$date  = (git -C $root log -1 --format=%cs).Trim()
$dirty = @(git -C $root status --porcelain).Count
$ver   = "$hash $date" + $(if ($dirty -gt 0) { "+$dirty" } else { "" })
Set-Content -Path (Join-Path $sketch "build_version.h") -Encoding ascii -Value @(
  "// Written by build.ps1. Do not edit or commit.",
  "#define BUILD_VERSION `"$ver`""
)
Write-Host "Building $ver"

& $cli compile --fqbn $fqbn --build-path $build $sketch
if ($LASTEXITCODE -ne 0) { throw "compile failed" }

if ($Upload) {
  & $cli upload --fqbn $upFqbn -p $Port --input-dir $build $sketch
  if ($LASTEXITCODE -ne 0) { throw "upload failed" }
  Write-Host "Flashed $ver to $Port"
}
