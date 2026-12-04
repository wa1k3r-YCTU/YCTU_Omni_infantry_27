param(
    [ValidateSet('Build', 'FlashGimbal', 'FlashChassis')]
    [string]$Action = 'Build'
)
$ErrorActionPreference = 'Stop'
$verificationRoot = Join-Path $PSScriptRoot 'codex-build-verification'
if ($Action -eq 'Build') {
    & 'D:\Anaconda3\python.exe' (Join-Path $verificationRoot 'build_lift_hold_v25.py')
    if ($LASTEXITCODE -ne 0) { throw 'Build failed. Do not flash stale firmware.' }
    return
}
$pointerPath = Join-Path $verificationRoot 'lift-hold-v25-current.json'
if (-not (Test-Path -LiteralPath $pointerPath)) { throw 'Run -Action Build first to create local firmware.' }
$record = Get-Content -LiteralPath $pointerPath -Raw -Encoding UTF8 | ConvertFrom-Json
$expectedBuildParent = [IO.Path]::GetFullPath($verificationRoot).TrimEnd('\', '/')
$actualBuildParent = [IO.Path]::GetFullPath((Split-Path -Parent $record.root)).TrimEnd('\', '/')
if ($expectedBuildParent -ne $actualBuildParent) { throw 'Build record points to another checkout. Run -Action Build here.' }
$firmwareRoot = Join-Path $record.root 'firmware'
$role = if ($Action -eq 'FlashGimbal') { 'gimbal' } else { 'chassis' }
$name = "$role-lift-hold-v25.hex"
$hashes = Get-Content -LiteralPath (Join-Path $firmwareRoot 'sha256.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$actual = (Get-FileHash -LiteralPath (Join-Path $firmwareRoot $name) -Algorithm SHA256).Hash
if ($actual -ne $hashes.$name) { throw 'Firmware SHA256 mismatch.' }
$sources = Get-Content -LiteralPath (Join-Path $firmwareRoot 'source-sha256.json') -Raw -Encoding UTF8 | ConvertFrom-Json
foreach ($entry in $sources.PSObject.Properties) {
    if (-not $entry.Name.StartsWith("$role/")) { continue }
    $relative = $entry.Name.Substring($role.Length + 1)
    $projectName = "2026_Steer-Omni_infantry_$role"
    $source = Join-Path (Join-Path (Join-Path $PSScriptRoot $projectName) $projectName) $relative
    if ((Get-FileHash -LiteralPath $source -Algorithm SHA256).Hash -ne $entry.Value) {
        throw "Source changed: $relative. Run this script with -Action Build first."
    }
}
Write-Host "Flashing $role. Confirm SWD is connected to that board. V25 gimbal requires a V24-compatible chassis."
Write-Host 'Keep VT03 at C and support the linkage during reset. N/S enables recovery automatically.'
Push-Location -LiteralPath $firmwareRoot
try {
    & 'C:\msys64\mingw64\bin\openocd.exe' -s 'C:/msys64/mingw64/share/openocd/scripts' -f interface/cmsis-dap.cfg -c 'adapter serial 507874000624' -c 'transport select swd' -f target/stm32f4x.cfg -c 'adapter speed 50' -c "program $name verify reset exit"
    if ($LASTEXITCODE -ne 0) { throw 'Flash/verify failed.' }
} finally { Pop-Location }
