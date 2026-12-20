param(
    [ValidateSet('Build', 'FlashGimbal', 'FlashChassis')]
    [string]$Action = 'Build',
    [switch]$CheckOnly
)
$ErrorActionPreference = 'Stop'
$python = 'D:\Anaconda3\python.exe'
$builder = Join-Path $PSScriptRoot 'codex-build-verification\build_firmware.py'
if ($Action -eq 'Build') {
    if ($CheckOnly) { throw '-CheckOnly applies to FlashGimbal/FlashChassis.' }
    & $python $builder
    if ($LASTEXITCODE -ne 0) { throw 'Build failed. Flash selection was not updated.' }
    return
}
$role = if ($Action -eq 'FlashGimbal') { 'gimbal' } else { 'chassis' }
& $python $builder --check $role
if ($LASTEXITCODE -ne 0) { throw 'Firmware validation failed. Run -Action Build first.' }
$manifest = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'build\current.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$hex = Join-Path $PSScriptRoot $manifest.boards.$role.flash_hex
if ($CheckOnly) {
    Write-Host "Check passed for $role. No SWD connection or hardware action."
    return
}
Write-Host "Flashing $role. Connect SWD to the correct board, keep VT03 at C and support the linkage."
Push-Location -LiteralPath (Split-Path -Parent $hex)
try {
    $filename = Split-Path -Leaf $hex
    & 'C:\msys64\mingw64\bin\openocd.exe' -s 'C:/msys64/mingw64/share/openocd/scripts' -f interface/cmsis-dap.cfg -c 'adapter serial 507874001040' -c 'transport select swd' -f target/stm32f4x.cfg -c 'adapter speed 50' -c "program $filename verify reset exit"
    if ($LASTEXITCODE -ne 0) { throw 'Flash/verify failed.' }
} finally { Pop-Location }
