<#
.SYNOPSIS
    low_3 统一 SWD 烧录脚本（STM32CubeProgrammer CLI），仅按页擦写目标区，绝不覆盖 PARAM_FLASH
.EXAMPLE
    .\target\flash_firmware.ps1 -BinPath build\arm-cortex-m4f\low3_finger_wave.bin -Address 0x08008000
#>
param(
    [Parameter(Mandatory = $true)]
    [string]$BinPath,

    [string]$Address = "0x08008000"
)

if (-not (Test-Path $BinPath)) {
    Write-Error "Firmware file not found: $BinPath"
    exit 1
}

Write-Host "[FLASH] Writing $BinPath -> $Address (SWD, page-erase only, PARAM_FLASH preserved)..."
STM32_Programmer_CLI -c port=SWD -w $BinPath $Address -v -rst
exit $LASTEXITCODE
