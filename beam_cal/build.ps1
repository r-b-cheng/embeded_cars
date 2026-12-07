#requires -Version 7.0
param(
    [string]$ToolchainBin,
    [string]$TivaWare = 'C:\ti\TivaWare_C_Series-2.2.0.295'
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true

function Resolve-ArmTool([string]$Name) {
    if ($ToolchainBin) {
        return (Get-Item -LiteralPath (Join-Path $ToolchainBin "$Name.exe")).FullName
    }
    return (Get-Command -Name "$Name.exe" -CommandType Application | Select-Object -First 1).Source
}

$cc = Resolve-ArmTool 'arm-none-eabi-gcc'
$objcopy = Resolve-ArmTool 'arm-none-eabi-objcopy'
$size = Resolve-ArmTool 'arm-none-eabi-size'

Push-Location -LiteralPath $PSScriptRoot
try {
    New-Item -ItemType Directory -Path build -Force | Out-Null
    $sources = @(
        'firmware/main.c',
        '../wheel_drive/wheel.c',
        '../wheel_drive/board_tm4c123g.c',
        '../library/src/clib_port.c',
        '../library/src/clib_motor.c',
        '../library/src/clib_ultrasonic.c',
        '../servo_sg90/startup.S'
    )
    $flags = @(
        '-std=c11', '-Wall', '-Wextra', '-Werror', '-Os', '-g',
        '-ffunction-sections', '-fdata-sections',
        '-mcpu=cortex-m4', '-mthumb', '-mfloat-abi=hard', '-mfpu=fpv4-sp-d16',
        '-DPART_TM4C123GH6PM', '-DTARGET_IS_TM4C123_RB1',
        '-I', $TivaWare,
        '-I', '../library/include',
        '-I', '../wheel_drive',
        '-I', 'firmware',
        '-nostartfiles', '--specs=nano.specs', '--specs=nosys.specs',
        '-Wl,--gc-sections,-z,noexecstack,--fatal-warnings',
        '-Wl,-Map=build/beam_cal.map',
        '-T', '../servo_sg90/tm4c123gh6pm.ld'
    )
    $link = @(
        '-L', (Join-Path $TivaWare 'driverlib/gcc'),
        '-ldriver', '-lm',
        '-o', 'build/beam_cal.elf'
    )
    & $cc @flags @sources @link
    & $objcopy -O binary 'build/beam_cal.elf' 'build/beam_cal.bin'
    & $size 'build/beam_cal.elf'
    Get-Item -LiteralPath 'build/beam_cal.bin' | Select-Object FullName, Length
} finally {
    Pop-Location
}
