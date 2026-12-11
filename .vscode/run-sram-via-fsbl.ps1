$ErrorActionPreference = 'Stop'
$workspace = Split-Path -Parent $PSScriptRoot
$appElf = Join-Path $workspace 'Appli/build/yasa26_code_n6_Appli.elf'
$fsblElf = Join-Path $workspace 'FSBL/build/SramDev/yasa26_code_n6_FSBL.elf'
$appImage = [IO.Path]::ChangeExtension($appElf, 'sram.bin')
$fsblImage = [IO.Path]::ChangeExtension($fsblElf, 'bin')

# The model is programmed separately. Only the load image in internal SRAM belongs here.
arm-none-eabi-objcopy -O binary --remove-section=.AI_XSPI2 $appElf $appImage
if ($LASTEXITCODE -ne 0) { throw 'Could not extract the SRAM application.' }
arm-none-eabi-objcopy -O binary $fsblElf $fsblImage
if ($LASTEXITCODE -ne 0) { throw 'Could not extract the development FSBL.' }

# The first two words of each LRUN image are its initial MSP and Thumb reset vector.
function Read-SramVectors($image, $base, $ramStart, $ramEnd) {
    $bytes = [IO.File]::ReadAllBytes($image)
    if ($bytes.Length -lt 8 -or ($base + $bytes.Length) -gt $ramStart) {
        throw "Image does not fit its SRAM code region: $image"
    }
    $msp = [BitConverter]::ToUInt32($bytes, 0)
    $pc = [BitConverter]::ToUInt32($bytes, 4)
    if ($msp -le $ramStart -or $msp -gt $ramEnd -or ($msp % 8) -ne 0 -or
        ($pc % 2) -ne 1 -or $pc -lt $base -or $pc -ge ($base + $bytes.Length)) {
        throw "Unexpected vector table in $image"
    }
    return @{ MSP = $msp; PC = $pc }
}

$appBase = 0x34000400
$fsblBase = 0x34180400
$null = Read-SramVectors $appImage $appBase 0x34080000 0x34100000
$vectors = Read-SramVectors $fsblImage $fsblBase 0x341C0000 0x34200000
$connect = @('-c', 'port=SWD', 'mode=HOTPLUG', 'ap=1')
# Start from the development Boot ROM with reset CPU state, even when rerunning from FreeRTOS.
STM32_Programmer_CLI @connect -hardRst
if ($LASTEXITCODE -ne 0) { throw 'Hardware reset failed. Check BOOT1 and reconnect in development boot mode.' }

# Keep one SWD session from halt through launch so neither image can run while it is being replaced.
STM32_Programmer_CLI @connect -halt `
    -w $appImage ('0x{0:X8}' -f $appBase) -v `
    -w $fsblImage ('0x{0:X8}' -f $fsblBase) -v `
    -coreReg ('MSP=0x{0:X8}' -f $vectors.MSP) ('PC=0x{0:X8}' -f $vectors.PC) -run
if ($LASTEXITCODE -ne 0) { throw 'SRAM download, verification or FSBL launch failed.' }
