param([switch]$IncludeFirmware, [switch]$PrepareOnly)

$ErrorActionPreference = 'Stop'
$build = Join-Path (Split-Path -Parent $PSScriptRoot) 'Appli/build'
$elf = Join-Path $build 'yasa26_code_n6_Appli.elf'
$image = Join-Path $build 'model-xspi2.hex'
$programmer = (Get-Command STM32_Programmer_CLI.exe -CommandType Application).Source
$loader = Join-Path (Split-Path -Parent $programmer) 'ExternalLoader/MX25UM51245G_STM32N6570-NUCLEO.stldr'
if (-not (Test-Path -LiteralPath $loader -PathType Leaf)) {
    throw "NUCLEO-N657X0-Q external loader missing: $loader"
}

# Intel HEX carries the section's linked Flash address.
arm-none-eabi-objcopy --only-section=.AI_XSPI2 -O ihex $elf $image
if ($LASTEXITCODE -ne 0) { throw 'Could not extract .AI_XSPI2 from the application.' }
if (-not (Select-String -LiteralPath $image -Pattern '^:(?!00)[0-9A-Fa-f]{6}00' -Quiet)) {
    throw 'The application contains no .AI_XSPI2 model data.'
}

function New-BootImage($binary, $outputFile, $limit) {
    # STM32 Signing Tool marks generated images as read-only.
    if (Test-Path -LiteralPath $outputFile -PathType Leaf) {
        Remove-Item -LiteralPath $outputFile -Force
    }
    & STM32_SigningTool_CLI.exe -bin $binary -nk -of 0x80000000 -t fsbl -o $outputFile -hv 2.3 -align
    if ($LASTEXITCODE -ne 0) { throw "Header generation failed for $binary" }
    $size = (Get-Item -LiteralPath $outputFile).Length
    if ($size -lt ((Get-Item -LiteralPath $binary).Length + 0x400) -or $size -gt $limit) {
        throw "Invalid boot image size for $outputFile ($size bytes)"
    }
}

function Write-FlashImage($file, $address) {
    $writeArgs = @('-w', $file)
    if ($address) { $writeArgs += $address }
    & $programmer -c port=SWD mode=HOTPLUG ap=1 -el $loader @writeArgs -v
    if ($LASTEXITCODE -ne 0) { throw "Programming or verification failed for $file" }
}

if ($IncludeFirmware) {
    $fsblBuild = Join-Path (Split-Path -Parent $PSScriptRoot) 'FSBL/build'
    if (-not (Select-String -LiteralPath "$fsblBuild/CMakeCache.txt" -Pattern '^FSBL_PRELOADED_APPLI:BOOL=OFF$' -Quiet)) {
        throw 'Flash boot requires FSBL_PRELOADED_APPLI=OFF in FSBL/build.'
    }
    $fsbl = Join-Path $fsblBuild 'fsbl-trusted.bin'
    $app = Join-Path $build 'app-trusted.bin'
    arm-none-eabi-objcopy -O binary "$fsblBuild/yasa26_code_n6_FSBL.elf" "$fsblBuild/fsbl.bin"
    if ($LASTEXITCODE -ne 0) { throw 'Could not extract FSBL.' }
    arm-none-eabi-objcopy -O binary --remove-section=.AI_XSPI2 $elf "$build/app.bin"
    if ($LASTEXITCODE -ne 0) { throw 'Could not extract application.' }
    # FSBL SRAM region and EXTMEM_LRUN_SOURCE_SIZE include the 1 KiB header.
    New-BootImage "$fsblBuild/fsbl.bin" $fsbl 0x40000
    New-BootImage "$build/app.bin" $app 0x80000
}

if ($PrepareOnly) { return }
Write-FlashImage $image
if ($IncludeFirmware) {
    Write-FlashImage $app '0x70100000'
    Write-FlashImage $fsbl '0x70000000'
}
