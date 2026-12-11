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

& $programmer -c port=SWD mode=HOTPLUG ap=1 -el $loader -w $image -v
if ($LASTEXITCODE -ne 0) { throw 'External Flash programming or verification failed.' }
