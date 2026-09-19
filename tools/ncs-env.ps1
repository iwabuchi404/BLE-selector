# NCS v3.4.0 toolchain environment setup for PowerShell
# Source this script: . .\ncs-env.ps1

$script:NCS_VERSION = "v3.4.0"
$script:NCS_ROOT = "C:\ncs\$script:NCS_VERSION"
$script:TC_ROOT = "C:\ncs\toolchains\dcbdc366a1"

# PATH (prepend toolchain bins)
$tcPaths = @(
    "$script:TC_ROOT",
    "$script:TC_ROOT\mingw64\bin",
    "$script:TC_ROOT\bin",
    "$script:TC_ROOT\opt\bin",
    "$script:TC_ROOT\opt\bin\Scripts",
    "$script:TC_ROOT\opt\nanopb\generator-bin",
    "$script:TC_ROOT\nrfutil\bin",
    "$script:TC_ROOT\opt\zephyr-sdk\gnu\arm-zephyr-eabi\bin",
    "$script:TC_ROOT\opt\zephyr-sdk\gnu\riscv64-zephyr-elf\bin"
)
$env:PATH = ($tcPaths -join ";") + ";" + $env:PATH

# PYTHONPATH
$env:PYTHONPATH = "$script:TC_ROOT\opt\bin;$script:TC_ROOT\opt\bin\Lib;$script:TC_ROOT\opt\bin\Lib\site-packages"
# Keep the NCS interpreter from mixing its runtime with a user-installed
# Python (which can load an ABI-incompatible _ctypes.pyd on Windows).
$env:PYTHONHOME = "$script:TC_ROOT\opt\bin"

# NRFUTIL_HOME
$env:NRFUTIL_HOME = "$script:TC_ROOT\nrfutil\home"

# Zephyr toolchain
$env:ZEPHYR_TOOLCHAIN_VARIANT = "zephyr/gnu"
$env:ZEPHYR_SDK_INSTALL_DIR = "$script:TC_ROOT\opt\zephyr-sdk"
$env:ZEPHYR_BASE = "$script:NCS_ROOT\zephyr"

# West workspace
$env:ZEPHYR_NCS_DIR = $script:NCS_ROOT

Write-Host "NCS env loaded: $script:NCS_VERSION"
Write-Host "  NCS_ROOT    = $script:NCS_ROOT"
Write-Host "  TC_ROOT     = $script:TC_ROOT"
Write-Host "  ZEPHYR_BASE = $env:ZEPHYR_BASE"
