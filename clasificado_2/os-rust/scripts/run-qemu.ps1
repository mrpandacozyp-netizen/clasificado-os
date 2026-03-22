param()

$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$image = Join-Path $root "dist\clasificado-os.bin"

if (-not (Test-Path $image)) {
    throw "Image not found at $image. Run .\scripts\build-image.ps1 first."
}

if (-not (Get-Command qemu-system-x86_64 -ErrorAction SilentlyContinue)) {
    throw "qemu-system-x86_64 not found in PATH. Install QEMU and rerun."
}

qemu-system-x86_64 -drive format=raw,file="$image"
