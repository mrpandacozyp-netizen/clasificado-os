param(
    [switch]$NoDockerCache
)

$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$dist = Join-Path $root "dist"
$build = Join-Path $root "build"

New-Item -ItemType Directory -Force -Path $dist | Out-Null
New-Item -ItemType Directory -Force -Path $build | Out-Null

if (-not (Get-Command docker -ErrorAction SilentlyContinue)) {
    throw "Docker is required. Install Docker Desktop and try again."
}

$dockerArgs = @(
    "run", "--rm",
    "-v", "${root}:/work",
    "-w", "/work",
    "ubuntu:24.04",
    "bash", "-lc",
    @'
set -e
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends nasm grub-pc-bin xorriso mtools
mkdir -p build dist
nasm -f elf32 src/kernel.asm -o build/kernel.o
ld -m elf_i386 -Ttext 0x100000 -nostdlib --nmagic -o build/kernel.elf build/kernel.o
cp build/kernel.elf iso/boot/kernel.elf
grub-mkrescue -o dist/clasificado-os.iso iso
echo "ISO created at dist/clasificado-os.iso"
'@
)

if ($NoDockerCache) {
    Write-Host "Running build without cache-friendly optimizations."
}

& docker @dockerArgs

Write-Host ""
Write-Host "Done. Output:"
Write-Host "  $dist\clasificado-os.iso"
