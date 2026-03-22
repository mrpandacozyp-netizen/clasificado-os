param()

$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$kernelDir = Join-Path $root "kernel"
$distDir = Join-Path $root "dist"

New-Item -ItemType Directory -Force -Path $distDir | Out-Null

Push-Location $kernelDir
try {
    cargo bootimage --release --target x86_64-clasificado-kernel.json
    $img = Get-ChildItem -Path (Join-Path $kernelDir "target") -Recurse -Filter "bootimage-clasificado_kernel.bin" | Select-Object -First 1
    if (-not $img) {
        throw "Boot image was not produced."
    }
    Copy-Item $img.FullName (Join-Path $distDir "clasificado-os.bin") -Force
}
finally {
    Pop-Location
}

Write-Host "Build complete:"
Write-Host "  $distDir\clasificado-os.bin"
