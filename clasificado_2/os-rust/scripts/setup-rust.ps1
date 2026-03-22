param()

$ErrorActionPreference = "Stop"

Write-Host "Checking rustup..."
if (-not (Get-Command rustup -ErrorAction SilentlyContinue)) {
    throw "rustup is not installed. Install it from https://rustup.rs and rerun this script."
}

rustup toolchain install nightly
rustup default nightly
rustup component add rust-src llvm-tools-preview --toolchain nightly

Write-Host "Installing cargo bootimage..."
cargo install bootimage

Write-Host "Done. Rust kernel toolchain is ready."
