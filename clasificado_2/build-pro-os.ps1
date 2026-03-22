param(
    [string]$UbuntuVersion = "24.04.2",
    [string]$IsoLabel = "CLASIFICADO_PRO_OS",
    [string]$OutputIsoName = "clasificado-pro-os.iso",
    [switch]$UseGoogleChrome
)

$ErrorActionPreference = "Stop"

function Require-Admin {
    $currentIdentity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $principal = New-Object Security.Principal.WindowsPrincipal($currentIdentity)
    if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) {
        throw "Run PowerShell as Administrator and execute this script again."
    }
}

function Ensure-WSL {
    Write-Host "Checking WSL..."
    $wslStatus = & wsl --status 2>&1 | Out-String
    if ($LASTEXITCODE -ne 0) {
        throw "WSL is not available. Enable it first, then rerun."
    }

    $list = & wsl -l -q 2>&1 | Out-String
    if ($list -notmatch "Ubuntu") {
        Write-Host "Installing Ubuntu in WSL..."
        & wsl --install -d Ubuntu
        throw "Ubuntu WSL installation started. Reboot if prompted, open Ubuntu once to finish setup, then rerun this script."
    }
}

Require-Admin
Ensure-WSL

$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$linuxRoot = "/mnt/" + $root.Substring(0,1).ToLower() + $root.Substring(2).Replace('\','/')

$ubuntuIso = "ubuntu-$UbuntuVersion-desktop-amd64.iso"
$ubuntuIsoUrl = "https://releases.ubuntu.com/24.04/$ubuntuIso"

$wslScript = @"
set -euo pipefail
cd '$linuxRoot'
mkdir -p work output downloads

if [ ! -f "downloads/$ubuntuIso" ]; then
  echo "Downloading Ubuntu ISO..."
  wget -O "downloads/$ubuntuIso" "$ubuntuIsoUrl"
fi

sudo apt-get update
sudo apt-get install -y xorriso squashfs-tools wget rsync cpio grub-pc-bin

rm -rf work/extract work/edit
mkdir -p work/extract work/edit

xorriso -osirrox on -indev "downloads/$ubuntuIso" -extract / work/extract

sudo mount -o loop "work/extract/casper/filesystem.squashfs" /mnt
sudo rsync -a /mnt/ work/edit/
sudo umount /mnt

sudo mount --bind /dev work/edit/dev
sudo mount --bind /run work/edit/run
sudo chroot work/edit bash -c "
set -e
apt-get update
apt-get install -y chromium-browser
if [ '$($UseGoogleChrome.IsPresent)' = 'True' ]; then
  apt-get install -y wget gnupg
  wget -q -O - https://dl.google.com/linux/linux_signing_key.pub | apt-key add -
  echo 'deb [arch=amd64] http://dl.google.com/linux/chrome/deb/ stable main' > /etc/apt/sources.list.d/google-chrome.list
  apt-get update
  apt-get install -y google-chrome-stable
fi
apt-get clean
rm -rf /tmp/* /var/tmp/*
"
sudo umount work/edit/dev || true
sudo umount work/edit/run || true

sudo mksquashfs work/edit work/extract/casper/filesystem.squashfs -noappend -comp xz

cd work/extract
sudo rm -f md5sum.txt
find . -type f -print0 | sudo xargs -0 md5sum | sudo tee md5sum.txt >/dev/null

xorriso -as mkisofs \
  -r -V "$IsoLabel" \
  -o "$linuxRoot/output/$OutputIsoName" \
  -J -l \
  -b boot/grub/i386-pc/eltorito.img \
  -c boot.catalog \
  -no-emul-boot -boot-load-size 4 -boot-info-table \
  .

echo "DONE: $linuxRoot/output/$OutputIsoName"
"@

Write-Host "Running ISO customization in WSL..."
& wsl -d Ubuntu -- bash -lc $wslScript

Write-Host ""
Write-Host "Finished. Output ISO:"
Write-Host "  $root\output\$OutputIsoName"
