# Clasificado OS Builds

This folder now contains two options:

## 0) `os-rust/` (True independent OS path)

If you want a truly independent OS (not Ubuntu-based), start here:

- `os-rust/README.md`
- Custom Rust kernel (`no_std`)
- Bootable image pipeline for emulator development

## 1) `build.ps1` (Tiny custom kernel demo)

The original minimal OS demo that boots via GRUB.

## 2) `build-pro-os.ps1` (Professional Linux desktop ISO)

Builds a customized **Ubuntu-based ISO** with internet support and browser preinstalled.

### What the professional build does

- Starts from official Ubuntu Desktop ISO
- Extracts and customizes root filesystem
- Installs browser (`Chromium` by default)
- Optionally installs Google Chrome
- Rebuilds a bootable desktop ISO

### Run (PowerShell as Administrator)

```powershell
.\build-pro-os.ps1
```

Optional with Google Chrome:

```powershell
.\build-pro-os.ps1 -UseGoogleChrome
```

Output:

`output\clasificado-pro-os.iso`

### Important

- First run may install WSL Ubuntu and require reboot/setup.
- The script handles most steps automatically after prerequisites are ready.
