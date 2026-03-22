# Clasificado Independent OS (Rust Kernel Path)

This is the foundation for a truly independent operating system project using a custom Rust kernel (`no_std`, no Linux base).

## Current milestone

- Bare-metal Rust kernel crate
- Bootable disk image pipeline via `bootimage`
- IDT + PIC keyboard interrupt handling
- PIT timer interrupt and tick counter
- Round-robin scheduler skeleton (task slots)
- Kernel heap allocator (bump allocator)
- Simple physical frame allocator from boot memory map
- Virtual memory manager scaffold (map/unmap page API)
- Hardware-backed page table map/unmap + TLB flush
- User/kernel address-space separation manager
- Per-process CR3 root cloning and context-switch command path
- Syscall ABI scaffold with dispatcher and counters
- User-task runtime scaffold (task table + scheduler hooks)
- User-mode entry context preparation scaffold (ring3 frame model)
- GDT/TSS user/kernel descriptor foundation loaded at boot
- Ring3 `iretq` transition trampoline (guarded experimental path)
- User trap/return tracking scaffold in syscall interrupt path
- Mapped user stub code/stack page for ring3 trap cycle tests
- One-shot user trap cycle handlers (`#UD`, `#GP`, page fault) for controlled telemetry
- Command shell with built-in app commands (text-mode)
- Windows PowerShell scripts for setup/build/run

## Prerequisites (Windows)

- Rustup + Cargo
- QEMU (`qemu-system-x86_64`)

## 1) Setup toolchain

```powershell
.\scripts\setup-rust.ps1
```

## 2) Build kernel image

```powershell
.\scripts\build-image.ps1
```

Output:

`dist\clasificado-os.bin`

## 3) Run in emulator

```powershell
.\scripts\run-qemu.ps1
```

## Running in VirtualBox

`bootimage` outputs a raw boot image:

`dist\clasificado-os.bin`

In VirtualBox, create a VM (Other/Unknown 64-bit) and attach this raw image as a disk.
If needed, convert it with `VBoxManage` first:

```powershell
VBoxManage convertfromraw .\dist\clasificado-os.bin .\dist\clasificado-os.vdi --format VDI
```

Then attach `clasificado-os.vdi` as the VM hard disk and boot.

## Architecture roadmap

1. Boot + framebuffer UI (done)
2. Memory manager (frame allocator + heap)
3. IDT + hardware interrupts (done)
4. PIT timer + scheduler skeleton (done)
5. Context switch to per-process page tables (done)
6. Process model + syscall ABI + user-mode entry (in progress, one-shot trap cycle foundation implemented)
7. Virtual filesystem + disk driver
8. Network stack (ARP/IPv4/TCP/DNS)
9. Window manager + app runtime
10. Browser engine strategy (initial minimal HTML renderer, then JS/runtime growth)

This is independent from Ubuntu/Linux userland. It is your own kernel codebase.
