#!/bin/bash
# This would normally use grub-mkrescue, but since we don't have it on Windows,
# we'll create a simple bootable image structure
echo "Creating bootable image structure..."
"# Create a simple bootable floppy image instead
dd if=/dev/zero of=clasificado.img bs=1M count=1 2>/dev/null
# Format with FAT12
mkfs.fat -F 12 clasificado.img 2>/dev/null
# Copy files
mcopy -i clasificado.img kernel.bin ::/
# Create boot sector (simplified)
