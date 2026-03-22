use std::process::Command;

fn main() {
    // Build the kernel first
    Command::new("cargo")
        .args(&["build", "--target", "x86_64-unknown-none"])
        .status()
        .expect("Failed to build kernel");

    // Create ISO structure
    Command::new("mkdir")
        .args(&["-p", "iso/boot/grub"])
        .status()
        .expect("Failed to create iso directory");

    // Copy kernel to ISO
    Command::new("cp")
        .args(&[
            "target/x86_64-unknown-none/debug/bootimage-clasificado_os.bin",
            "iso/boot/kernel.bin"
        ])
        .status()
        .expect("Failed to copy kernel");

    // Create GRUB configuration
    Command::new("cat")
        .args(&[
            ">",
            "iso/boot/grub/grub.cfg"
        ])
        .status()
        .expect("Failed to create grub.cfg");

    // Write GRUB config content
    std::fs::write("iso/boot/grub/grub.cfg", 
        "set timeout=0\n\
         set default=0\n\
         \n\
         menuentry 'Clasificado OS' {\n\
             multiboot2 /boot/kernel.bin\n\
             boot\n\
         }"
    ).expect("Failed to write grub.cfg");

    // Create ISO
    Command::new("grub-mkrescue")
        .args(&["-o", "clasificado-os.iso", "iso"])
        .status()
        .expect("Failed to create ISO");

    println!("✅ ISO created successfully: clasificado-os.iso");
}
