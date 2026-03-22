; Clasificado OS - tiny Multiboot kernel with simple "apps"
; Boots via GRUB and shows an app launcher menu.

[BITS 32]

%define VGA_BASE 0xB8000
%define DEFAULT_ATTR 0x0A

section .multiboot
align 4
    dd 0x1BADB002
    dd 0x00000003
    dd -(0x1BADB002 + 0x00000003)

section .text
global _start

_start:
    call clear_screen
    call show_menu

main_loop:
    call wait_key
    cmp al, 0x02            ; '1'
    je app_about
    cmp al, 0x03            ; '2'
    je app_calculator
    cmp al, 0x04            ; '3'
    je app_color_demo
    cmp al, 0x05            ; '4'
    je app_reboot
    jmp main_loop

app_about:
    call clear_screen
    mov esi, txt_about_title
    call print_string
    mov esi, txt_about_body
    call print_string
    mov esi, txt_back_hint
    call print_string
    call wait_escape
    call clear_screen
    call show_menu
    jmp main_loop

app_calculator:
    call clear_screen
    mov esi, txt_calc_title
    call print_string
    mov esi, txt_calc_body
    call print_string
    mov esi, txt_back_hint
    call print_string
    call wait_escape
    call clear_screen
    call show_menu
    jmp main_loop

app_color_demo:
    call clear_screen
    mov esi, txt_color_title
    call print_string
    call print_color_row
    mov esi, txt_back_hint
    call print_string
    call wait_escape
    call clear_screen
    call show_menu
    jmp main_loop

app_reboot:
    call clear_screen
    mov esi, txt_reboot
    call print_string
    mov al, 0xFE
    out 0x64, al
    cli
.hang:
    hlt
    jmp .hang

show_menu:
    mov esi, txt_title
    call print_string
    mov esi, txt_menu_1
    call print_string
    mov esi, txt_menu_2
    call print_string
    mov esi, txt_menu_3
    call print_string
    mov esi, txt_menu_4
    call print_string
    mov esi, txt_menu_hint
    call print_string
    ret

clear_screen:
    push eax
    push ecx
    push edi
    mov edi, VGA_BASE
    mov ax, 0x0720          ; space + gray attribute
    mov ecx, 80 * 25
.clear_loop:
    mov word [edi], ax
    add edi, 2
    loop .clear_loop
    mov dword [cursor_pos], 0
    pop edi
    pop ecx
    pop eax
    ret

print_string:
    push eax
    push esi
.next_char:
    lodsb
    test al, al
    jz .done
    call putc
    jmp .next_char
.done:
    pop esi
    pop eax
    ret

putc:
    push ebx
    push edi
    cmp al, 10              ; newline
    je .newline
    mov ebx, [cursor_pos]
    mov edi, VGA_BASE
    lea edi, [edi + ebx*2]
    mov [edi], al
    mov byte [edi + 1], DEFAULT_ATTR
    inc dword [cursor_pos]
    jmp .done
.newline:
    mov ebx, [cursor_pos]
    mov edx, 0
    mov eax, ebx
    mov ecx, 80
    div ecx                 ; eax=row, edx=col
    inc eax                 ; next row
    imul eax, eax, 80
    mov [cursor_pos], eax
.done:
    pop edi
    pop ebx
    ret

print_color_row:
    push eax
    push ecx
    push edi
    mov edi, VGA_BASE
    add edi, 80 * 2 * 6     ; draw around row 6
    mov ecx, 16
    xor eax, eax
.colors:
    mov byte [edi], '#'
    mov byte [edi + 1], al
    add edi, 2
    inc al
    loop .colors
    pop edi
    pop ecx
    pop eax
    ret

wait_key:
.poll:
    in al, 0x64
    test al, 1
    jz .poll
    in al, 0x60
    ret

wait_escape:
.wait:
    call wait_key
    cmp al, 0x01            ; ESC scancode
    jne .wait
    ret

section .rodata
txt_title      db "Clasificado OS Launcher", 10, 10, 0
txt_menu_1     db "[1] About", 10, 0
txt_menu_2     db "[2] Calculator", 10, 0
txt_menu_3     db "[3] Color Demo", 10, 0
txt_menu_4     db "[4] Reboot", 10, 10, 0
txt_menu_hint  db "Press number keys to open an app.", 10, 0

txt_about_title db "About App", 10, 10, 0
txt_about_body  db "This is a tiny custom OS made for you.", 10, "It boots from ISO and runs built-in apps.", 10, 10, 0

txt_calc_title db "Calculator App", 10, 10, 0
txt_calc_body  db "Demo operation:", 10, "  2 + 2 = 4", 10, "Next step could be typed math parsing.", 10, 10, 0

txt_color_title db "Color Demo App", 10, 10, 0
txt_reboot      db "Rebooting...", 10, 0
txt_back_hint   db "Press ESC to return to launcher.", 10, 0

section .bss
cursor_pos resd 1
