/* OTA demo application. Built twice: v1 (slot A) carries the v2 image and
 * installs it into slot B; v2 (slot B) just reports that it runs. */
#include "board.h"
#include "image.h"

#ifndef VERSION
#error "build with -DVERSION=1 or -DVERSION=2"
#endif

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; for (;;) {} }

#if VERSION == 1
extern const uint8_t update_image[], update_image_end[];
__asm__(".section .rodata.update, \"a\"\n.balign 4\n.globl update_image\nupdate_image:\n"
        ".incbin \"" UPDATE_IMG "\"\n.globl update_image_end\nupdate_image_end:\n.previous\n");

static void install(uint32_t slot) {
    const image_header_t *src = (const image_header_t *)update_image;
    uint32_t total = HEADER_SIZE + src->size;
    flash_unlock();
    for (uint32_t off = 0; off < total; off += 0x1000u) flash_erase_sector(slot + off);
    /* Payload first, then the header, magic word last. */
    const uint32_t *w = (const uint32_t *)update_image;
    for (uint32_t off = HEADER_SIZE; off < total; off += 4u) flash_program_word(slot + off, w[off / 4u]);
    for (uint32_t off = 4u; off < sizeof(image_header_t); off += 4u) flash_program_word(slot + off, w[off / 4u]);
    flash_program_word(slot, src->magic);
    flash_lock();
}
#endif

int main(void) {
    UART0_CTRL = UART_TXEN;
    puts_("app v"); put_u32(VERSION); puts_(" running\n");
#if VERSION == 1
    if (!image_valid(SLOT_B) || ((const volatile image_header_t *)SLOT_B)->version < 2u) {
        puts_("app v1: installing v2 into slot B ("); put_u32((uint32_t)(update_image_end - update_image)); puts_(" bytes)\n");
        install(SLOT_B);
        puts_("app v1: update written, rebooting\n");
        uart_flush();
        software_reset();
    }
#else
    puts_("app v2: update complete\n");
#endif
    uart_flush();
    return 0;
}
