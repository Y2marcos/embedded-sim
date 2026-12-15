/* OTA bootloader: boots the newest valid image of slot A / slot B, so a
 * power cut at any point of an update falls back to the old image. */
#include "board.h"
#include "image.h"

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; for (;;) {} }

static void put_slot(uint32_t slot) { puts_(slot == SLOT_A ? "A" : "B"); }

int main(void) {
    UART0_CTRL = UART_TXEN;
    uint32_t cause = SYSCTL_RSTCAUSE;
    puts_("boot: reset cause");
    if (cause & RST_POR) puts_(" power-on");
    if (cause & RST_BOR) puts_(" brownout");
    if (cause & RST_SW) puts_(" software");
    if (cause & RST_WDG) puts_(" watchdog");
    putc_('\n');

    uint32_t best = 0, best_ver = 0;
    const uint32_t slots[2] = {SLOT_A, SLOT_B};
    for (int i = 0; i < 2; i++) {
        const volatile image_header_t *h = (const volatile image_header_t *)slots[i];
        int ok = image_valid(slots[i]);
        puts_("boot: slot "); put_slot(slots[i]);
        if (ok) { puts_(" v"); put_u32(h->version); puts_(" valid\n"); }
        else if (h->magic == 0xFFFFFFFFu) puts_(" empty\n");
        else puts_(" invalid\n");
        if (ok && h->version > best_ver) { best = slots[i]; best_ver = h->version; }
    }
    if (!best) {
        puts_("boot: no valid image\n");
        uart_flush();
        return 0;
    }
    puts_("boot: starting slot "); put_slot(best); puts_(" v"); put_u32(best_ver); putc_('\n');
    uart_flush();
    void (*entry)(void) = (void (*)(void))((const volatile image_header_t *)best)->entry;
    __asm__ volatile("csrw mie, zero; csrci mstatus, 8");
    entry();
    return 0;
}
