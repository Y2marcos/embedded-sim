/* Watchdog: kick a few times, then hang; the IWDG cold-resets the board.
 * After the reset, SRAM must be cleared and IWDG_SR must report it. */
#include "board.h"

#define MAGIC (*(volatile uint32_t *)0x20010000u) /* outside .data/.bss */

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; }

static void delay(uint32_t ticks) {
    uint64_t end = mtime() + ticks;
    while (mtime() < end) {}
}

int main(void) {
    if (IWDG_SR & 1u) {
        puts_("WDG RESET\n");
        puts_(MAGIC == 0 ? "SRAM CLEARED\n" : "SRAM KEPT\n");
        IWDG_SR = 1u;
        uart_flush();
        return 0;
    }
    MAGIC = 0xDEADBEEFu;
    puts_("BOOT\n");
    IWDG_KR = 0x5555u;
    IWDG_PR = 0u;      /* 4 cycles per count */
    IWDG_RLR = 999u;   /* 1000 counts: 4000-cycle timeout */
    IWDG_KR = 0xCCCCu;
    for (int i = 0; i < 3; i++) {
        delay(2000);
        puts_("kick\n");
        IWDG_KR = 0xAAAAu;
    }
    puts_("hang\n");
    uart_flush();
    for (;;) wfi();    /* interrupts disabled: only the watchdog can end this */
}
