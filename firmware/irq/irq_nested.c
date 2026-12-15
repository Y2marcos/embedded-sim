/* Nested interrupts: a timer interrupt handler re-enables interrupts and is
 * preempted by a UART RX external interrupt (via the PLIC). A second UART
 * byte later arrives while main sleeps in wfi. Prints the event log. */
#include "board.h"

static volatile char log_[32];
static volatile uint32_t log_n, depth, max_depth, rx_count;

static void log_ev(char e) { if (log_n < sizeof log_) log_[log_n++] = e; }

void trap_handler(uint32_t mcause, uint32_t mepc) {
    (void)mepc;
    if (++depth > max_depth) max_depth = depth;
    if (mcause == MCAUSE_MTI) {
        log_ev('T');
        set_mtimecmp(~0ull);                 /* one-shot */
        uint32_t before = rx_count;
        csr_set(mstatus, MSTATUS_MIE);       /* allow preemption */
        for (uint32_t i = 0; i < 1000000u && rx_count == before; i++) {}
        csr_clear(mstatus, MSTATUS_MIE);
        log_ev('t');
    } else if (mcause == MCAUSE_MEI) {
        uint32_t id = PLIC_CLAIM;
        if (id == UART0_IRQ) {
            uint32_t d;
            while (!((d = UART0_DATA) & 0x80000000u)) { log_ev((char)d); rx_count++; }
        }
        PLIC_CLAIM = id;
        log_ev('E');
    } else {
        log_ev('?');
    }
    depth--;
}

int main(void) {
    PLIC_PRIORITY(UART0_IRQ) = 1;
    PLIC_ENABLE = 1u << UART0_IRQ;
    UART0_CTRL = UART_TXEN | UART_RXEN | UART_RXIE;
    set_mtimecmp(mtime() + 3000);
    csr_write(mie, MIE_MTIE | MIE_MEIE);
    csr_set(mstatus, MSTATUS_MIE);
    while (rx_count < 2) wfi();
    csr_clear(mstatus, MSTATUS_MIE);

    for (uint32_t i = 0; i < log_n; i++) putc_(log_[i]);
    puts_("\ndepth="); put_u32(max_depth); putc_('\n');
    uart_flush();
    return 0;
}
