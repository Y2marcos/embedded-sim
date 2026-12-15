/* PLIC arbitration end to end: UART0 RX (source 1) and DMA done (source 2)
 * pending at the same time. Prints the claim order for several priority
 * and threshold settings, and which source traps first with interrupts on.
 * The test harness schedules UART RX bytes at cycle 0. */
#include "board.h"

#define PLIC_PENDING REG(0x0C001000u)

static volatile uint32_t trapped_first;
static uint32_t src_buf[4] = {1, 2, 3, 4}, dst_buf[4];

void trap_handler(uint32_t mcause, uint32_t mepc) {
    (void)mepc;
    if (mcause == MCAUSE_MEI) {
        uint32_t id = PLIC_CLAIM;
        if (!trapped_first) trapped_first = id;
        PLIC_CLAIM = id;
        csr_clear(mie, MIE_MEIE); /* sources stay pending at the device */
    }
}

static void both_pending(void) {
    DMA_STATUS(0) = DMA_DONE | DMA_ERROR;
    DMA_SRC(0) = (uint32_t)(uintptr_t)src_buf;
    DMA_DST(0) = (uint32_t)(uintptr_t)dst_buf;
    DMA_COUNT(0) = 4;
    DMA_CTRL(0) = DMA_EN | DMA_IE | DMA_WORD | DMA_SRC_INC | DMA_DST_INC;
    while ((PLIC_PENDING & 6u) != 6u) {}
}

static void show(const char *label) {
    puts_(label);
    for (int k = 0; k < 3; k++) {
        uint32_t id = PLIC_CLAIM;
        if (!id) break;
        putc_(' '); put_u32(id);
        /* Complete only after the device line is cleared, or it re-pends. */
        if (id == DMA_IRQ) { DMA_STATUS(0) = DMA_DONE; }
        if (id == UART0_IRQ) { UART0_CTRL = UART_TXEN | UART_RXEN; }
        PLIC_CLAIM = id;
    }
    putc_('\n');
    UART0_CTRL = UART_TXEN | UART_RXEN | UART_RXIE;
}

int main(void) {
    UART0_CTRL = UART_TXEN | UART_RXEN | UART_RXIE;
    PLIC_ENABLE = (1u << UART0_IRQ) | (1u << DMA_IRQ);

    PLIC_PRIORITY(UART0_IRQ) = 1; PLIC_PRIORITY(DMA_IRQ) = 3;
    both_pending(); show("dma>uart:");
    PLIC_PRIORITY(UART0_IRQ) = 5; PLIC_PRIORITY(DMA_IRQ) = 2;
    both_pending(); show("uart>dma:");
    PLIC_PRIORITY(UART0_IRQ) = 4; PLIC_PRIORITY(DMA_IRQ) = 4;
    both_pending(); show("tie:");
    PLIC_THRESHOLD = 4; PLIC_PRIORITY(DMA_IRQ) = 5;
    both_pending(); show("threshold4:");
    PLIC_THRESHOLD = 0;

    /* With interrupts enabled, the higher-priority source traps first. */
    PLIC_PRIORITY(UART0_IRQ) = 2; PLIC_PRIORITY(DMA_IRQ) = 6;
    both_pending();
    csr_set(mie, MIE_MEIE);
    csr_set(mstatus, MSTATUS_MIE);
    while (!trapped_first) {}
    csr_clear(mstatus, MSTATUS_MIE);
    puts_("first trap: "); put_u32(trapped_first); putc_('\n');
    uart_flush();
    return 0;
}
