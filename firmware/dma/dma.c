/* DMA: memory-to-memory copy, memory-to-UART with flow control, and a bus
 * error, each completing with an interrupt through the PLIC. */
#include "board.h"

static uint32_t src[64], dst[64];
static const char msg[] = "DMA TX OK\n";
static volatile uint32_t done;

void trap_handler(uint32_t mcause, uint32_t mepc) {
    (void)mepc;
    if (mcause != MCAUSE_MEI) return;
    uint32_t id = PLIC_CLAIM;
    if (id == DMA_IRQ) {
        uint32_t st = DMA_IRQ_STATUS;
        for (uint32_t c = 0; c < 4; c++)
            if (st & (1u << c)) {
                if (DMA_STATUS(c) & DMA_ERROR) done |= 0x100u << c;
                DMA_STATUS(c) = DMA_DONE | DMA_ERROR;
            }
        done |= st;
    }
    PLIC_CLAIM = id;
}

int main(void) {
    for (uint32_t i = 0; i < 64; i++) src[i] = i * 0x01010101u;
    PLIC_PRIORITY(DMA_IRQ) = 2;
    PLIC_ENABLE = 1u << DMA_IRQ;
    csr_write(mie, MIE_MEIE);
    csr_set(mstatus, MSTATUS_MIE);

    /* ch0: memory -> memory, 64 words */
    DMA_SRC(0) = (uint32_t)(uintptr_t)src;
    DMA_DST(0) = (uint32_t)(uintptr_t)dst;
    DMA_COUNT(0) = 64;
    DMA_CTRL(0) = DMA_EN | DMA_IE | DMA_WORD | DMA_SRC_INC | DMA_DST_INC | DMA_PACE(1);

    /* ch1: memory -> UART0 DATA, paced by TX_FULL == 0 */
    DMA_SRC(1) = (uint32_t)(uintptr_t)msg;
    DMA_DST(1) = 0x40000000u;
    DMA_COUNT(1) = sizeof msg - 1;
    DMA_REQ_ADDR(1) = 0x40000004u;
    DMA_REQ_MASK(1) = UART_TX_FULL;
    DMA_REQ_MATCH(1) = 0;
    DMA_CTRL(1) = DMA_EN | DMA_IE | DMA_BYTE | DMA_SRC_INC | DMA_REQ_EN | DMA_PACE(4);

    while ((done & 3u) != 3u) wfi();
    uart_flush();

    int ok = 1;
    for (uint32_t i = 0; i < 64; i++) ok &= dst[i] == src[i];
    puts_(ok ? "MEMCPY OK\n" : "MEMCPY BAD\n");

    /* ch2: source in unmapped space -> ERROR */
    DMA_SRC(2) = 0x10000000u;
    DMA_DST(2) = (uint32_t)(uintptr_t)dst;
    DMA_COUNT(2) = 1;
    DMA_CTRL(2) = DMA_EN | DMA_IE | DMA_WORD;
    while (!(done & 4u)) wfi();
    puts_((done & 0x400u) ? "ERR OK\n" : "ERR MISSING\n");
    uart_flush();
    return 0;
}
