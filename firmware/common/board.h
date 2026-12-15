/* Reference board registers and tiny helpers for the test firmware. */
#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>

#define REG(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

/* UART0 */
#define UART0_DATA    REG(0x40000000u)
#define UART0_STATUS  REG(0x40000004u)
#define UART0_CTRL    REG(0x40000008u)
#define UART_TX_FULL  (1u << 0)
#define UART_TX_IDLE  (1u << 1)
#define UART_RX_AVAIL (1u << 2)
#define UART_TXEN 1u
#define UART_RXEN 2u
#define UART_RXIE 8u
#define UART0_IRQ 1u

/* CLINT */
#define CLINT_MSIP        REG(0x02000000u)
#define CLINT_MTIMECMP_LO REG(0x02004000u)
#define CLINT_MTIMECMP_HI REG(0x02004004u)
#define CLINT_MTIME_LO    REG(0x0200BFF8u)
#define CLINT_MTIME_HI    REG(0x0200BFFCu)

/* PLIC */
#define PLIC_PRIORITY(n) REG(0x0C000000u + 4u * (n))
#define PLIC_ENABLE      REG(0x0C002000u)
#define PLIC_THRESHOLD   REG(0x0C200000u)
#define PLIC_CLAIM       REG(0x0C200004u)

/* DMA */
#define DMA_BASE 0x40001000u
#define DMA_SRC(c)       REG(DMA_BASE + 0x20u * (c) + 0x00u)
#define DMA_DST(c)       REG(DMA_BASE + 0x20u * (c) + 0x04u)
#define DMA_COUNT(c)     REG(DMA_BASE + 0x20u * (c) + 0x08u)
#define DMA_CTRL(c)      REG(DMA_BASE + 0x20u * (c) + 0x0Cu)
#define DMA_STATUS(c)    REG(DMA_BASE + 0x20u * (c) + 0x10u)
#define DMA_REQ_ADDR(c)  REG(DMA_BASE + 0x20u * (c) + 0x14u)
#define DMA_REQ_MASK(c)  REG(DMA_BASE + 0x20u * (c) + 0x18u)
#define DMA_REQ_MATCH(c) REG(DMA_BASE + 0x20u * (c) + 0x1Cu)
#define DMA_IRQ_STATUS   REG(DMA_BASE + 0x100u)
#define DMA_EN      (1u << 0)
#define DMA_IE      (1u << 1)
#define DMA_BYTE    (0u << 2)
#define DMA_WORD    (2u << 2)
#define DMA_SRC_INC (1u << 4)
#define DMA_DST_INC (1u << 5)
#define DMA_REQ_EN  (1u << 6)
#define DMA_PACE(n) ((uint32_t)(n) << 8)
#define DMA_DONE  2u
#define DMA_ERROR 4u
#define DMA_IRQ 2u

/* IWDG */
#define IWDG_KR  REG(0x40002000u)
#define IWDG_PR  REG(0x40002004u)
#define IWDG_RLR REG(0x40002008u)
#define IWDG_SR  REG(0x4000200Cu)
#define IWDG_CNT REG(0x40002010u)

/* Flash controller */
#define FLASH_KEYR REG(0x08080000u)
#define FLASH_SR   REG(0x08080004u)
#define FLASH_CR   REG(0x08080008u)
#define FLASH_AR   REG(0x0808000Cu)
#define FLASH_BSY  1u
#define FLASH_EOP  2u
#define FLASH_PG   (1u << 0)
#define FLASH_SER  (1u << 1)
#define FLASH_STRT (1u << 6)
#define FLASH_LOCK (1u << 7)

static inline void flash_unlock(void) { FLASH_KEYR = 0x45670123u; FLASH_KEYR = 0xCDEF89ABu; }
static inline void flash_lock(void) { FLASH_CR = FLASH_LOCK; }
/* Code executing from flash stalls while the array is busy, so this loop
 * normally runs once; it is still required when running from SRAM. */
static inline void flash_wait(void) { while (FLASH_SR & FLASH_BSY) {} FLASH_SR = FLASH_EOP; }
static inline void flash_erase_sector(uint32_t addr) {
    FLASH_CR = FLASH_SER;
    FLASH_AR = addr;
    FLASH_CR = FLASH_SER | FLASH_STRT;
    flash_wait();
}
static inline void flash_program_word(uint32_t addr, uint32_t value) {
    FLASH_CR = FLASH_PG;
    REG(addr) = value;
    flash_wait();
}

/* System control */
#define SYSCTL_RSTCAUSE REG(0x40004000u)
#define SYSCTL_SWRST    REG(0x40004004u)
#define RST_POR 1u
#define RST_WDG 2u
#define RST_BOR 4u
#define RST_SW  8u
#define RST_EXT 16u
__attribute__((noreturn)) static inline void software_reset(void) { SYSCTL_SWRST = 0x5FA00001u; for (;;) {} }

/* CSRs */
#define MSTATUS_MIE (1u << 3)
#define MIE_MSIE (1u << 3)
#define MIE_MTIE (1u << 7)
#define MIE_MEIE (1u << 11)
#define MCAUSE_MSI 0x80000003u
#define MCAUSE_MTI 0x80000007u
#define MCAUSE_MEI 0x8000000Bu
#define csr_set(csr, v)   __asm__ volatile("csrs " #csr ", %0" ::"r"(v) : "memory")
#define csr_clear(csr, v) __asm__ volatile("csrc " #csr ", %0" ::"r"(v) : "memory")
#define csr_write(csr, v) __asm__ volatile("csrw " #csr ", %0" ::"r"(v) : "memory")
static inline void wfi(void) { __asm__ volatile("wfi" ::: "memory"); }

static inline uint64_t mtime(void) {
    uint32_t hi, lo;
    do { hi = CLINT_MTIME_HI; lo = CLINT_MTIME_LO; } while (hi != CLINT_MTIME_HI);
    return ((uint64_t)hi << 32) | lo;
}

static inline void set_mtimecmp(uint64_t t) {
    CLINT_MTIMECMP_LO = 0xFFFFFFFFu; /* no spurious match while updating */
    CLINT_MTIMECMP_HI = (uint32_t)(t >> 32);
    CLINT_MTIMECMP_LO = (uint32_t)t;
}

static inline void putc_(char c) {
    while (UART0_STATUS & UART_TX_FULL) {}
    UART0_DATA = (uint8_t)c;
}
static inline void puts_(const char *s) { while (*s) putc_(*s++); }
static inline void put_u32(uint32_t v) {
    char buf[11];
    int i = 0;
    do { buf[i++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (i) putc_(buf[--i]);
}
static inline void uart_flush(void) { while (!(UART0_STATUS & UART_TX_IDLE)) {} }

/* Called from crt0's trap entry with interrupts disabled; may re-enable
 * them (mstatus.MIE) to allow nesting: mepc/mstatus are saved on the stack. */
void trap_handler(uint32_t mcause, uint32_t mepc);

#endif
