/* Fuzzing target: a small sensor node with three planted bugs, one per
 * kind of input the fuzzer drives. Used by `embsim fuzz` tests and docs.
 *
 * 1. Accelerometer: the tilt histogram index is not range-checked, so a
 *    large X reading overwrites the report callback that follows it.
 * 2. UART: packets are `len, payload...`; the payload is copied into a
 *    16-byte buffer without a length check, overwriting the packet handler.
 * 3. Power loss: the flash config record is written magic first, with no
 *    checksum. A brownout between the two words leaves a valid magic and a
 *    garbage period, and the next boot panics.
 */
#include "board.h"

#define SPI_CTRL   REG(0x40005000u)
#define SPI_STATUS REG(0x40005004u)
#define SPI_DATA   REG(0x40005008u)
#define SPI_CS     REG(0x4000500Cu)

#define CFG_ADDR  0x0807F000u
#define CFG_MAGIC 0xC0F16A11u

struct cfg { uint32_t magic; uint32_t period; };

/* The callbacks are volatile so the compiler reloads them after the
 * out-of-bounds writes (which it could otherwise assume never happen). */
static struct { uint16_t bins[16]; void (*volatile on_report)(void); } hist;
static struct { uint8_t buf[16]; void (*volatile on_packet)(uint32_t); } rx;
static uint32_t packets;

void trap_handler(uint32_t mcause, uint32_t mepc) {
    (void)mepc;
    puts_("TRAP "); put_u32(mcause); putc_('\n');
    uart_flush();
    for (;;) wfi();
}

static uint8_t spi_xfer(uint8_t b) {
    SPI_DATA = b;
    while (!(SPI_STATUS & 2u)) {}
    return (uint8_t)SPI_DATA;
}

static int16_t accel_x(void) {
    SPI_CS = 1;
    spi_xfer(0x80u | 0x28u);
    uint8_t lo = spi_xfer(0), hi = spi_xfer(0);
    SPI_CS = 0;
    return (int16_t)(lo | hi << 8);
}

static void report(void) {
    uint32_t total = 0;
    for (int i = 0; i < 16; i++) total += hist.bins[i];
    puts_("samples "); put_u32(total); putc_('\n');
}

static void handle_packet(uint32_t len) {
    packets++;
    puts_("packet "); put_u32(len); putc_('\n');
}

static uint32_t load_period(void) {
    const volatile struct cfg *c = (const volatile struct cfg *)CFG_ADDR;
    if (c->magic != CFG_MAGIC) {
        flash_unlock();
        flash_erase_sector(CFG_ADDR);
        flash_program_word(CFG_ADDR, CFG_MAGIC);      /* BUG 3: magic first */
        flash_program_word(CFG_ADDR + 4, 2000);
        flash_lock();
        puts_("config written\n");
    }
    uint32_t p = c->period;
    if (p == 0 || p > 100000) {
        puts_("PANIC: bad period\n");
        uart_flush();
        for (;;) wfi();
    }
    return p;
}

static uint32_t len, want;

static void poll_uart(void) {
    while (UART0_STATUS & UART_RX_AVAIL) {
        uint8_t b = (uint8_t)UART0_DATA;
        if (want == 0) { want = b; len = 0; continue; }
        ((volatile uint8_t *)&rx)[len++] = b;       /* BUG 2: no length check */
        if (len == want) { rx.on_packet(len); want = 0; }
    }
}

int main(void) {
    UART0_CTRL = UART_TXEN | UART_RXEN;
    SPI_CTRL = 1;
    SPI_CS = 1; spi_xfer(0x20); spi_xfer(1); SPI_CS = 0;
    uint32_t period = load_period();
    hist.on_report = report;
    rx.on_packet = handle_packet;
    puts_("node up\n");
    uint32_t n = 0, next = CLINT_MTIME_LO + period;
    for (;;) {
        while ((int32_t)(CLINT_MTIME_LO - next) < 0) poll_uart();
        next += period;
        int16_t x = accel_x();
        hist.bins[(x + 2048) >> 8]++;                  /* BUG 1: no range check */
        if (++n % 8 == 0) hist.on_report();
    }
}
