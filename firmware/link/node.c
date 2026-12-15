/* Two-board UART link demo. Build with -DPING or -DPONG.
 *
 * PING sends "ping N\n" and waits for "pong N\n", ROUNDS times, then sends
 * "bye\n". PONG answers every "ping N" line with "pong N" and stops after
 * "bye". Both sleep in wfi between bytes, woken by the UART RX interrupt
 * through the PLIC (with mstatus.MIE clear, so no trap is taken: wfi
 * resumes and the byte is read by polling). */
#include "board.h"

#define ROUNDS 5u

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; for (;;) {} }

static char getc_(void) {
    for (;;) {
        uint32_t d = UART0_DATA;
        if (!(d & 0x80000000u)) return (char)d;
        __asm__ volatile("wfi");
        uint32_t id = PLIC_CLAIM; /* acknowledge the RX interrupt */
        if (id) PLIC_CLAIM = id;
    }
}

static uint32_t getline_(char *buf, uint32_t cap) {
    uint32_t n = 0;
    for (;;) {
        char c = getc_();
        if (c == '\n') break;
        if (n + 1 < cap) buf[n++] = c;
    }
    buf[n] = 0;
    return n;
}

static int starts(const char *s, const char *p) { while (*p) if (*s++ != *p++) return 0; return 1; }
static uint32_t num(const char *s) { uint32_t v = 0; while (*s >= '0' && *s <= '9') v = v * 10 + (uint32_t)(*s++ - '0'); return v; }

static volatile uint32_t result; /* inspected by the tests */

int main(void) {
    PLIC_PRIORITY(UART0_IRQ) = 1;
    PLIC_ENABLE = 1u << UART0_IRQ;
    UART0_CTRL = UART_TXEN | UART_RXEN | UART_RXIE;
    csr_set(mie, MIE_MEIE);
    char line[32];
#if defined(PING)
    uint32_t ok = 0;
    for (uint32_t i = 1; i <= ROUNDS; i++) {
        puts_("ping "); put_u32(i); putc_('\n');
        getline_(line, sizeof line);
        if (starts(line, "pong ") && num(line + 5) == i) ok++;
    }
    puts_("bye\n");
    result = ok;
#elif defined(PONG)
    uint32_t n = 0;
    for (;;) {
        getline_(line, sizeof line);
        if (starts(line, "bye")) break;
        if (starts(line, "ping ")) {
            puts_("pong "); put_u32(num(line + 5)); putc_('\n');
            n++;
        }
    }
    result = n;
#else
#error "build with -DPING or -DPONG"
#endif
    uart_flush();
    return 0;
}
