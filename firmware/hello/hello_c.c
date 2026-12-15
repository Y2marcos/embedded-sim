/* Compiled RV32IMC firmware: exercises compressed code, mul/div, .data/.bss. */
#include <stdint.h>

#define UART0_DATA   (*(volatile uint32_t *)0x40000000u)
#define UART0_STATUS (*(volatile uint32_t *)0x40000004u)
#define TX_FULL 1u
#define TX_IDLE 2u

static const char banner[] = "HELLO\n";
static volatile uint32_t counter = 3; /* .data (copied from flash by crt0) */
static uint32_t fib[32];       /* .bss  */

static void putc_(char c) {
    while (UART0_STATUS & TX_FULL) {}
    UART0_DATA = (uint8_t)c;
}

static void puts_(const char *s) { while (*s) putc_(*s++); }

static void put_u32(uint32_t v) {
    char buf[11];
    int i = 0;
    do { buf[i++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (i) putc_(buf[--i]);
}

int main(void) {
    puts_(banner);
    fib[0] = 0; fib[1] = 1;
    for (int i = 2; i < 32; i++) fib[i] = fib[i - 1] + fib[i - 2];
    puts_("fib(30)=");   put_u32(fib[30]);              putc_('\n');
    puts_("mul=");       put_u32(counter * 123456789u); putc_('\n');
    puts_("div=");       put_u32(0xFFFFFFFFu / 7u);     putc_('\n');
    while (!(UART0_STATUS & TX_IDLE)) {}
    return 0;
}
