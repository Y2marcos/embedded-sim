/*
 * Starter firmware for the embsim reference board.
 *
 * Blinks the LED on GPIO pin 0 from the CLINT timer interrupt, counts
 * button presses on GPIO pin 1 (rising edge, through the PLIC), and prints
 * over UART0. After 10 blinks it returns from main, which halts the board.
 *
 *   make && embsim run blinky.elf --gpio 1=1@3000000 --gpio 1=0@3100000
 */
#include "board.h"

#define GPIO_DIR     REG(0x40003000u)
#define GPIO_OUT     REG(0x40003004u)
#define GPIO_RISE_IE REG(0x40003014u)
#define GPIO_STATUS  REG(0x4000301Cu)
#define GPIO_IRQ     4u

#define LED    (1u << 0)
#define BUTTON (1u << 1)

/* The CLINT timer runs at the board clock: 10 MHz, so 100 ms = 1,000,000. */
#define PERIOD 1000000u

static volatile uint32_t blinks;
static volatile uint32_t presses;

void trap_handler(uint32_t mcause, uint32_t mepc)
{
    (void)mepc;
    if (mcause == MCAUSE_MTI) {
        GPIO_OUT ^= LED;
        blinks++;
        set_mtimecmp(mtime() + PERIOD);
    } else if (mcause == MCAUSE_MEI) {
        uint32_t id = PLIC_CLAIM;
        if (id == GPIO_IRQ) {
            GPIO_STATUS = BUTTON; /* write 1 to clear the edge flag */
            presses++;
        }
        PLIC_CLAIM = id; /* complete */
    }
}

int main(void)
{
    UART0_CTRL = UART_TXEN;
    puts_("template: hello from embsim\n");

    GPIO_DIR = LED;
    GPIO_RISE_IE = BUTTON;
    PLIC_PRIORITY(GPIO_IRQ) = 1;
    PLIC_ENABLE = 1u << GPIO_IRQ;
    PLIC_THRESHOLD = 0;

    set_mtimecmp(mtime() + PERIOD);
    csr_set(mie, MIE_MTIE | MIE_MEIE);
    csr_set(mstatus, MSTATUS_MIE);

    while (blinks < 10) {
        wfi(); /* the simulator fast-forwards to the next interrupt */
    }
    csr_clear(mstatus, MSTATUS_MIE);

    puts_("template: 10 blinks, ");
    put_u32(presses);
    puts_(" button press(es), mtime=");
    put_u32((uint32_t)mtime());
    putc_('\n');
    uart_flush();
    return 0; /* crt0 halts the board: wfi with interrupts off */
}
