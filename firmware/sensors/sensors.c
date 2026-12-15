/* GPIO, SPI and I2C demo: blink an LED, read an SPI accelerometer and an
 * I2C temperature sensor, round-trip bytes through an I2C EEPROM, probe a
 * missing I2C address, then sleep until a button press (GPIO edge IRQ via
 * the PLIC) and report it. */
#include "board.h"

#define GPIO_DIR      REG(0x40003000u)
#define GPIO_IN       REG(0x40003008u)
#define GPIO_SET      REG(0x4000300Cu)
#define GPIO_CLR      REG(0x40003010u)
#define GPIO_RISE_IE  REG(0x40003014u)
#define GPIO_STATUS   REG(0x4000301Cu)
#define GPIO_IRQ 4u
#define LED (1u << 0)
#define BUTTON (1u << 1)

#define SPI_CTRL   REG(0x40005000u)
#define SPI_STATUS REG(0x40005004u)
#define SPI_DATA   REG(0x40005008u)
#define SPI_CS     REG(0x4000500Cu)

#define I2C_CTRL   REG(0x40006000u)
#define I2C_STATUS REG(0x40006004u)
#define I2C_ADDR   REG(0x40006008u)
#define I2C_DATA   REG(0x4000600Cu)
#define I2C_CMD    REG(0x40006010u)
#define I2C_DONE 2u
#define I2C_NACK 4u

static volatile uint32_t pressed;

void trap_handler(uint32_t mcause, uint32_t mepc) {
    (void)mepc;
    if (mcause == MCAUSE_MEI) {
        uint32_t id = PLIC_CLAIM;
        if (id == GPIO_IRQ) { GPIO_STATUS = BUTTON; pressed++; }
        PLIC_CLAIM = id;
    }
}

static uint8_t spi_xfer(uint8_t b) {
    SPI_DATA = b;
    while (!(SPI_STATUS & 2u)) {}
    return (uint8_t)SPI_DATA;
}

static void accel_read(uint8_t reg, uint8_t *buf, int n) {
    SPI_CS = 1;
    spi_xfer(0x80u | reg);
    for (int i = 0; i < n; i++) buf[i] = spi_xfer(0);
    SPI_CS = 0;
}

static void accel_write(uint8_t reg, uint8_t v) {
    SPI_CS = 1; spi_xfer(reg); spi_xfer(v); SPI_CS = 0;
}

static int i2c(uint32_t cmd) {
    I2C_STATUS = I2C_DONE | I2C_NACK;
    I2C_CMD = cmd;
    while (!(I2C_STATUS & I2C_DONE)) {}
    return !(I2C_STATUS & I2C_NACK);
}

/* Write `n` bytes then (if `rn`) repeated-START and read `rn` bytes. */
static int i2c_xfer(uint8_t addr, const uint8_t *w, int n, uint8_t *r, int rn) {
    I2C_ADDR = addr;
    int ok = i2c(1);
    for (int i = 0; ok && i < n; i++) { I2C_DATA = w[i]; ok = i2c(3); }
    if (ok && rn) {
        ok = i2c(2);
        for (int i = 0; ok && i < rn; i++) { i2c(i + 1 < rn ? 4 : 5); r[i] = (uint8_t)I2C_DATA; }
    }
    i2c(6);
    return ok;
}

static void put_i32(int32_t v) { if (v < 0) { putc_('-'); v = -v; } put_u32((uint32_t)v); }
static void put_hex8(uint8_t v) { const char *h = "0123456789abcdef"; putc_(h[v >> 4]); putc_(h[v & 15]); }

int main(void) {
    UART0_CTRL = UART_TXEN;
    GPIO_DIR = LED;
    for (int i = 0; i < 3; i++) {
        GPIO_SET = LED;
        for (volatile int d = 0; d < 50; d++) {}
        GPIO_CLR = LED;
        for (volatile int d = 0; d < 50; d++) {}
    }
    puts_("led: blinked 3 times\n");

    SPI_CTRL = 1;
    uint8_t who;
    accel_read(0x0F, &who, 1);
    puts_("accel: who_am_i=0x"); put_hex8(who); putc_('\n');
    accel_write(0x20, 1);
    uint8_t xyz[6];
    accel_read(0x28, xyz, 6);
    puts_("accel: x="); put_i32((int16_t)(xyz[0] | xyz[1] << 8));
    puts_(" y="); put_i32((int16_t)(xyz[2] | xyz[3] << 8));
    puts_(" z="); put_i32((int16_t)(xyz[4] | xyz[5] << 8)); puts_(" mg\n");

    I2C_CTRL = 1;
    uint8_t reg = 0x0F, b[2];
    i2c_xfer(0x48, &reg, 1, &who, 1);
    puts_("temp: who_am_i=0x"); put_hex8(who); putc_('\n');
    reg = 0x00;
    i2c_xfer(0x48, &reg, 1, b, 2);
    int16_t centi = (int16_t)(b[0] << 8 | b[1]);
    puts_("temp: "); put_i32(centi / 100); putc_('.'); put_u32((uint32_t)(centi < 0 ? -centi : centi) % 100u / 10u); puts_(" C\n");

    const uint8_t msg[] = {0x10, 'o', 'k', '!'};
    int wrote = i2c_xfer(0x50, msg, 4, 0, 0);
    uint8_t back[3] = {0};
    reg = 0x10;
    int read = i2c_xfer(0x50, &reg, 1, back, 3);
    puts_("eeprom: ");
    puts_(wrote && read && back[0] == 'o' && back[1] == 'k' && back[2] == '!' ? "round trip ok\n" : "MISMATCH\n");
    puts_("i2c: 0x30 "); puts_(i2c_xfer(0x30, 0, 0, 0, 0) ? "ACK\n" : "NACK\n");

    GPIO_RISE_IE = BUTTON;
    PLIC_PRIORITY(GPIO_IRQ) = 1;
    PLIC_ENABLE = 1u << GPIO_IRQ;
    csr_set(mie, MIE_MEIE);
    csr_set(mstatus, MSTATUS_MIE);
    puts_("waiting for button\n");
    while (!pressed) __asm__ volatile("wfi");
    puts_("button pressed at mtime="); put_u32(CLINT_MTIME_LO); putc_('\n');
    uart_flush();
    return 0;
}
