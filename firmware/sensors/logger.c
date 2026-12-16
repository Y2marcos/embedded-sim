/* Sensor data logger: every 20,000 cycles, read the SPI accelerometer, the
 * I2C temperature sensor and GPIO pin 1, and print one line per sample.
 * Used by the input record/replay tests. Prints "ALERT" when the tilt
 * (|x| or |y|) exceeds 700 mg. */
#include "board.h"

#define GPIO_IN    REG(0x40003008u)
#define SPI_CTRL   REG(0x40005000u)
#define SPI_STATUS REG(0x40005004u)
#define SPI_DATA   REG(0x40005008u)
#define SPI_CS     REG(0x4000500Cu)
#define I2C_CTRL   REG(0x40006000u)
#define I2C_STATUS REG(0x40006004u)
#define I2C_ADDR   REG(0x40006008u)
#define I2C_DATA   REG(0x4000600Cu)
#define I2C_CMD    REG(0x40006010u)

#define PERIOD 20000u
#define SAMPLES 12

void trap_handler(uint32_t mcause, uint32_t mepc) { (void)mcause; (void)mepc; }

static uint8_t spi_xfer(uint8_t b) {
    SPI_DATA = b;
    while (!(SPI_STATUS & 2u)) {}
    return (uint8_t)SPI_DATA;
}

static int16_t accel_axis(int i) {
    uint8_t lo, hi;
    SPI_CS = 1;
    spi_xfer(0x80u | (uint8_t)(0x28 + 2 * i));
    lo = spi_xfer(0);
    hi = spi_xfer(0);
    SPI_CS = 0;
    return (int16_t)(lo | hi << 8);
}

static void i2c(uint32_t cmd) {
    I2C_STATUS = 6;
    I2C_CMD = cmd;
    while (!(I2C_STATUS & 2u)) {}
}

static int16_t temp_centi(void) {
    I2C_ADDR = 0x48;
    i2c(1); I2C_DATA = 0; i2c(3);
    i2c(2); i2c(4); uint8_t hi = (uint8_t)I2C_DATA; i2c(5); uint8_t lo = (uint8_t)I2C_DATA;
    i2c(6);
    return (int16_t)(hi << 8 | lo);
}

static void put_i32(int32_t v) { if (v < 0) { putc_('-'); v = -v; } put_u32((uint32_t)v); }

int main(void) {
    UART0_CTRL = UART_TXEN;
    SPI_CTRL = 1;
    SPI_CS = 1; spi_xfer(0x20); spi_xfer(1); SPI_CS = 0;   /* accel on */
    I2C_CTRL = 1;
    uint32_t next = CLINT_MTIME_LO + PERIOD;
    for (int s = 0; s < SAMPLES; s++) {
        while ((int32_t)(CLINT_MTIME_LO - next) < 0) {}
        next += PERIOD;
        int16_t x = accel_axis(0), y = accel_axis(1), z = accel_axis(2);
        int16_t t = temp_centi();
        puts_("s"); put_u32((uint32_t)s);
        puts_(" x="); put_i32(x); puts_(" y="); put_i32(y); puts_(" z="); put_i32(z);
        puts_(" t="); put_i32(t);
        puts_(" btn="); put_u32((GPIO_IN >> 1) & 1u);
        if (x > 700 || x < -700 || y > 700 || y < -700) puts_(" ALERT");
        putc_('\n');
    }
    puts_("logger done\n");
    uart_flush();
    return 0;
}
