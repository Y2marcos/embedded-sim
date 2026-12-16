//! Reference board: memory map and machine construction.
//!
//! | Region | Base          | Size    | Device |
//! |--------|---------------|---------|--------|
//! | Flash  | `0x0800_0000` | 512 KiB | [`Flash`] array, 4 KiB sectors |
//! | FLASHC | `0x0808_0000` | 4 KiB   | [`Flash`] controller registers, PLIC source 3 |
//! | SRAM   | `0x2000_0000` | 128 KiB | [`Sram`] |
//! | CLINT  | `0x0200_0000` | 64 KiB  | [`Clint`] (`mtime` = cycles / `mtime_divisor`) |
//! | PLIC   | `0x0C00_0000` | 64 MiB  | [`Plic`] |
//! | UART0  | `0x4000_0000` | 4 KiB   | [`Uart`], PLIC source 1 |
//! | DMA    | `0x4000_1000` | 4 KiB   | [`Dma`], PLIC source 2 |
//! | IWDG   | `0x4000_2000` | 4 KiB   | [`Iwdg`] (cold reset) |
//! | GPIO   | `0x4000_3000` | 4 KiB   | [`Gpio`], PLIC source 4 |
//! | SYSCTL | `0x4000_4000` | 4 KiB   | [`SysCtl`] (reset cause, software reset) |
//! | SPI0   | `0x4000_5000` | 4 KiB   | [`Spi`] + accelerometer, PLIC source 5 |
//! | UART1  | `0x4000_7000` | 4 KiB   | [`Ns16550`] (16550-compatible, `reg-shift` 2), PLIC source 7 |
//! | I2C0   | `0x4000_6000` | 4 KiB   | [`I2c`] + temperature sensor (`0x48`) + EEPROM (`0x50`), PLIC source 6 |
//! | INPUT  | `0x4000_E000` | 4 KiB   | [`crate::stimulus::InputPlayer`], only when an input trace is installed |
//! | FAULT  | `0x4000_F000` | 4 KiB   | [`crate::faults::FaultInjector`], only when a fault script is installed |

use crate::clint::Clint;
use crate::dma::Dma;
use crate::flash::{Flash, FlashTiming, CTRL_BLOCK_SIZE, SECTOR_SIZE};
use crate::gpio::Gpio;
use crate::i2c::I2c;
use crate::iwdg::Iwdg;
use crate::ns16550::Ns16550;
use crate::plic::Plic;
use crate::spi::Spi;
use crate::sram::Sram;
use crate::sysctl::SysCtl;
use crate::uart::{Uart, UartBackend};
use embsim_core::bus::MapError;
use embsim_core::{Cpu, Machine, SystemBus};

/// Memory map constants.
pub mod map {
    #![allow(missing_docs)]
    pub const FLASH_BASE: u32 = 0x0800_0000;
    pub const FLASH_SIZE: u32 = 512 * 1024;
    pub const FLASH_SECTOR_SIZE: u32 = 4096;
    pub const FLASH_CTRL_BASE: u32 = FLASH_BASE + FLASH_SIZE;
    pub const FLASH_IRQ: u32 = 3;
    pub const GPIO_BASE: u32 = 0x4000_3000;
    pub const GPIO_SIZE: u32 = 0x1000;
    pub const GPIO_IRQ: u32 = 4;
    pub const SPI0_BASE: u32 = 0x4000_5000;
    pub const SPI0_SIZE: u32 = 0x1000;
    pub const SPI0_IRQ: u32 = 5;
    pub const I2C0_BASE: u32 = 0x4000_6000;
    pub const I2C0_SIZE: u32 = 0x1000;
    pub const I2C0_IRQ: u32 = 6;
    pub const UART1_BASE: u32 = 0x4000_7000;
    pub const UART1_SIZE: u32 = 0x1000;
    pub const UART1_IRQ: u32 = 7;
    pub const SYSCTL_BASE: u32 = 0x4000_4000;
    pub const SYSCTL_SIZE: u32 = 0x1000;
    pub const FAULT_BASE: u32 = 0x4000_F000;
    pub const INPUT_BASE: u32 = 0x4000_E000;
    pub const SRAM_BASE: u32 = 0x2000_0000;
    pub const SRAM_SIZE: u32 = 128 * 1024;
    pub const UART0_BASE: u32 = 0x4000_0000;
    pub const UART0_SIZE: u32 = 0x1000;
    pub const UART0_IRQ: u32 = 1;
    pub const DMA_BASE: u32 = 0x4000_1000;
    pub const DMA_SIZE: u32 = 0x1000;
    pub const DMA_IRQ: u32 = 2;
    pub const IWDG_BASE: u32 = 0x4000_2000;
    pub const IWDG_SIZE: u32 = 0x1000;
    pub const CLINT_BASE: u32 = 0x0200_0000;
    pub const CLINT_SIZE: u32 = 0x1_0000;
    pub const PLIC_BASE: u32 = 0x0C00_0000;
    pub const PLIC_SIZE: u32 = 0x0400_0000;
}

/// Board options.
pub struct BoardConfig {
    /// Where UART0 output goes (e.g. [`crate::uart::StdoutBackend`]).
    pub uart_backend: Option<Box<dyn UartBackend>>,
    /// Where UART1 (16550) output goes.
    pub uart1_backend: Option<Box<dyn UartBackend>>,
    /// Keep a copy of everything UART0 and UART1 transmit (for tests).
    pub capture_uart: bool,
    /// CPU cycles per `mtime` tick (default 1).
    pub mtime_divisor: u64,
    /// Flash program/erase latencies.
    pub flash_timing: FlashTiming,
}

impl Default for BoardConfig {
    fn default() -> Self {
        Self {
            uart_backend: None,
            uart1_backend: None,
            capture_uart: false,
            mtime_divisor: 1,
            flash_timing: FlashTiming::default(),
        }
    }
}

/// Builder for the reference board.
pub struct Board;

impl Board {
    /// Build a machine with the reference memory map. The hart resets to the
    /// start of flash; the decode cache covers flash and SRAM.
    pub fn build(config: BoardConfig) -> Result<Machine, MapError> {
        use map::*;
        let mut bus = SystemBus::new();
        let clock = bus.clock_handle();
        let flash = Flash::new(
            FLASH_SIZE,
            SECTOR_SIZE,
            clock.clone(),
            config.flash_timing,
            FLASH_IRQ,
        );
        bus.map(FLASH_BASE, FLASH_SIZE + CTRL_BLOCK_SIZE, Box::new(flash))?;
        bus.map(SRAM_BASE, SRAM_SIZE, Box::new(Sram::new(SRAM_SIZE)))?;
        let mut uart = Uart::new(UART0_IRQ);
        if let Some(b) = config.uart_backend {
            uart = uart.with_backend(b);
        }
        if config.capture_uart {
            uart = uart.with_capture();
        }
        bus.map(UART0_BASE, UART0_SIZE, Box::new(uart))?;
        bus.map(
            CLINT_BASE,
            CLINT_SIZE,
            Box::new(Clint::new(clock.clone(), config.mtime_divisor)),
        )?;
        bus.map(PLIC_BASE, PLIC_SIZE, Box::new(Plic::new()))?;
        bus.map(
            DMA_BASE,
            DMA_SIZE,
            Box::new(Dma::new(clock.clone(), DMA_IRQ)),
        )?;
        bus.map(
            GPIO_BASE,
            GPIO_SIZE,
            Box::new(Gpio::new(clock.clone(), GPIO_IRQ)),
        )?;
        bus.map(
            SPI0_BASE,
            SPI0_SIZE,
            Box::new(Spi::new(clock.clone(), SPI0_IRQ)),
        )?;
        bus.map(
            I2C0_BASE,
            I2C0_SIZE,
            Box::new(I2c::new(clock.clone(), I2C0_IRQ)),
        )?;
        let mut uart1 = Ns16550::new(clock.clone(), UART1_IRQ);
        if let Some(b) = config.uart1_backend {
            uart1 = uart1.with_backend(b);
        }
        if config.capture_uart {
            uart1 = uart1.with_capture();
        }
        bus.map(UART1_BASE, UART1_SIZE, Box::new(uart1))?;
        bus.map(IWDG_BASE, IWDG_SIZE, Box::new(Iwdg::new(clock)))?;
        bus.map(SYSCTL_BASE, SYSCTL_SIZE, Box::new(SysCtl::new()))?;

        let mut cpu = Cpu::new(FLASH_BASE);
        cpu.cache_window(FLASH_BASE, FLASH_SIZE);
        cpu.cache_window(SRAM_BASE, SRAM_SIZE);
        // `rdtime` reads the CLINT's mtime.
        cpu.set_time_source(Some(CLINT_BASE + crate::clint::reg::MTIME_LO));
        Ok(Machine::new(cpu, bus))
    }
}
