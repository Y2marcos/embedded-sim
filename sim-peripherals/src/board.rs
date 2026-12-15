//! Reference board: memory map and machine construction.
//!
//! | Region | Base          | Size    | Device |
//! |--------|---------------|---------|--------|
//! | Flash  | `0x0800_0000` | 512 KiB | [`Flash`] (NOR controller in Phase 3) |
//! | SRAM   | `0x2000_0000` | 128 KiB | [`Sram`] |
//! | CLINT  | `0x0200_0000` | 64 KiB  | [`Clint`] (`mtime` = cycles / `mtime_divisor`) |
//! | PLIC   | `0x0C00_0000` | 64 MiB  | [`Plic`] |
//! | UART0  | `0x4000_0000` | 4 KiB   | [`Uart`], PLIC source 1 |
//! | DMA    | `0x4000_1000` | 4 KiB   | [`Dma`], PLIC source 2 |
//! | IWDG   | `0x4000_2000` | 4 KiB   | [`Iwdg`] (cold reset) |

use crate::clint::Clint;
use crate::dma::Dma;
use crate::flash::Flash;
use crate::iwdg::Iwdg;
use crate::plic::Plic;
use crate::sram::Sram;
use crate::uart::{Uart, UartBackend};
use sim_core::bus::MapError;
use sim_core::{Cpu, Machine, SystemBus};

/// Memory map constants.
pub mod map {
    #![allow(missing_docs)]
    pub const FLASH_BASE: u32 = 0x0800_0000;
    pub const FLASH_SIZE: u32 = 512 * 1024;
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
    /// Keep a copy of everything UART0 transmits (for tests).
    pub capture_uart: bool,
    /// CPU cycles per `mtime` tick (default 1).
    pub mtime_divisor: u64,
}

impl Default for BoardConfig {
    fn default() -> Self {
        Self {
            uart_backend: None,
            capture_uart: false,
            mtime_divisor: 1,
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
        bus.map(FLASH_BASE, FLASH_SIZE, Box::new(Flash::new(FLASH_SIZE)))?;
        bus.map(SRAM_BASE, SRAM_SIZE, Box::new(Sram::new(SRAM_SIZE)))?;
        let mut uart = Uart::new(UART0_IRQ);
        if let Some(b) = config.uart_backend {
            uart = uart.with_backend(b);
        }
        if config.capture_uart {
            uart = uart.with_capture();
        }
        bus.map(UART0_BASE, UART0_SIZE, Box::new(uart))?;
        let clock = bus.clock_handle();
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
        bus.map(IWDG_BASE, IWDG_SIZE, Box::new(Iwdg::new(clock)))?;

        let mut cpu = Cpu::new(FLASH_BASE);
        cpu.cache_window(FLASH_BASE, FLASH_SIZE);
        cpu.cache_window(SRAM_BASE, SRAM_SIZE);
        Ok(Machine::new(cpu, bus))
    }
}
