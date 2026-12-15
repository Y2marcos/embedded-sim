//! Simple sensor and memory models for the SPI and I2C buses.
//!
//! The values a sensor reports are set by the host ([`Accelerometer::set`],
//! [`TempSensor::set_millicelsius`]), never taken from host clocks or
//! randomness, so runs stay deterministic. Part names are generic.

/// A 3-axis accelerometer on SPI (mode 0, MSB first).
///
/// The first byte after chip select is a command: bit 7 = read, bits 6..0 =
/// register address. Following bytes read (or write) consecutive registers.
///
/// | Reg    | Name       | Value |
/// |--------|------------|-------|
/// | `0x0F` | `WHO_AM_I` | `0x3D` |
/// | `0x20` | `CTRL`     | bit 0 = enabled (outputs read 0 while disabled) |
/// | `0x28..=0x2D` | `OUT_X_L` .. `OUT_Z_H` | acceleration in mg, little-endian `i16` |
/// | `0x30` | `SAMPLES`  | samples read so far (wrapping `u8`) |
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Accelerometer {
    xyz: [i16; 3],
    ctrl: u8,
    samples: u8,
    cmd: Option<(bool, u8)>,
}

impl Default for Accelerometer {
    fn default() -> Self {
        Self {
            xyz: [0, 0, 1000],
            ctrl: 0,
            samples: 0,
            cmd: None,
        }
    }
}

/// `WHO_AM_I` of [`Accelerometer`].
pub const ACCEL_WHO_AM_I: u8 = 0x3D;

impl Accelerometer {
    /// Set the reported acceleration (mg).
    pub fn set(&mut self, x: i16, y: i16, z: i16) {
        self.xyz = [x, y, z];
    }

    fn reg(&mut self, r: u8) -> u8 {
        match r {
            0x0F => ACCEL_WHO_AM_I,
            0x20 => self.ctrl,
            0x28..=0x2D => {
                if self.ctrl & 1 == 0 {
                    return 0;
                }
                let i = usize::from(r - 0x28);
                if i == 0 {
                    self.samples = self.samples.wrapping_add(1);
                }
                self.xyz[i / 2].to_le_bytes()[i % 2]
            }
            0x30 => self.samples,
            _ => 0,
        }
    }

    /// Chip select asserted.
    pub fn select(&mut self) {
        self.cmd = None;
    }

    /// One full-duplex byte: returns the byte shifted out.
    pub fn transfer(&mut self, mosi: u8) -> u8 {
        match self.cmd {
            None => {
                self.cmd = Some((mosi & 0x80 != 0, mosi & 0x7F));
                0xFF
            }
            Some((read, addr)) => {
                self.cmd = Some((read, addr.wrapping_add(1) & 0x7F));
                if read {
                    self.reg(addr)
                } else {
                    if addr == 0x20 {
                        self.ctrl = mosi;
                    }
                    0xFF
                }
            }
        }
    }
}

/// What an I2C target answers.
pub trait I2cTarget {
    /// 7-bit address.
    fn address(&self) -> u8;
    /// START (or repeated START) addressed to this target.
    fn start(&mut self, read: bool);
    /// A byte written by the controller; returns ACK.
    fn write(&mut self, byte: u8) -> bool;
    /// A byte read by the controller.
    fn read(&mut self) -> u8;
    /// STOP.
    fn stop(&mut self) {}
}

/// An I2C temperature sensor (address `0x48`).
///
/// The first written byte sets the register pointer; reads auto-increment.
///
/// | Reg    | Name       | Value |
/// |--------|------------|-------|
/// | `0x00` | `TEMP_H`   | high byte of a big-endian `i16`, centi-degrees Celsius |
/// | `0x01` | `TEMP_L`   | low byte (both are latched at START) |
/// | `0x02` | `CONFIG`   | read/write byte |
/// | `0x0F` | `WHO_AM_I` | `0xA1` |
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TempSensor {
    centi: i16,
    config: u8,
    ptr: u8,
    first: bool,
    latched: [u8; 2],
}

impl Default for TempSensor {
    fn default() -> Self {
        Self {
            centi: 2150,
            config: 0,
            ptr: 0,
            first: false,
            latched: [0; 2],
        }
    }
}

/// `WHO_AM_I` of [`TempSensor`].
pub const TEMP_WHO_AM_I: u8 = 0xA1;
/// Address of [`TempSensor`].
pub const TEMP_ADDR: u8 = 0x48;

impl TempSensor {
    /// Set the reported temperature (in 1/1000 degree Celsius; stored as
    /// centi-degrees).
    pub fn set_millicelsius(&mut self, m: i32) {
        self.centi = (m / 10).clamp(i16::MIN.into(), i16::MAX.into()) as i16;
    }
}

impl I2cTarget for TempSensor {
    fn address(&self) -> u8 {
        TEMP_ADDR
    }
    fn start(&mut self, read: bool) {
        self.first = !read;
        // Latch both bytes so a 2-byte read is consistent.
        self.latched = self.centi.to_be_bytes();
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.first {
            self.ptr = byte;
            self.first = false;
        } else {
            if self.ptr == 0x02 {
                self.config = byte;
            }
            self.ptr = self.ptr.wrapping_add(1);
        }
        true
    }
    fn read(&mut self) -> u8 {
        let v = match self.ptr {
            0x00 => self.latched[0],
            0x01 => self.latched[1],
            0x02 => self.config,
            0x0F => TEMP_WHO_AM_I,
            _ => 0,
        };
        self.ptr = self.ptr.wrapping_add(1);
        v
    }
}

/// A 256-byte I2C EEPROM (address `0x50`, one address byte, sequential
/// reads and writes). Writes take effect immediately.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Eeprom {
    mem: Vec<u8>,
    ptr: u8,
    first: bool,
}

/// Address of [`Eeprom`].
pub const EEPROM_ADDR: u8 = 0x50;

impl Default for Eeprom {
    fn default() -> Self {
        Self {
            mem: vec![0xFF; 256],
            ptr: 0,
            first: false,
        }
    }
}

impl Eeprom {
    /// Contents.
    pub fn bytes(&self) -> &[u8] {
        &self.mem
    }
}

impl I2cTarget for Eeprom {
    fn address(&self) -> u8 {
        EEPROM_ADDR
    }
    fn start(&mut self, read: bool) {
        self.first = !read;
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.first {
            self.ptr = byte;
            self.first = false;
        } else {
            self.mem[usize::from(self.ptr)] = byte;
            self.ptr = self.ptr.wrapping_add(1);
        }
        true
    }
    fn read(&mut self) -> u8 {
        let v = self.mem[usize::from(self.ptr)];
        self.ptr = self.ptr.wrapping_add(1);
        v
    }
}
