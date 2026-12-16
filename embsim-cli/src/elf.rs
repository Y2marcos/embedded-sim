//! Bare-metal ELF loader.
//!
//! Loads every `PT_LOAD` segment at its **physical** (load) address, so
//! initialised `.data` placed `AT > FLASH` lands in flash for the start-up
//! code to copy, exactly as on hardware. `p_memsz - p_filesz` bytes are
//! zero-filled. The entry point becomes the hart's reset vector.

use embsim_core::{BusFault, Machine};
use object::elf::{FileHeader32, EM_RISCV, PT_LOAD};
use object::read::elf::{FileHeader, ProgramHeader};
use object::Endianness;

/// ELF loading errors.
#[derive(Debug, thiserror::Error)]
pub enum ElfError {
    /// Not a parseable 32-bit ELF.
    #[error("malformed ELF: {0}")]
    Parse(#[from] object::read::Error),
    /// A segment's file range lies outside the file.
    #[error("segment data at file offset {offset:#x} is truncated")]
    Truncated {
        /// `p_offset` of the segment.
        offset: u32,
    },
    /// Wrong architecture.
    #[error("not a RISC-V ELF (e_machine = {0})")]
    WrongMachine(u16),
    /// Big-endian ELF.
    #[error("big-endian ELF is not supported")]
    BigEndian,
    /// A segment does not fit inside mapped memory.
    #[error("segment at {addr:#010x} (+{len:#x} bytes) is outside mapped memory")]
    SegmentOutOfRange {
        /// Load address.
        addr: u32,
        /// Memory size.
        len: u32,
    },
    /// The bus refused the backdoor write.
    #[error("bus fault while loading: {0}")]
    Bus(#[from] BusFault),
}

/// One loaded segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Segment {
    /// Physical load address.
    pub paddr: u32,
    /// Virtual (run-time) address.
    pub vaddr: u32,
    /// Bytes copied from the file.
    pub file_size: u32,
    /// Bytes occupied in memory (the tail is zero-filled).
    pub mem_size: u32,
}

/// Summary of a loaded image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoadedImage {
    /// Entry point (now the reset vector).
    pub entry: u32,
    /// Loaded segments, in file order.
    pub segments: Vec<Segment>,
}

/// Parse `data` as an RV32 ELF and load it into `machine`.
pub fn load_elf(machine: &mut Machine, data: &[u8]) -> Result<LoadedImage, ElfError> {
    let header = FileHeader32::<Endianness>::parse(data)?;
    let endian = header.endian()?;
    if endian != Endianness::Little {
        return Err(ElfError::BigEndian);
    }
    let machine_id = header.e_machine(endian);
    if machine_id != EM_RISCV {
        return Err(ElfError::WrongMachine(machine_id.0));
    }

    let mut segments = Vec::new();
    for ph in header.program_headers(endian, data)? {
        if ph.p_type(endian) != PT_LOAD || ph.p_memsz(endian) == 0 {
            continue;
        }
        let seg = Segment {
            paddr: ph.p_paddr(endian),
            vaddr: ph.p_vaddr(endian),
            file_size: ph.p_filesz(endian),
            mem_size: ph.p_memsz(endian),
        };
        let bytes = ph.data(endian, data).map_err(|()| ElfError::Truncated {
            offset: ph.p_offset(endian),
        })?;
        if seg.file_size > seg.mem_size || !machine.bus.is_mapped(seg.paddr, seg.mem_size) {
            return Err(ElfError::SegmentOutOfRange {
                addr: seg.paddr,
                len: seg.mem_size,
            });
        }
        machine.load(seg.paddr, bytes)?;
        let zero_len = (seg.mem_size - seg.file_size) as usize;
        if zero_len > 0 {
            machine.load(seg.paddr + seg.file_size, &vec![0; zero_len])?;
        }
        segments.push(seg);
    }

    let entry = header.e_entry(endian);
    machine.cpu.set_reset_pc(entry);
    Ok(LoadedImage { entry, segments })
}
