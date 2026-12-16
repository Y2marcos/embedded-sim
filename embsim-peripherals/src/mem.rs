//! Little-endian helpers shared by memory-like devices. They never panic:
//! out-of-range offsets turn into bus faults.

use embsim_core::{AccessWidth, BusFault};

#[inline]
pub(crate) fn read_le(mem: &[u8], offset: u32, width: AccessWidth) -> Result<u32, BusFault> {
    let o = offset as usize;
    let bytes = mem
        .get(o..o + width.bytes() as usize)
        .ok_or(BusFault::UnmappedAddress(offset))?;
    Ok(bytes
        .iter()
        .rev()
        .fold(0u32, |acc, &b| (acc << 8) | u32::from(b)))
}

#[inline]
pub(crate) fn write_le(
    mem: &mut [u8],
    offset: u32,
    width: AccessWidth,
    value: u32,
) -> Result<(), BusFault> {
    let o = offset as usize;
    let n = width.bytes() as usize;
    let dst = mem
        .get_mut(o..o + n)
        .ok_or(BusFault::UnmappedAddress(offset))?;
    dst.copy_from_slice(&value.to_le_bytes()[..n]);
    Ok(())
}

#[inline]
pub(crate) fn load(mem: &mut [u8], offset: u32, data: &[u8]) -> Result<(), BusFault> {
    let o = offset as usize;
    let dst = mem
        .get_mut(o..o + data.len())
        .ok_or(BusFault::UnmappedAddress(offset))?;
    dst.copy_from_slice(data);
    Ok(())
}
