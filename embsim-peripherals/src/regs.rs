//! Helpers for 32-bit register files that accept byte/halfword lane access.

use embsim_core::AccessWidth;

/// Merge a (possibly narrow) write into a 32-bit register.
#[inline]
pub(crate) fn merge(old: u32, offset: u32, width: AccessWidth, value: u32) -> u32 {
    let shift = (offset & 3) * 8;
    let mask = width.mask() << shift;
    (old & !mask) | ((value << shift) & mask)
}

/// Extract the lanes selected by a (possibly narrow) read.
#[inline]
pub(crate) fn extract(reg: u32, offset: u32, width: AccessWidth) -> u32 {
    (reg >> ((offset & 3) * 8)) & width.mask()
}
