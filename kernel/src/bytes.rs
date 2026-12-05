//! The one place the kernel reads plain data out of a buffer the front end wrote, and writes its answers: every
//! offset and length is checked arithmetic, so a count or offset that would overflow reads as a buffer too short
//! for it, never as a wrapped offset.
//!
//! `T` is always a `#[repr(C)]` layout struct of `u32` and `f64` fields, or one of those scalars: any bit pattern is
//! a valid value of each, which is what lets an unaligned read stand in for a parse.
use core::mem::size_of;

/// The end of `count` rows of `size` bytes starting at `at`, if it does not overflow.
pub(crate) fn rows_end(at: usize, count: usize, size: usize) -> Option<usize> {
    at.checked_add(count.checked_mul(size)?)
}

/// A `T` at `at` in `bytes`, if it fits.
pub(crate) fn read_at<T: Copy>(bytes: &[u8], at: usize) -> Option<T> {
    let row = bytes.get(at..at.checked_add(size_of::<T>())?)?;
    // SAFETY: `row` holds exactly one T; read_unaligned needs no alignment; T is plain data (above).
    Some(unsafe { core::ptr::read_unaligned(row.as_ptr().cast::<T>()) })
}

/// `count` rows of `T` packed from `at` in `bytes`, if they all fit; checked before anything is allocated.
pub(crate) fn read_rows<T: Copy>(bytes: &[u8], at: usize, count: usize) -> Option<Vec<T>> {
    let size = size_of::<T>();
    let rows = bytes.get(at..rows_end(at, count, size)?)?;
    Some(
        rows.chunks_exact(size.max(1))
            .take(count)
            // SAFETY: each chunk holds exactly one T; read_unaligned needs no alignment; T is plain data (above).
            .map(|row| unsafe { core::ptr::read_unaligned(row.as_ptr().cast::<T>()) })
            .collect(),
    )
}

/// `count` rows of `T` at `*at`, moving `*at` past them; None, leaving `*at` alone, when they do not fit.
pub(crate) fn read_table<T: Copy>(bytes: &[u8], at: &mut usize, count: u32) -> Option<Vec<T>> {
    let rows = read_rows(bytes, *at, count as usize)?;
    *at += rows.len() * size_of::<T>();
    Some(rows)
}

/// `bytes[offset..offset + length]`, if it lies inside.
pub(crate) fn slice_at(bytes: &[u8], offset: usize, length: usize) -> Option<&[u8]> {
    bytes.get(offset..offset.checked_add(length)?)
}

/// Writes `value` at `at` in `out`. Every caller sizes `out` for what it writes first; a write past the end is a
/// kernel bug, and stops the call (a trap in WASM) rather than writing outside `out`.
pub(crate) fn write_at<T: Copy>(out: &mut [u8], at: usize, value: T) {
    let row = &mut out[at..][..size_of::<T>()];
    // SAFETY: `row` holds exactly one T; write_unaligned needs no alignment; T is plain data (above).
    unsafe { core::ptr::write_unaligned(row.as_mut_ptr().cast::<T>(), value) };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_inside_and_refuses_what_overruns_or_overflows() {
        let bytes: Vec<u8> = (0u8..24).collect();
        assert_eq!(
            read_at::<u32>(&bytes, 20),
            Some(u32::from_le_bytes([20, 21, 22, 23]))
        );
        assert_eq!(read_at::<u32>(&bytes, 21), None);
        assert_eq!(read_at::<u32>(&bytes, usize::MAX), None);
        assert_eq!(read_rows::<u32>(&bytes, 4, 5).map(|r| r.len()), Some(5));
        assert_eq!(read_rows::<u32>(&bytes, 4, 6), None);
        assert_eq!(read_rows::<u32>(&bytes, 0, usize::MAX), None);
        assert_eq!(read_rows::<u32>(&bytes, usize::MAX, 1), None);
        assert_eq!(read_rows::<u32>(&bytes, 24, 0), Some(Vec::new()));
        assert_eq!(read_rows::<u32>(&bytes, 25, 0), None);
        let mut at = 8;
        assert_eq!(
            read_table::<f64>(&bytes, &mut at, 2).map(|r| r.len()),
            Some(2)
        );
        assert_eq!(at, 24);
        assert_eq!(read_table::<f64>(&bytes, &mut at, u32::MAX), None);
        assert_eq!(at, 24);
        assert_eq!(slice_at(&bytes, 20, 4), Some(&bytes[20..]));
        assert_eq!(slice_at(&bytes, 20, 5), None);
        assert_eq!(slice_at(&bytes, usize::MAX, 2), None);
        assert_eq!(rows_end(usize::MAX - 1, 1, 8), None);
    }

    #[test]
    fn writes_inside() {
        let mut out = [0u8; 12];
        write_at(&mut out, 4, 0x0807_0605_0403_0201u64);
        assert_eq!(out, [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8]);
    }

    #[test]
    #[should_panic]
    fn refuses_to_write_past_the_end() {
        write_at(&mut [0u8; 12], 8, 0u64);
    }
}
