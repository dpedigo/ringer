//! Little-endian fields in the firmware's structs and messages. The `_at`
//! readers and `cstr` panic past the end (callers have checked the length);
//! `get` and `put` fail instead, for payloads that may be short.

use anyhow::{ensure, Context, Result};

pub fn u16_at(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

pub fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

pub fn u64_at(b: &[u8], at: usize) -> u64 {
    u64::from_le_bytes(b[at..at + 8].try_into().unwrap())
}

pub fn get(b: &[u8], at: usize) -> Result<u32> {
    let w = b
        .get(at..at + 4)
        .with_context(|| format!("field at {at} past the end ({} bytes)", b.len()))?;
    Ok(u32::from_le_bytes(w.try_into()?))
}

pub fn put(b: &mut [u8], at: usize, v: u32) -> Result<()> {
    let len = b.len();
    let w = b
        .get_mut(at..at + 4)
        .with_context(|| format!("field at {at} past the end ({len} bytes)"))?;
    w.copy_from_slice(&v.to_le_bytes());
    Ok(())
}

/// `words`, then zeros up to `len` bytes.
pub fn words(words: &[u32], len: usize) -> Vec<u8> {
    let mut b = Vec::with_capacity(len);
    b.extend(words.iter().flat_map(|w| w.to_le_bytes()));
    b.resize(len, 0);
    b
}

/// The text in a `len`-byte field, up to its first NUL.
pub fn cstr(b: &[u8], off: usize, len: usize) -> String {
    String::from_utf8_lossy(until_nul(&b[off..off + len])).into_owned()
}

/// A text field's bytes, up to its first NUL.
pub fn until_nul(field: &[u8]) -> &[u8] {
    let end = field.iter().position(|&c| c == 0);
    &field[..end.unwrap_or(field.len())]
}

/// Put `s` in the `len`-byte text field at `off`, NULs after it. An error
/// (without the text, which may be a key) if it doesn't fit.
pub fn put_str(b: &mut [u8], off: usize, len: usize, s: &[u8]) -> Result<()> {
    let field = b
        .get_mut(off..off + len)
        .with_context(|| format!("text field at {off} past the end"))?;
    ensure!(
        s.len() <= len,
        "{} bytes don't fit the {len}-byte field at {off}",
        s.len()
    );
    field.fill(0);
    field[..s.len()].copy_from_slice(s);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_and_writes() {
        let mut b = vec![0u8; 8];
        put(&mut b, 4, 0x0102_0304).unwrap();
        assert_eq!(b[4..], [4, 3, 2, 1]);
        assert_eq!(get(&b, 4).unwrap(), 0x0102_0304);
        assert_eq!(u32_at(&b, 4), 0x0102_0304);
        assert_eq!(u16_at(&b, 4), 0x0304);
        assert_eq!(u64_at(&b, 0), 0x0102_0304_0000_0000);
        assert!(get(&b, 5).is_err());
        assert!(put(&mut b, 6, 1).is_err());
    }

    #[test]
    fn text_fields() {
        let mut b = *b"xxoldoldxx";
        put_str(&mut b, 2, 6, b"new").unwrap();
        assert_eq!(&b, b"xxnew\0\0\0xx");
        assert_eq!(cstr(&b, 2, 6), "new");
        put_str(&mut b, 2, 6, b"filled").unwrap();
        assert_eq!(cstr(&b, 2, 6), "filled");
        assert!(put_str(&mut b, 2, 6, b"too long").is_err());
        assert!(put_str(&mut b, 6, 6, b"").is_err());
        assert_eq!(&b, b"xxfilledxx");
    }
}
