// src/lib.rs
//! Pure Rust port of aPLib decompressor.
//! Original Python: https://github.com/snemes/aplib

#[derive(Debug)]
pub enum ApLibError {
    DecompressionError,
    UnexpectedEof,
}

impl std::fmt::Display for ApLibError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ApLibError::DecompressionError => write!(f, "aPLib decompression error"),
            ApLibError::UnexpectedEof => write!(f, "unexpected end of input"),
        }
    }
}

impl std::error::Error for ApLibError {}

pub type Result<T> = std::result::Result<T, ApLibError>;

struct APLib<'a> {
    source: &'a [u8],
    pos: usize,
    destination: Vec<u8>,
    tag: u8,
    bitcount: i32,
}

impl<'a> APLib<'a> {
    fn new(source: &'a [u8]) -> Self {
        APLib {
            source,
            pos: 0,
            destination: Vec::new(),
            tag: 0,
            bitcount: 0,
        }
    }

    fn read_byte(&mut self) -> Option<u8> {
        let b = self.source.get(self.pos).copied();
        if b.is_some() {
            self.pos += 1;
        }
        b
    }

    fn getbit(&mut self) -> Option<u32> {
        self.bitcount -= 1;
        if self.bitcount < 0 {
            self.tag = self.read_byte()?;
            self.bitcount = 7;
        }
        let bit = (self.tag >> 7) & 1;
        self.tag <<= 1;
        Some(bit as u32)
    }

    fn getgamma(&mut self) -> Option<usize> {
        let mut result: usize = 1;
        loop {
            result = (result << 1) + self.getbit()? as usize;
            if self.getbit()? == 0 {
                break;
            }
        }
        Some(result)
    }

    fn depack(&mut self) -> Result<()> {
        let first = self.read_byte().ok_or(ApLibError::UnexpectedEof)?;
        self.destination.push(first);

        let mut r0: usize = usize::MAX; // аналог r0 = -1 в Python
        let mut lwm: u32 = 0;

        loop {
            let bit = match self.getbit() {
                Some(b) => b,
                None => break,
            };

            if bit == 1 {
                let bit = match self.getbit() {
                    Some(b) => b,
                    None => break,
                };
                if bit == 1 {
                    let bit = match self.getbit() {
                        Some(b) => b,
                        None => break,
                    };
                    if bit == 1 {
                        // 4-bit literal back-reference
                        let mut offs: usize = 0;
                        for _ in 0..4 {
                            offs = (offs << 1)
                                + self.getbit().ok_or(ApLibError::DecompressionError)? as usize;
                        }
                        if offs != 0 {
                            let byte = *self
                                .destination
                                .get(self.destination.len().wrapping_sub(offs))
                                .ok_or(ApLibError::DecompressionError)?;
                            self.destination.push(byte);
                        } else {
                            self.destination.push(0);
                        }
                        lwm = 0;
                    } else {
                        // 1-byte offset, length 2 or 3
                        let b = self.read_byte().ok_or(ApLibError::DecompressionError)? as usize;
                        let length = 2 + (b & 1);
                        let offs = b >> 1;
                        if offs != 0 {
                            let base = self.destination.len();
                            for i in 0..length {
                                let byte = *self
                                    .destination
                                    .get(base + i - offs)
                                    .ok_or(ApLibError::DecompressionError)?;
                                self.destination.push(byte);
                            }
                        } else {
                            break; // done = True
                        }
                        r0 = offs;
                        lwm = 1;
                    }
                } else {
                    // gamma-coded offset
                    let offs = self.getgamma().ok_or(ApLibError::DecompressionError)?;

                    if lwm == 0 && offs == 2 {
                        // repeat with r0
                        let length = self.getgamma().ok_or(ApLibError::DecompressionError)?;
                        let base = self.destination.len();
                        for i in 0..length {
                            let byte = *self
                                .destination
                                .get(base + i - r0)
                                .ok_or(ApLibError::DecompressionError)?;
                            self.destination.push(byte);
                        }
                    } else {
                        let offs = if lwm == 0 { offs - 3 } else { offs - 2 };
                        let offs = (offs << 8)
                            + self.read_byte().ok_or(ApLibError::DecompressionError)? as usize;
                        let mut length = self.getgamma().ok_or(ApLibError::DecompressionError)?;

                        if offs >= 32000 {
                            length += 1;
                        }
                        if offs >= 1280 {
                            length += 1;
                        }
                        if offs < 128 {
                            length += 2;
                        }

                        let base = self.destination.len();
                        for i in 0..length {
                            let byte = *self
                                .destination
                                .get(base + i - offs)
                                .ok_or(ApLibError::DecompressionError)?;
                            self.destination.push(byte);
                        }
                        r0 = offs;
                    }
                    lwm = 1;
                }
            } else {
                // literal byte
                let b = self.read_byte().ok_or(ApLibError::DecompressionError)?;
                self.destination.push(b);
                lwm = 0;
            }
        }

        Ok(())
    }
}

/// Декомпрессия aPLib данных.
///
/// Поддерживает данные как с заголовком `AP32`, так и без.
/// При `strict = true` проверяет CRC и размеры из заголовка.
pub fn decompress(data: &[u8], strict: bool) -> Result<Vec<u8>> {
    let payload = if data.starts_with(b"AP32") && data.len() >= 24 {
        let header_size = u32::from_le_bytes(data[4..8].try_into().unwrap()) as usize;
        let packed_size = u32::from_le_bytes(data[8..12].try_into().unwrap()) as usize;
        let packed_crc = u32::from_le_bytes(data[12..16].try_into().unwrap());
        let orig_size = u32::from_le_bytes(data[16..20].try_into().unwrap());
        let orig_crc = u32::from_le_bytes(data[20..24].try_into().unwrap());

        let payload = &data[header_size..header_size + packed_size];

        if strict {
            if packed_size != payload.len() {
                return Err(ApLibError::DecompressionError);
            }
            if packed_crc != crc32(payload) {
                return Err(ApLibError::DecompressionError);
            }
            let mut ap = APLib::new(payload);
            ap.depack()?;
            let result = ap.destination;
            if orig_size != result.len() as u32 {
                return Err(ApLibError::DecompressionError);
            }
            if orig_crc != crc32(&result) {
                return Err(ApLibError::DecompressionError);
            }
            return Ok(result);
        }

        payload
    } else {
        data
    };

    let mut ap = APLib::new(payload);
    ap.depack()?;
    Ok(ap.destination)
}

fn crc32(data: &[u8]) -> u32 {
    // ISO 3309 / CRC-32 — совместимо с Python binascii.crc32
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        let idx = ((crc ^ byte as u32) & 0xFF) as usize;
        crc = CRC32_TABLE[idx] ^ (crc >> 8);
    }
    crc ^ 0xFFFF_FFFF
}
const fn make_crc32_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = i as u32;
        let mut j = 0;
        while j < 8 {
            if crc & 1 != 0 {
                crc = (crc >> 1) ^ 0xEDB88320;
            } else {
                crc >>= 1;
            }
            j += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

static CRC32_TABLE: [u32; 256] = make_crc32_table();

#[cfg(test)]
mod tests {
    use super::*;

    // Тест из Python aplib: main() self-test
    #[test]
    fn selftest() {
        let data =
            b"T\x00he quick\xecb\x0erown\xcef\xaex\x80jumps\xed\xe4veur`t?lazy\xead\xfeg\xc0\x00";
        let result = decompress(data, false).unwrap();
        assert_eq!(result, b"The quick brown fox jumps over the lazy dog");
    }

    #[test]
    fn empty_input_fails_gracefully() {
        assert!(decompress(&[], false).is_err());
    }
}
