//! Zip archives without a library: stored entries only. An FMU, a workbook, a 3MF file and a ROS package are zips.

/// The CRC-32 a zip archive carries per file.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & (crc & 1).wrapping_neg());
        }
    }
    !crc
}

/// A zip archive of the files, stored without compression: stored entries need no library.
pub fn zip(files: &[(String, Vec<u8>)]) -> Vec<u8> {
    let (mut out, mut central) = (Vec::new(), Vec::new());
    for (name, data) in files {
        let (crc, size, offset) = (crc32(data), data.len() as u32, out.len() as u32);
        // Version 2.0, UTF-8 names (bit 11), stored, no time stamp (1980-01-01).
        let common = |out: &mut Vec<u8>| {
            out.extend(20u16.to_le_bytes());
            out.extend(0x0800u16.to_le_bytes());
            out.extend(0u16.to_le_bytes());
            out.extend([0, 0, 0x21, 0]);
            out.extend(crc.to_le_bytes());
            out.extend(size.to_le_bytes());
            out.extend(size.to_le_bytes());
            out.extend((name.len() as u16).to_le_bytes());
            out.extend(0u16.to_le_bytes());
        };
        out.extend(0x0403_4b50u32.to_le_bytes());
        common(&mut out);
        out.extend(name.as_bytes());
        out.extend(data);
        central.extend(0x0201_4b50u32.to_le_bytes());
        central.extend(20u16.to_le_bytes());
        common(&mut central);
        // Comment length, disk, internal and external attributes.
        central.extend([0u8; 10]);
        central.extend(offset.to_le_bytes());
        central.extend(name.as_bytes());
    }
    let (start, length) = (out.len() as u32, central.len() as u32);
    out.extend(central);
    out.extend(0x0605_4b50u32.to_le_bytes());
    out.extend([0u8; 4]);
    out.extend((files.len() as u16).to_le_bytes());
    out.extend((files.len() as u16).to_le_bytes());
    out.extend(length.to_le_bytes());
    out.extend(start.to_le_bytes());
    out.extend(0u16.to_le_bytes());
    out
}

/// The files of an archive `zip` wrote; `None` for anything else, a compressed one too.
pub fn unzip(bytes: &[u8]) -> Option<Vec<(String, Vec<u8>)>> {
    let u16_at = |at: usize| Some(u16::from_le_bytes(bytes.get(at..at + 2)?.try_into().ok()?) as usize);
    let u32_at = |at: usize| Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?));
    let (mut out, mut at) = (Vec::new(), 0);
    while u32_at(at)? == 0x0403_4b50 {
        let (method, crc, size) = (u16_at(at + 8)?, u32_at(at + 14)?, u32_at(at + 18)? as usize);
        let (name, more) = (u16_at(at + 26)?, u16_at(at + 28)?);
        let start = at + 30 + name + more;
        let data = bytes.get(start..start.checked_add(size)?)?;
        if method != 0 || crc32(data) != crc {
            return None;
        }
        out.push((String::from_utf8(bytes.get(at + 30..at + 30 + name)?.to_vec()).ok()?, data.to_vec()));
        at = start + size;
    }
    (u32_at(at)? == 0x0201_4b50).then_some(out)
}

#[cfg(test)]
mod tests {
    #[test]
    fn unzip_reads_what_zip_wrote_and_nothing_damaged() {
        let files = vec![("a.txt".to_string(), b"one".to_vec()), ("b/c.bin".to_string(), vec![0, 255, 7])];
        let mut bytes = super::zip(&files);
        assert_eq!(super::unzip(&bytes), Some(files));
        assert_eq!(super::unzip(&bytes[..40]), None);
        // The first file's data starts behind its header of 30 bytes and its name of 5.
        bytes[35] ^= 1;
        assert_eq!(super::unzip(&bytes), None);
    }

    #[test]
    fn crc32_of_the_standard_check_string() {
        assert_eq!(super::crc32(b"123456789"), 0xcbf4_3926);
    }
}
