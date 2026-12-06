//! dec.rs92: Vaisala RS92 radiosondes, telemetry only.
//!
//! Ported from rs1729's RS, demod/mod/rs92mod.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same decoder ships in radiosonde_auto_rx (Project Horus, GPL-3.0). Ported: the
//! frame (4800 baud Manchester, 8N1 bytes, header 2A 2A 10 and the 65 10 after it), the CRC-16 of the configuration and GPS blocks, the serial
//! number, the frame number and the GPS time of week. Not ported: the Reed-Solomon correction (a block whose CRC fails
//! is dropped instead), the PTU calibration, the aux/ozone data, and the position: the RS92 sends raw GPS pseudoranges,
//! which rs92mod.c solves only with an almanac or ephemeris file given from outside.
use super::sonde::{records, Fix, Frames, Sonde};
use crate::dsp::manchester;
use crate::{sonde_manifest, Kind};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.rs92",
        "RS92 radiosonde",
        "Vaisala RS92 weather balloons: serial, frame and GPS time (no position: it sends raw GPS ranges)",
        "[[400000000, 406000000]]",
        r#"["rs92", "radiosonde", "sonde", "vaisala", "weather balloon"]"#
    ),
    make: |_| Box::new(Sonde::new(Rs92)),
};

// 2A 2A 10 as 8N1 Manchester (0 → 10, 1 → 01), as rs1729's header, and the configuration block's constant 65 10
// after it: "2A 2A 10" alone correlates 0.73 one byte early over the 2A preamble, above the threshold
const RAW_HEADER: &str = "1010011001100110100110100110011001101001101010101001101010011001100110100101100110101010100110101001";
const FRAME_LEN: usize = 240;
const FRAMESTART: usize = 8;
const POS_FRAME_NB: usize = 0x08;
const POS_SONDE_ID: usize = 0x0C;
const POS_GPS_TOW: usize = 0x48;
const LEN_CFG: usize = 2 * 0x10;
const LEN_GPS: usize = 2 * 0x3D;

pub struct Rs92;

fn crc16(b: &[u8]) -> u16 {
    let mut rem = 0xFFFFu16;
    for &x in b {
        rem ^= (x as u16) << 8;
        for _ in 0..8 {
            rem = if rem & 0x8000 != 0 { rem << 1 ^ 0x1021 } else { rem << 1 };
        }
    }
    rem
}

/// A block's CRC (little-endian, right after it) holds.
fn crc_ok(f: &[u8], start: usize, len: usize) -> bool {
    crc16(&f[start..start + len]) == u16::from_le_bytes([f[start + len], f[start + len + 1]])
}

/// One frame → its telemetry, if the configuration block (serial, frame number) passes its CRC.
fn frame(f: &[u8]) -> Option<Fix> {
    if !crc_ok(f, POS_FRAME_NB, LEN_CFG) {
        return None;
    }
    let id = &f[POS_SONDE_ID..POS_SONDE_ID + 8];
    if id.iter().any(|&c| !(0x20..=0x7E).contains(&c)) {
        return None;
    }
    let mut fix = Fix { id: String::from_utf8_lossy(id).into_owned(), frame: Some(u16::from_le_bytes([f[8], f[9]]) as f64), ..Default::default() };
    if crc_ok(f, POS_GPS_TOW, LEN_GPS) {
        let tow = u32::from_le_bytes(f[POS_GPS_TOW..POS_GPS_TOW + 4].try_into().unwrap());
        fix.more.push(("tow", tow as f64 / 1000.0, "s"));
    }
    Some(fix)
}

impl Frames for Rs92 {
    const BAUD: f64 = 4800.0;
    const HEADER: &'static str = RAW_HEADER;
    const LEN: usize = 100 + (FRAME_LEN - FRAMESTART) * 20;
    const BW: f64 = 8e3;
    const THRES: f32 = 0.7;

    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>) {
        let bits: Vec<u8> = manchester(&soft[100..]).iter().map(|v| (*v >= 0.0) as u8).collect();
        let mut f = vec![0x2A, 0x2A, 0x2A, 0x2A, 0x2A, 0x10, 0x65, 0x10];
        // 8N1: start bit, 8 data bits LSB first, stop bit
        f.extend(bits.chunks_exact(10).map(|c| (1..=8).fold(0u8, |v, i| v | c[i] << (i - 1))));
        if let Some(fix) = frame(&f) {
            records(&fix, out);
        }

    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::{chips, fsk_iq};
    use crate::{Meta, Node};

    fn transmitter(n: usize) -> Vec<u8> {
        let mut c = chips(&"10".repeat(50));
        for k in 0..n {
            let mut f = vec![0u8; FRAME_LEN];
            f[..6].copy_from_slice(&[0x2A, 0x2A, 0x2A, 0x2A, 0x2A, 0x10]);
            (f[6], f[7]) = (0x65, 0x10);
            f[8..10].copy_from_slice(&(1000 + k as u16).to_le_bytes());
            f[POS_SONDE_ID..POS_SONDE_ID + 8].copy_from_slice(b"P3340954");
            let crc = crc16(&f[8..8 + LEN_CFG]);
            f[8 + LEN_CFG..10 + LEN_CFG].copy_from_slice(&crc.to_le_bytes());
            (f[0x46], f[0x47]) = (0x67, 0x3D);
            f[0x48..0x4C].copy_from_slice(&(345_600_000u32 + 1000 * k as u32).to_le_bytes());
            let crc = crc16(&f[0x48..0x48 + LEN_GPS]);
            f[0x48 + LEN_GPS..0x4A + LEN_GPS].copy_from_slice(&crc.to_le_bytes());
            for b in f {
                let bits = [0].into_iter().chain((0..8).map(|i| (b >> i) & 1)).chain([1]);
                for bit in bits {
                    c.extend(if bit == 1 { [0, 1] } else { [1, 0] });
                }
            }
        }
        c.extend(chips(&"10".repeat(50)));
        c
    }

    #[test]
    fn header_is_2a_2a_10_65_10() {
        let t = transmitter(1);
        let s: String = t[100 + 60..100 + 160].iter().map(|b| (b'0' + b) as char).collect();
        assert_eq!(s, RAW_HEADER);
    }

    #[test]
    fn radio_to_records() {
        let iq = fsk_iq(&transmitter(3), 4800.0, 96000.0, 2400.0, -900.0, 0.3);
        let mut node = Sonde::new(Rs92);
        let mut recs = vec![];
        for b in iq.chunks(9600) {
            node.push("in", b, Meta { rate: 96000.0, center: 403e6 });
            recs.extend(node.take());
        }
        assert_eq!(recs.len(), 3, "{recs:?}");
        assert!(recs.iter().all(|r| r.0 == "tlm" && r.1["id"] == "P3340954"));
        assert_eq!(recs[2].1["values"]["frame"]["value"], 1002.0);
        assert_eq!(recs[2].1["values"]["tow"]["value"], 345602.0);
    }
}
