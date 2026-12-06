//! dec.lms6: Lockheed Martin LMS6 radiosondes at 403 MHz.
//!
//! Ported from rs1729's RS, demod/mod/lms6Xmod.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same decoder ships in radiosonde_auto_rx (Project Horus, GPL-3.0). Ported: the
//! 4800 baud stream of 260-byte blocks (sync 1ACFFC1D, convolutional code K=7 r=1/2 with the second bit inverted, soft
//! Viterbi), the 223-byte frames inside them (sync 24 54 00 00/05, CRC-16), serial, frame number, GPS time of week,
//! position and velocity. Not ported: the Reed-Solomon RS(255,223) correction of each block (a frame whose CRC fails is
//! dropped instead), the LMS-X variant (4797.8 baud, uncoded) and the 1680 MHz LMS6/MkIIa (another modulation, in
//! RS/mk2a). The frame has no GPS week, so the record's time is when it arrived.
use super::sonde::{records, Fix, Frames, Sonde};
use crate::{sonde_manifest, Kind};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.lms6",
        "LMS6 radiosondes",
        "Lockheed Martin LMS6 (403 MHz) weather balloons: serial, position, height, climb, speed",
        "[[400000000, 406000000]]",
        r#"["lms6", "lockheed", "radiosonde", "sonde"]"#
    ),
    make: |_| Box::new(Sonde::new(Lms6::default())),
};

// sync 58 f3 3f b8 encoded from state 0, as sent: (c0, inv(c1))
const RAW_HEADER: &str = "0101011000001000000111001001011100011010101001110011110100111110";
const POLY_A: u8 = 0x4F; // x^6+x^3+x^2+x+1
const POLY_B: u8 = 0x6D; // x^6+x^5+x^3+x^2+1
/// Code bits from header start to the next header: 4 sync bytes, the 255-byte RS codeword, the next block's 00.
const BLOCK_CHIPS: usize = 260 * 16;
const FRM_LEN: usize = 223;
const OFS: usize = 4;

/// The two code bits for a 7-bit register (newest input in bit 0), as rs1729's vit_code[].
fn code(reg: u8) -> (u8, u8) {
    let p = |poly: u8| (0..7).fold(0, |a, i| a ^ ((poly >> i) & (reg >> i) & 1));
    (p(POLY_A), p(POLY_B))
}

/// Soft Viterbi from state 0 (soft code bits, positive = 1) → the input bits.
fn viterbi(s: &[f32]) -> Vec<u8> {
    let steps = s.len() / 2;
    let mut w = [f32::INFINITY; 64];
    w[0] = 0.0;
    let mut from = vec![[0u8; 64]; steps];
    for t in 0..steps {
        let (r0, r1) = (s[2 * t], s[2 * t + 1]);
        let mut nw = [f32::INFINITY; 64];
        for j in 0..64u8 {
            if w[j as usize].is_infinite() {
                continue;
            }
            for b in 0..2u8 {
                let reg = j << 1 | b;
                let (c0, c1) = code(reg);
                // −correlation: the squared distance less what every path shares
                let m = w[j as usize] - (2.0 * c0 as f32 - 1.0) * r0 - (2.0 * c1 as f32 - 1.0) * r1;
                let n = (reg & 63) as usize;
                if m < nw[n] {
                    nw[n] = m;
                    from[t][n] = j;
                }
            }
        }
        w = nw;
    }
    let mut j = (0..64).min_by(|a, b| w[*a].total_cmp(&w[*b])).unwrap_or(0);
    let mut bits = vec![0u8; steps];
    for t in (0..steps).rev() {
        bits[t] = (j & 1) as u8;
        j = from[t][j] as usize;
    }
    bits
}

fn crc16_0(b: &[u8]) -> u16 {
    let mut rem = 0u16;
    for &x in b {
        rem ^= (x as u16) << 8;
        for _ in 0..8 {
            rem = if rem & 0x8000 != 0 { rem << 1 ^ 0x1021 } else { rem << 1 };
        }
    }
    rem
}

fn be(b: &[u8]) -> i64 {
    b.iter().fold(0, |v, &x| v << 8 | x as i64)
}

/// One 223-byte frame → its fix, if its CRC holds.
fn frame(f: &[u8]) -> Option<Fix> {
    if f[OFS + 1] == 0 || crc16_0(&f[..221]) != be(&f[221..223]) as u16 {
        return None;
    }
    let deg = (1u64 << 30) as f64 / 90.0;
    let v24 = |o: usize| ((be(&f[o..o + 3]) << 40) >> 40) as f64 / 1e3;
    let (ve, vn, vu) = (v24(OFS + 0x1A), v24(OFS + 0x1D), v24(OFS + 0x20));
    let tow = be(&f[OFS + 6..OFS + 10]) as u32;
    let alt = be(&f[OFS + 0x16..OFS + 0x1A]) as i32 as f64 / 1000.0;
    let ok = (-200.0..=60000.0).contains(&alt);
    Some(Fix {
        id: format!("LMS6-{}", be(&f[OFS..OFS + 4]) & 0xFF_FFFF),
        frame: Some(be(&f[OFS + 4..OFS + 6]) as f64),
        lat: ok.then(|| be(&f[OFS + 0x0E..OFS + 0x12]) as i32 as f64 / deg),
        lon: ok.then(|| be(&f[OFS + 0x12..OFS + 0x16]) as i32 as f64 / deg),
        alt: ok.then_some(alt),
        speed: Some(ve.hypot(vn)),
        heading: Some(ve.atan2(vn).to_degrees().rem_euclid(360.0)),
        climb: Some(vu),
        more: vec![("tow", tow as f64 / 1000.0, "s")],
        ..Default::default()
    })
}

/// rs1729's frame state carries over blocks: a frame starts anywhere in a block's 223 data bytes and runs into the next.
#[derive(Default)]
pub struct Lms6 {
    frame: Vec<u8>,
}

impl Lms6 {
    /// One block's bytes (rs1729's block_bytes: 00 58 f3 3f b8, 255-byte codeword) → frames.
    fn block(&mut self, b: &[u8], out: &mut Vec<(String, Value)>) {
        let mut p = 5;
        while p < 5 + FRM_LEN {
            if self.frame.is_empty() {
                let sync = b[p..p + 3] == [0x24, 0x54, 0x00] && (b[p + 3] == 0x00 || b[p + 3] == 0x05);
                if !sync {
                    p += 1;
                    continue;
                }
            }
            self.frame.push(b[p]);
            p += 1;
            if self.frame.len() == FRM_LEN {
                if let Some(fix) = frame(&self.frame) {
                    records(&fix, out);
                }
                self.frame.clear();
            }
        }
    }
}

impl Frames for Lms6 {
    const BAUD: f64 = 4800.0;
    const HEADER: &'static str = RAW_HEADER;
    const LEN: usize = BLOCK_CHIPS;
    const BW: f64 = 16e3;
    const THRES: f32 = 0.65;

    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>) {
        // undo the inverted second code bit (the header starts on a pair)
        let s: Vec<f32> = soft.iter().enumerate().map(|(i, v)| if i % 2 == 1 { -v } else { *v }).collect();
        let bits = viterbi(&s);
        let mut b = vec![0u8];
        b.extend(bits.chunks_exact(8).map(|c| c.iter().enumerate().fold(0u8, |v, (i, x)| v | x << i)));
        self.block(&b, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::fsk_iq;
    use crate::{Meta, Node};

    /// rs1729's encoder side: bytes LSB first through the K=7 code from state 0, the second bit inverted.
    fn encode(bytes: &[u8]) -> Vec<u8> {
        let mut reg = 0u8;
        let mut out = vec![];
        for b in bytes {
            for i in 0..8 {
                reg = (reg << 1 | (b >> i) & 1) & 0x7F;
                let (c0, c1) = code(reg);
                out.extend([c0, c1 ^ 1]);
            }
        }
        out
    }

    #[test]
    fn code_matches_rs1729s_sync_bits() {
        // blk_syncbits of lms6Xmod.c: 00 58 f3 3f b8 encoded, (c0, c1)
        let want = "0000000000000000000000110101110101001001110000100100111111110010".to_owned() + "0110100001101011";
        let got: String = encode(&[0x00, 0x58, 0xf3, 0x3f, 0xb8]).iter().enumerate().map(|(i, c)| (b'0' + (c ^ (i % 2) as u8)) as char).collect();
        assert_eq!(got, want);
        let hdr: String = encode(&[0x00, 0x58, 0xf3, 0x3f, 0xb8])[16..].iter().map(|c| (b'0' + c) as char).collect();
        assert_eq!(hdr, RAW_HEADER);
    }

    fn lms6_frame(k: u16) -> Vec<u8> {
        let mut f = vec![0u8; FRM_LEN];
        f[..4].copy_from_slice(&[0x24, 0x54, 0x00, 0x00]);
        f[OFS..OFS + 4].copy_from_slice(&0x007A_1234u32.to_be_bytes());
        f[OFS + 4..OFS + 6].copy_from_slice(&(500 + k).to_be_bytes());
        f[OFS + 6..OFS + 10].copy_from_slice(&(200_000_000u32 + 1000 * k as u32).to_be_bytes());
        let deg = (1u64 << 30) as f64 / 90.0;
        f[OFS + 0x0E..OFS + 0x12].copy_from_slice(&((37.25 * deg) as i32).to_be_bytes());
        f[OFS + 0x12..OFS + 0x16].copy_from_slice(&((-122.5 * deg) as i32).to_be_bytes());
        f[OFS + 0x16..OFS + 0x1A].copy_from_slice(&8_765_432i32.to_be_bytes());
        f[OFS + 0x1A..OFS + 0x1D].copy_from_slice(&(-3000i32).to_be_bytes()[1..]);
        f[OFS + 0x1D..OFS + 0x20].copy_from_slice(&4000i32.to_be_bytes()[1..]);
        f[OFS + 0x20..OFS + 0x23].copy_from_slice(&5500i32.to_be_bytes()[1..]);
        let crc = crc16_0(&f[..221]);
        f[221..223].copy_from_slice(&crc.to_be_bytes());
        f
    }

    /// Frames as a byte stream cut into blocks (sync, 223 data bytes, 32 parity bytes left zero), then coded.
    fn transmitter(frames: usize, blocks: usize) -> Vec<u8> {
        let mut data: Vec<u8> = vec![0x55; 40];
        for k in 0..frames {
            data.extend(lms6_frame(k as u16));
            data.extend(vec![0xAA; 20]);
        }
        let mut bytes = vec![];
        for blk in 0..blocks {
            bytes.extend([0x00, 0x58, 0xf3, 0x3f, 0xb8]);
            bytes.extend((0..FRM_LEN).map(|i| *data.get(blk * FRM_LEN + i).unwrap_or(&0x55)));
            bytes.extend([0u8; 32]);
        }
        bytes.push(0);
        let mut c: Vec<u8> = (0..400).map(|i| (i % 2) as u8).collect();
        c.extend(encode(&bytes));
        c.extend((0..400).map(|i| (i % 2) as u8));
        c
    }

    #[test]
    fn radio_to_records() {
        let iq = fsk_iq(&transmitter(3, 4), 4800.0, 96000.0, 2200.0, 600.0, 0.35);
        let mut node = Sonde::new(Lms6::default());
        let mut recs = vec![];
        for b in iq.chunks(9600) {
            node.push("in", b, Meta { rate: 96000.0, center: 403e6 });
            recs.extend(node.take());
        }
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 3, "{recs:?}");
        let p = pos[2];
        assert_eq!(p["id"], "LMS6-8000052");
        assert!((p["lat"].as_f64().unwrap() - 37.25).abs() < 1e-6 && (p["lon"].as_f64().unwrap() + 122.5).abs() < 1e-6);
        assert_eq!(p["alt_m"], 8765.432);
        assert_eq!(p["speed"], 5.0);
        let t = &recs.iter().rev().find(|r| r.0 == "tlm").unwrap().1["values"];
        assert_eq!(t["climb"]["value"], 5.5);
        assert_eq!(t["frame"]["value"], 502.0);
        assert_eq!(t["tow"]["value"], 200002.0);
    }
}
