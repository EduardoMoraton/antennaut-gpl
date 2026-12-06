//! dec.wxr301: Weathex WxR-301D radiosondes.
//!
//! Ported from rs1729's RS, weathex/weathex301d.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same file ships in radiosonde_auto_rx (Project Horus, GPL-3.0), whose decode.py
//! runs it at 96 kHz with a 64 kHz IF. Ported: both variants the source knows, listened for at once (4800 baud without
//! whitening, header AA AA AA 2D D4; 5000 baud with PN9 whitening, header AA AA AA C1 94), the 69-byte frames, their
//! xor/sum check, the serial and counter, the GPS frame (latitude, longitude, altitude; its UTC time of day is left out) and auto_rx's
//! condition (the GPS frame and the frame before it agree on serial and counter). The frames carry no date: records
//! have no `at` of their own.
use super::sonde::{records, Fix};
use crate::dsp::{FmFront, Framer};
use crate::{Kind, Meta, Node};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: r#"{"kind": "dec.wxr301", "v": 1, "family": "Operador", "category": "Decoder: Weather and science", "name": "WxR-301D radiosondes", "help": "Weathex WxR-301D weather balloons (both variants): serial, position, height", "icon": "cloud-sun", "impl": "host", "inputs": [{"id": "in", "type": "iq"}], "outputs": [{"id": "tlm", "type": "telemetry"}, {"id": "pos", "type": "position"}], "params": [], "requires": {"hz": [[400000000, 406000000]], "rate_min": 96000, "tx": "never"}, "cost": "light", "aliases": ["wxr-301d", "weathex", "radiosonde", "sonde"]}"#,
    make: |_| Box::new(Wxr::default()),
};

const HEADER: &str = concat!("10101010", "10101010", "10101010", "00101101", "11010100");
const HEADER_PN9: &str = concat!("10101010", "10101010", "10101010", "11000001", "10010100");
const FRAMELEN: usize = 69;
const BW: f64 = 64e3;

const PN9: [u8; 64] = [
    0xFF, 0x87, 0xB8, 0x59, 0xB7, 0xA1, 0xCC, 0x24, 0x57, 0x5E, 0x4B, 0x9C, 0x0E, 0xE9, 0xEA, 0x50, 0x2A, 0xBE, 0xB4, 0x1B, 0xB6, 0xB0, 0x5D, 0xF1, 0xE6, 0x9A, 0xE3, 0x45, 0xFD, 0x2C, 0x53,
    0x18, 0x0C, 0xCA, 0xC9, 0xFB, 0x49, 0x37, 0xE5, 0xA8, 0x51, 0x3B, 0x2F, 0x61, 0xAA, 0x72, 0x18, 0x84, 0x02, 0x23, 0x23, 0xAB, 0x63, 0x89, 0x51, 0xB3, 0xE7, 0x8B, 0x72, 0x90, 0x4C,
    0xE8, 0xFB, 0xC1,
];

fn le(b: &[u8]) -> u32 {
    b.iter().rev().fold(0, |v, &x| v << 8 | x as u32)
}

fn xor8sum(b: &[u8]) -> u16 {
    let (x, s) = b.iter().fold((0u8, 0u8), |(x, s), &v| (x ^ v, s.wrapping_add(v)));
    (x as u16) << 8 | s as u16
}

/// One variant's state: the last frame 1 (serial, counter, check).
#[derive(Default)]
struct Variant {
    f1: Option<(u32, u32)>,
}

impl Variant {
    /// A frame (bytes, whitening already removed) at data offset `ofs`.
    fn frame(&mut self, x: &[u8], ofs: usize, out: &mut Vec<(String, Value)>) {
        let d = &x[ofs..];
        let ok = (d[53] as u16) << 8 | d[54] as u16 == xor8sum(&d[..53]);
        let (sn, cnt) = (le(&d[..4]), le(&d[4..6]));
        match d[6] {
            1 => self.f1 = ok.then_some((sn, cnt)),
            2 => {
                let f1 = self.f1.take();
                let alt = (le(&d[13..16]) >> 4) & 0x7FFFF;
                let lat = (le(&d[15..19]) >> 7) & 0x1FFFFFF;
                let lon = le(&d[19..23]) & 0x3FFFFFF;
                if !ok || (alt == 0 && lat == 0 && lon == 0) || f1 != Some((sn, cnt)) {
                    return;
                }
                let fix = Fix {
                    id: format!("WXR-{sn}"),
                    frame: Some(cnt as f64),
                    lat: Some(lat as f64 / 1e5),
                    lon: Some(lon as f64 / 1e5),
                    alt: Some(alt as f64 / 10.0),
                    ..Default::default()
                };
                records(&fix, out);
            }
            _ => {}
        }
    }
}

#[derive(Default)]
pub struct Wxr {
    rate: f64,
    fm: Option<FmFront>,
    fr: Vec<Framer>,
    v: [Variant; 2],
    f: Vec<f32>,
    frames: Vec<Vec<f32>>,
    out: Vec<(String, Value)>,
}

impl Node for Wxr {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.fm.is_none() {
            if meta.rate < BW {
                return;
            }
            self.rate = meta.rate;
            let fm = FmFront::new(meta.rate, BW * 1.25, BW);
            self.fr = vec![Framer::new(fm.rate / 4800.0, HEADER, 8 * FRAMELEN, 0.8), Framer::new(fm.rate / 5000.0, HEADER_PN9, 8 * FRAMELEN, 0.8)];
            self.fm = Some(fm);
        }
        let Some(fm) = self.fm.as_mut() else { return };
        self.f.clear();
        fm.run(x, &mut self.f);
        for (k, fr) in self.fr.iter_mut().enumerate() {
            fr.push(&self.f, &mut self.frames);
            for s in self.frames.drain(..) {
                let mut b: Vec<u8> = s.chunks_exact(8).map(|c| c.iter().fold(0u8, |v, s| v << 1 | (*s > 0.0) as u8)).collect();
                if k == 1 {
                    for (j, x) in b.iter_mut().enumerate().skip(6) {
                        *x ^= PN9[(j - 6) % 64];
                    }
                }
                self.v[k].frame(&b, if k == 0 { 6 } else { 8 }, &mut self.out);
            }
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::{chips, fsk_iq};

    /// Frames 1 and 2 of one cycle, as bytes on air.
    fn frames(pn9: bool) -> Vec<Vec<u8>> {
        let ofs = if pn9 { 8 } else { 6 };
        let hdr: Vec<u8> = if pn9 { vec![0xAA, 0xAA, 0xAA, 0xC1, 0x94] } else { vec![0xAA, 0xAA, 0xAA, 0x2D, 0xD4] };
        (1..=2u8)
            .map(|id| {
                let mut f = hdr.clone();
                f.resize(FRAMELEN, 0x55);
                let d = &mut f[ofs..];
                d[..4].copy_from_slice(&2_212_345u32.to_le_bytes());
                d[4..6].copy_from_slice(&777u16.to_le_bytes());
                d[6] = id;
                if id == 2 {
                    d[7..10].copy_from_slice(&114_212u32.to_le_bytes()[..3]);
                    // from byte 13: altitude at bit 4, latitude at bit 23, longitude at bit 48
                    let v = 123_456u128 << 4 | 314_159u128 << 23 | 10_168_888u128 << 48;
                    d[13..23].copy_from_slice(&v.to_le_bytes()[..10]);
                }
                let c = xor8sum(&d[..53]);
                (d[53], d[54]) = ((c >> 8) as u8, c as u8);
                if pn9 {
                    for (j, x) in f.iter_mut().enumerate().skip(6) {
                        *x ^= PN9[(j - 6) % 64];
                    }
                }
                f
            })
            .collect()
    }

    fn run(pn9: bool) -> Vec<(String, Value)> {
        let mut c = chips(&"10".repeat(60));
        for f in frames(pn9) {
            c.extend(f.iter().flat_map(|b| (0..8).rev().map(move |i| b >> i & 1)));
            c.extend(chips(&"10".repeat(30)));
        }
        let iq = fsk_iq(&c, if pn9 { 5000.0 } else { 4800.0 }, 96000.0, 12000.0, 2000.0, 0.2);
        let mut node = Wxr::default();
        node.push("in", &iq, Meta { rate: 96000.0, center: 401.1e6 });
        node.take()
    }

    #[test]
    fn both_variants() {
        for pn9 in [false, true] {
            let recs = run(pn9);
            let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
            assert_eq!(pos.len(), 1, "pn9 {pn9}: {recs:?}");
            let p = pos[0];
            assert_eq!(p["id"], "WXR-2212345");
            assert_eq!(p["lat"], 3.14159);
            assert_eq!(p["lon"], 101.68888);
            assert_eq!(p["alt_m"], 12345.6);
            assert!(p.get("at").is_none());
            let t = &recs.iter().find(|r| r.0 == "tlm").unwrap().1;
            assert_eq!(t["values"]["frame"]["value"], 777.0);
        }
    }
}
