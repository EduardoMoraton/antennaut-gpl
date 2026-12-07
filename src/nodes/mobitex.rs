//! dec.mobitex: Mobitex and Mobitex-NX frames (BEESAT, TechnoSat, TUBIN and other TU Berlin satellites).
//!
//! Ported from gr-satellites (https://github.com/daniestevez/gr-satellites): python/components/deframers/
//! mobitex_deframer.py (Copyright 2020 Daniel Estevez, Copyright 2025 Fabian P. Schmidt), python/mobitex_to_datablocks.py
//! and python/mobitex_fec.py (Copyright 2025 Fabian P. Schmidt), SPDX-License-Identifier: GPL-3.0-or-later; with GNU
//! Radio's LFSR (gr-digital lfsr.h) and block interleaver (gr-blocks blockinterleaving.h) that the deframer is built
//! from, GPL-3.0-or-later.
//!
//! Ported: the sync words (Mobitex 0x5765, Mobitex-NX 0x0EF0, up to 3 bit errors, either polarity), the header (two
//! control bytes with their (12,8) FEC byte, callsign and its CRC-16 with up to 2 bit errors corrected, BEESAT-1's
//! header without callsign), the number of blocks from the control byte (32 for BEESAT-9), and each 30-byte block: the
//! additive scrambler (mask 0x22, seed 0x1FF, 9 bits, running over the frame's blocks), the 12×20 block interleaver, 20
//! (12,8) codewords with single-error correction, 18 data bytes and their CRC-16/X.25. Not ported: the TUBiX20 master
//! frame reassembly and the telemetry fields.
use super::afsk::Resampler;
use super::bits::Slicer;
use crate::dsp::FmFront;
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Mobitex::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.mobitex",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: Utility",
  "name": "MOBITEX",
  "help": "Mobitex and Mobitex-NX frames: callsign, control fields and data blocks (BEESAT, TechnoSat, TUBIN)",
  "icon": "network",
  "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}],
  "outputs": [{"id": "out", "type": "messages"}],
  "params": [
    {"id": "baud", "type": "number", "name": "Baud", "unit": "Bd", "default": 4800, "min": 1200, "max": 19200},
    {"id": "variant", "type": "enum", "name": "Variant", "default": "default", "options": [{"id": "default", "name": "Mobitex / Mobitex-NX"}, {"id": "beesat1", "name": "BEESAT-1"}, {"id": "beesat9", "name": "BEESAT-9"}]}
  ],
  "requires": {"tx": "never"},
  "cost": "light",
  "aliases": ["mobitex", "ericsson", "ram mobile data", "gmsk", "8000", "beesat"]
}"#;

const SYNCS: [(u16, &str); 2] = [(0x5765, "mobitex"), (0x0EF0, "nx")];
const BLOCK: usize = 30;
const ROWS: [u16; 4] = [0b1110_1100_1000, 0b1101_0011_0100, 0b1011_1010_0010, 0b0111_0101_0001];

fn syndrome(cw: u16) -> u8 {
    ROWS.iter().enumerate().fold(0, |s, (i, r)| s | (((cw & r).count_ones() & 1) as u8) << (3 - i))
}

/// mobitex_fec.decode: 12-bit codeword → (byte, 0 clean / 1 corrected / 2 uncorrectable)
fn fec(cw: u16) -> (u8, u8) {
    match syndrome(cw) {
        0 => ((cw >> 4) as u8, 0),
        s => match (0..12).find(|&p| syndrome(1 << p) == s) {
            Some(p) => (((cw ^ 1 << p) >> 4) as u8, 1),
            None => ((cw >> 4) as u8, 2),
        },
    }
}

/// CRC-16, polynomial 0x1021, from 0, not reflected (the callsign's)
fn crc_ccitt(d: &[u8]) -> u16 {
    d.iter().fold(0u16, |mut c, &b| {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 { c << 1 ^ 0x1021 } else { c << 1 };
        }
        c
    })
}

/// CRC-16/X.25 (the blocks')
fn crc_x25(d: &[u8]) -> u16 {
    !d.iter().fold(0xFFFFu16, |mut c, &b| {
        c ^= b as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 { c >> 1 ^ 0x8408 } else { c >> 1 };
        }
        c
    })
}

/// Callsign + CRC (8 bytes) with at most 2 bit errors corrected: the CRC is linear, so the syndrome of each single bit
/// error is precomputed and pairs are matched against the received syndrome. As in gr-satellites, the first pair in
/// position order wins: CRC-16's distance is 4, so two errors can be mistaken for two others.
fn fix_callsign(cs: &mut [u8; 8]) -> Option<usize> {
    let syn = |b: &[u8; 8]| crc_ccitt(&b[..6]) ^ u16::from_be_bytes([b[6], b[7]]);
    let s = syn(cs);
    if s == 0 {
        return Some(0);
    }
    let e: Vec<u16> = (0..64)
        .map(|i| {
            let mut b = [0u8; 8];
            b[i / 8] = 1 << (i % 8);
            syn(&b)
        })
        .collect();
    let flip = |cs: &mut [u8; 8], i: usize| cs[i / 8] ^= 1 << (i % 8);
    if let Some(i) = e.iter().position(|&x| x == s) {
        flip(cs, i);
        return Some(1);
    }
    for i in 0..64 {
        if let Some(j) = (i + 1..64).find(|&j| e[i] ^ e[j] == s) {
            flip(cs, i);
            flip(cs, j);
            return Some(2);
        }
    }
    None
}

/// One block: descramble with the frame's running LFSR, de-interleave, FEC, CRC → (18 data bytes, CRC ok, bits fixed).
fn block(raw: &[u8], lfsr: &mut u16) -> (Vec<u8>, bool, usize) {
    let mut bits = [0u8; 240];
    for (i, b) in bits.iter_mut().enumerate() {
        let out = (*lfsr & 1) as u8;
        let nb = (*lfsr & 0x22).count_ones() as u16 & 1;
        *lfsr = (*lfsr >> 1) | nb << 9;
        *b = (raw[i / 8] >> (7 - i % 8) & 1) ^ out;
    }
    let (mut d, mut fixed) = (Vec::with_capacity(20), 0);
    for j in 0..20 {
        let cw = (0..12).fold(0u16, |c, i| c << 1 | bits[i * 20 + j] as u16);
        let (v, st) = fec(cw);
        fixed += (st == 1) as usize;
        d.push(v);
    }
    let ok = crc_x25(&d[..18]) == u16::from_be_bytes([d[18], d[19]]);
    d.truncate(18);
    (d, ok, fixed)
}

/// IQ → FM → a low-pass at 3/4 of the baud rate (without it, noise crossings make the slicer slip bits) → 8 samples per
/// bit → bits. None below 4 samples per bit.
struct Fsk {
    fm: FmFront,
    rs: Resampler,
    sl: Slicer,
    a: Vec<f32>,
    b: Vec<f32>,
}

impl Fsk {
    fn new(rate: f64, baud: f64) -> Option<Self> {
        // a wide IF: satellite Doppler moves the carrier by several kHz
        let bw = 4.0 * baud;
        let fm = FmFront::new(rate, (8.0 * baud).max(bw * 1.25), bw);
        (rate >= 4.0 * baud).then(|| Fsk { rs: Resampler::new(fm.rate, 8.0 * baud, 0.75 * baud), fm, sl: Slicer::new(8.0), a: vec![], b: vec![] })
    }

    fn run(&mut self, x: &[f32], bits: &mut Vec<u8>) {
        self.a.clear();
        self.b.clear();
        self.fm.run(x, &mut self.a);
        self.rs.run(&self.a, &mut self.b);
        self.sl.push(&self.b, bits);
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Variant {
    Default,
    Beesat1,
    Beesat9,
}

struct Cand {
    inv: bool,
    sync: &'static str,
    bits: Vec<u8>,
    need: usize,
}

pub struct Mobitex {
    baud: f64,
    variant: Variant,
    rate: f64,
    fsk: Option<Fsk>,
    bits: Vec<u8>,
    sr: u16,
    cands: Vec<Cand>,
    out: Vec<(String, Value)>,
}

impl Default for Mobitex {
    fn default() -> Self {
        Mobitex { baud: 4800.0, variant: Variant::Default, rate: 0.0, fsk: None, bits: vec![], sr: 0, cands: vec![], out: vec![] }
    }
}

fn bytes(bits: &[u8]) -> Vec<u8> {
    bits.chunks(8).map(|c| c.iter().fold(0u8, |a, &b| a << 1 | b)).collect()
}

impl Mobitex {
    fn hlen(&self) -> usize {
        if self.variant == Variant::Beesat1 {
            3
        } else {
            11
        }
    }

    /// The header is in: correct it and size the frame, or drop the candidate (most are noise).
    fn header(&self, c: &mut Cand) -> bool {
        let h = bytes(&c.bits);
        let (c0, s0) = fec((h[0] as u16) << 4 | (h[2] >> 4) as u16);
        let (_, s1) = fec((h[1] as u16) << 4 | (h[2] & 15) as u16);
        if s0 == 2 || s1 == 2 {
            return false;
        }
        if self.variant != Variant::Beesat1 {
            let mut cs: [u8; 8] = h[3..11].try_into().unwrap();
            if fix_callsign(&mut cs).is_none() || !cs[..6].iter().all(|b| (0x20..0x7F).contains(b)) {
                return false;
            }
        }
        let nb = if self.variant == Variant::Beesat9 { 32 } else { (c0 & 0x1F) as usize + 1 };
        c.need = 8 * (self.hlen() + BLOCK * nb);
        true
    }

    fn frame(&mut self, c: &Cand) {
        let b = bytes(&c.bits);
        let hl = self.hlen();
        let (c0, _) = fec((b[0] as u16) << 4 | (b[2] >> 4) as u16);
        let (c1, _) = fec((b[1] as u16) << 4 | (b[2] & 15) as u16);
        let mut callsign = None;
        if hl == 11 {
            let mut cs: [u8; 8] = b[3..11].try_into().unwrap();
            fix_callsign(&mut cs);
            callsign = Some(String::from_utf8_lossy(&cs[..6]).trim().to_string());
        }
        let mut lfsr = 0x1FF;
        let (mut data, mut ok, mut fixed, mut n) = (String::new(), 0, 0, 0);
        for raw in b[hl..].chunks_exact(BLOCK) {
            let (d, good, f) = block(raw, &mut lfsr);
            data.extend(d.iter().map(|x| format!("{x:02x}")));
            ok += good as usize;
            fixed += f;
            n += 1;
        }
        if ok == 0 {
            return;
        }
        let f = json!({
            "callsign": callsign, "sync": c.sync, "msg_type": c0 >> 5, "blocks": n, "blocks_ok": ok, "fec_fixed": fixed,
            "address": c1 >> 4, "sub_address": (c1 >> 2) & 3, "ack": (c1 >> 1) & 1, "baud_flag": c1 & 1, "data": data,
        });
        let key = callsign.clone().unwrap_or_else(|| "BEESAT-1".into());
        self.out.push(("out".into(), json!({ "schema": "mobitex.frame", "key": key, "ttl_s": 600, "fields": f })));
    }
}

impl Node for Mobitex {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.fsk.is_none() {
            self.rate = meta.rate;
            self.fsk = Fsk::new(meta.rate, self.baud);
        }
        let Some(fsk) = self.fsk.as_mut() else {
            return;
        };
        let mut bits = std::mem::take(&mut self.bits);
        bits.clear();
        fsk.run(x, &mut bits);
        for &b in &bits {
            let mut done = vec![];
            let hb = 8 * self.hlen();
            for c in self.cands.iter_mut() {
                c.bits.push(b ^ c.inv as u8);
            }
            let mut i = 0;
            while i < self.cands.len() {
                let c = &self.cands[i];
                if c.need == 0 && c.bits.len() == hb {
                    let mut c = self.cands.swap_remove(i);
                    if self.header(&mut c) {
                        self.cands.push(c);
                    }
                    continue;
                }
                if c.need > 0 && c.bits.len() >= c.need {
                    done.push(self.cands.swap_remove(i));
                    continue;
                }
                i += 1;
            }
            for c in done {
                self.frame(&c);
            }
            self.sr = self.sr << 1 | b as u16;
            for (s, name) in SYNCS {
                for inv in [false, true] {
                    let want = if inv { !s } else { s };
                    if (self.sr ^ want).count_ones() <= 3 && self.cands.len() < 64 {
                        self.cands.push(Cand { inv, sync: name, bits: Vec::with_capacity(hb), need: 0 });
                    }
                }
            }
        }
        self.bits = bits;
    }

    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }

    fn param(&mut self, id: &str, v: &Value) {
        match id {
            "baud" => {
                self.baud = v.as_f64().filter(|b| (1200.0..=19200.0).contains(b)).unwrap_or(4800.0);
                self.fsk = None;
            }
            "variant" => {
                self.variant = match v.as_str() {
                    Some("beesat1") => Variant::Beesat1,
                    Some("beesat9") => Variant::Beesat9,
                    _ => Variant::Default,
                }
            }
            _ => return,
        }
        self.cands.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::fsk_iq;

    fn enc(b: u8) -> u16 {
        let fecb = ROWS.iter().enumerate().fold(0u16, |f, (i, r)| f | (((b as u16) & (r >> 4)).count_ones() as u16 & 1) << (3 - i));
        (b as u16) << 4 | fecb
    }

    fn push_byte(bits: &mut Vec<u8>, b: u8) {
        bits.extend((0..8).rev().map(|i| b >> i & 1));
    }

    /// A frame as the deframer expects it; `flip`: (block, bit) errors after the scrambler.
    fn frame(sync: u16, callsign: Option<&[u8; 6]>, ctrl: (u8, u8), blocks: &[[u8; 18]], flip: &[(usize, usize)]) -> Vec<u8> {
        // a carrier with bit sync before the frame: the slicer's DC tracking settles on the carrier offset (~64 bits)
        let mut bits = vec![];
        for _ in 0..24 {
            push_byte(&mut bits, 0xCC);
        }
        push_byte(&mut bits, (sync >> 8) as u8);
        push_byte(&mut bits, sync as u8);
        let (a, b) = (enc(ctrl.0), enc(ctrl.1));
        for x in [ctrl.0, ctrl.1, ((a & 15) << 4 | (b & 15)) as u8] {
            push_byte(&mut bits, x);
        }
        if let Some(cs) = callsign {
            for &x in cs.iter().chain(&crc_ccitt(cs).to_be_bytes()) {
                push_byte(&mut bits, x);
            }
        }
        let mut lfsr = 0x1FFu16;
        for (k, d) in blocks.iter().enumerate() {
            let mut p = d.to_vec();
            p.extend(crc_x25(d).to_be_bytes());
            let mut raw = [0u8; 240];
            for (j, &v) in p.iter().enumerate() {
                let cw = enc(v);
                for i in 0..12 {
                    raw[i * 20 + j] = (cw >> (11 - i) & 1) as u8;
                }
            }
            for (i, r) in raw.iter_mut().enumerate() {
                let out = (lfsr & 1) as u8;
                let nb = (lfsr & 0x22).count_ones() as u16 & 1;
                lfsr = (lfsr >> 1) | nb << 9;
                *r ^= out ^ flip.contains(&(k, i)) as u8;
            }
            bits.extend(raw);
        }
        bits.extend([0, 1, 1, 0].repeat(20));
        bits
    }

    fn run(n: &mut Mobitex, iq: &[f32], rate: f64) -> Vec<Value> {
        for b in iq.chunks(8192) {
            n.push("in", b, Meta { rate, center: 435.95e6 });
        }
        n.take().into_iter().map(|r| r.1).collect()
    }

    #[test]
    fn fec_and_crcs() {
        for b in 0..=255u8 {
            let cw = enc(b);
            assert_eq!(fec(cw), (b, 0));
            for p in 0..12 {
                assert_eq!(fec(cw ^ 1 << p), (b, 1));
            }
        }
        assert_eq!(crc_x25(b"123456789"), 0x906E);
        assert_eq!(crc_ccitt(b"123456789"), 0x31C3);
        let mut cs = *b"DP0TBA\0\0";
        cs[6..].copy_from_slice(&crc_ccitt(b"DP0TBA").to_be_bytes());
        let good = cs;
        cs[1] ^= 0x10;
        cs[7] ^= 0x01;
        assert_eq!(fix_callsign(&mut cs), Some(2));
        assert_eq!(cs, good);
    }

    #[test]
    fn radio_to_frames() {
        let blocks: Vec<[u8; 18]> = (0..3u8).map(|k| core::array::from_fn(|i| k * 40 + i as u8)).collect();
        // Mobitex-NX, TechnoSat's callsign with a flipped bit, a bit error in two codewords of block 1
        let mut bits = frame(0x0EF0, Some(b"DP0TBA"), (2 << 5 | 2, 0b0101_10_0_1), &blocks, &[(1, 17), (1, 150)]);
        bits[24 * 8 + 16 + 24 + 22] ^= 1;
        // gr-satellites inverts the soft symbols: a 1 is the lower tone
        let chips: Vec<u8> = bits.iter().map(|b| 1 - b).collect();
        let iq = fsk_iq(&chips, 4800.0, 96000.0, 2400.0, 3100.0, 0.35);
        let r = run(&mut Mobitex::default(), &iq, 96000.0);
        assert_eq!(r.len(), 1, "{r:?}");
        let f = &r[0]["fields"];
        assert_eq!(r[0]["key"], "DP0TBA");
        assert_eq!((f["sync"].as_str(), f["msg_type"].as_u64(), f["blocks"].as_u64(), f["blocks_ok"].as_u64()), (Some("nx"), Some(2), Some(3), Some(3)));
        assert_eq!((f["address"].as_u64(), f["sub_address"].as_u64(), f["baud_flag"].as_u64()), (Some(5), Some(2), Some(1)));
        assert!(f["fec_fixed"].as_u64().unwrap() >= 2);
        assert_eq!(&f["data"].as_str().unwrap()[36..40], "2829");

        // BEESAT-1: classic sync, no callsign, normal polarity, 8000 Bd
        let bits = frame(0x5765, None, (1, 0), &blocks[..2], &[]);
        let iq = fsk_iq(&bits, 8000.0, 96000.0, 4000.0, -1500.0, 0.3);
        let mut n = Mobitex::default();
        n.param("baud", &json!(8000));
        n.param("variant", &json!("beesat1"));
        let r = run(&mut n, &iq, 96000.0);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["key"], "BEESAT-1");
        assert_eq!(r[0]["fields"]["blocks_ok"], 2);
    }
}
