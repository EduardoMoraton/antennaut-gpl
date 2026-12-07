//! The DMR receive chain the DMR trunking decoders share (dec.capplus, dec.connectplus, dec.capmax, dec.hytera_xpt) and
//! dec.x2tdma's DMR-like bursts: IQ → FM → root-raised-cosine matched filter → 4FSK bursts found by their sync, and
//! DMR's layer 2: slot type (Golay), BPTC(196,96) with its Hamming rows and columns, the CACH with its TACT and the short
//! LC (BPTC(68,36), CRC-8), the CRC-CCITT of CSBKs and data headers with their masks, and the full LC's Reed-Solomon
//! (12,9) check. Metadata only: no voice is decoded and nothing is decrypted.
//!
//! Ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk), src/main/java/io/github/dsheirer/: module/decode/dmr/
//! sync/DMRSyncPattern.java, message/CACH.java, message/data/SlotType.java, message/type/DataType.java,
//! bptc/BPTC_196_96.java, bptc/BPTC_68_36.java, bptc/BPTCBase.java, message/data/lc/shorty/SLCAssembler.java,
//! message/data/lc/LCMessageFactory.java, message/data/DMRDataMessageFactory.java; edac/Golay24.java, Hamming13.java,
//! Hamming15.java, Hamming17.java, CRCDMR.java and RS_12_9_DMR.java (which SDRTrunk ported from dmrshark's
//! libs/coding/rs-12-9.c, https://github.com/nonoo/dmrshark, GPL-3.0).
//!
//!   Copyright (C) 2014-2026 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//!   under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3
//!   of the License, or (at your option) any later version.
//!
//! Not ported: SDRTrunk's soft-symbol processor and sync detectors (here an RRC matched filter, the sync found by
//! normalised correlation, DC and levels fitted on each sync, and a flywheel through the voice bursts that carry no
//! sync), its soft and turbo BPTC decoders (here single-error Hamming on rows and columns, three passes), its Golay24
//! decoder (here the nearest of the 256 slot types, up to 3 bit errors), RS(12,9) correction and CRC one-bit correction
//! (here checks only), and the inbound (MS) and direct-mode syncs: only what repeaters send is read.
use crate::dsp::FmFront;
use crate::Meta;

pub const BAUD: f64 = 4800.0;
/// SDRTrunk's BASE_STATION_DATA sync; BASE_STATION_VOICE is the same symbols negated.
pub const BS_DATA: u64 = 0xDFF5_7D75_DF5D;
pub const BS_VOICE: u64 = 0x755F_D7DF_75F7;

/// A 48-bit sync → its 24 symbols in units of the outer level: dibit 01 → +1, 00 → +⅓, 10 → −⅓, 11 → −1.
pub fn sync_symbols(s: u64) -> [f32; 24] {
    std::array::from_fn(|k| match (s >> (46 - 2 * k)) & 3 {
        1 => 1.0,
        0 => 1.0 / 3.0,
        2 => -1.0 / 3.0,
        _ => -1.0,
    })
}

/// n bits from `a`, the first the most significant (CorrectedBinaryMessage.getInt).
pub fn u(b: &[u8], a: usize, n: usize) -> u64 {
    b[a..a + n].iter().fold(0, |v, &x| v << 1 | x as u64)
}

/// A root-raised-cosine low-pass (roll-off `alpha`, ±`span` symbols), unity gain at DC.
pub fn rrc(sps: f64, alpha: f64, span: f64) -> Vec<f32> {
    use std::f64::consts::PI;
    let n = (span * sps).ceil() as usize;
    let h: Vec<f64> = (0..=2 * n)
        .map(|i| {
            let t = (i as f64 - n as f64) / sps;
            let q = 1.0 / (4.0 * alpha);
            if t.abs() < 1e-9 {
                1.0 - alpha + 4.0 * alpha / PI
            } else if (t.abs() - q).abs() < 1e-9 {
                alpha / 2f64.sqrt() * ((1.0 + 2.0 / PI) * (PI * q).sin() + (1.0 - 2.0 / PI) * (PI * q).cos())
            } else {
                ((PI * t * (1.0 - alpha)).sin() + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos()) / (PI * t * (1.0 - (4.0 * alpha * t).powi(2)))
            }
        })
        .collect();
    let g: f64 = h.iter().sum();
    h.iter().map(|v| (v / g) as f32).collect()
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Sync {
    /// The data sync of pattern i (in the receiver's polarity).
    Data(usize),
    /// The voice sync (the data sync negated) of pattern i.
    Voice(usize),
    /// No sync where the next burst was due: a voice burst B–F, read on the flywheel.
    None,
}

/// One burst and the CACH before it, as 144 dibits: CACH 0–11, first half 12–65, sync or embedded field 66–89, second
/// half 90–143.
pub struct Burst {
    pub d: [u8; 144],
    pub sync: Sync,
}

impl Burst {
    /// The 288 bits in SDRTrunk's layout: CACH 0–23, info 24–121, slot type 122–131, sync 132–179, slot type 180–189,
    /// info 190–287.
    pub fn bits(&self) -> [u8; 288] {
        std::array::from_fn(|i| (self.d[i / 2] >> (1 - i % 2)) & 1)
    }
}

struct Pat {
    mean: f32,
    pc: [f32; 24],
    pp: f32,
}

#[derive(Clone, Copy)]
struct Lock {
    next: f64,
    dc: f32,
    a: f32,
    fly: u32,
    /// Until a second sync confirms it: where the scan resumes if none comes (a false sync in random symbols).
    from: Option<usize>,
}

const FLY: u32 = 12;

/// IQ → bursts. `invert` reads the symbols negated (X2-TDMA, see x2tdma.rs).
pub struct Rx {
    pats: Vec<Pat>,
    pol: f32,
    rate: f64,
    fm: Option<FmFront>,
    taps: Vec<f32>,
    hist: Vec<f32>,
    at: usize,
    sps: f64,
    f: Vec<f32>,
    y: Vec<f32>,
    scan: usize,
    lock: Option<Lock>,
    /// Seconds of input so far.
    pub t: f64,
}

impl Rx {
    pub fn new(syncs: &[[f32; 24]], invert: bool) -> Self {
        let pats = syncs
            .iter()
            .map(|p| {
                let mean = p.iter().sum::<f32>() / 24.0;
                let pc = std::array::from_fn(|k| p[k] - mean);
                Pat { mean, pc, pp: pc.iter().map(|v| v * v).sum() }
            })
            .collect();
        Rx { pats, pol: if invert { -1.0 } else { 1.0 }, rate: 0.0, fm: None, taps: vec![], hist: vec![], at: 0, sps: 0.0, f: vec![], y: vec![], scan: 0, lock: None, t: 0.0 }
    }

    /// The filtered signal at fractional sample `t` (linear interpolation).
    fn at(&self, t: f64) -> f32 {
        let k = t.max(0.0).floor();
        let (i, fr) = (k as usize, (t - k) as f32);
        let a = self.y.get(i).copied().unwrap_or(0.0);
        let b = self.y.get(i + 1).copied().unwrap_or(a);
        a + fr * (b - a)
    }

    /// Pattern `pi` with its first symbol at `t`: (normalised correlation, DC, the outer level's amplitude, signed).
    fn fit(&self, pi: usize, t: f64) -> (f32, f32, f32) {
        let p = &self.pats[pi];
        let s: [f32; 24] = std::array::from_fn(|k| self.at(t + k as f64 * self.sps));
        let m = s.iter().sum::<f32>() / 24.0;
        let (mut num, mut e) = (0.0, 0.0);
        for k in 0..24 {
            let c = s[k] - m;
            num += p.pc[k] * c;
            e += c * c;
        }
        let a = num / p.pp;
        (num / (p.pp * e).sqrt().max(1e-12), m - a * p.mean, a)
    }

    /// The strongest pattern at sample `n`: (|correlation| with its sign, pattern).
    fn best(&self, n: usize) -> (f32, usize) {
        (0..self.pats.len()).map(|pi| (self.fit(pi, n as f64).0, pi)).fold((0.0, 0), |b, c| if c.0.abs() > b.0.abs() { c } else { b })
    }

    /// The peak of pattern `pi` around sample `n`, to a fraction of a sample (parabola through three correlations).
    fn refine(&self, pi: usize, n: usize) -> f64 {
        if n == 0 {
            return 0.0;
        }
        let c = |k: usize| self.fit(pi, k as f64).0.abs() as f64;
        let (a, b, d) = (c(n - 1), c(n), c(n + 1));
        let den = a - 2.0 * b + d;
        let delta = if den.abs() > 1e-9 { (0.5 * (a - d) / den).clamp(-0.5, 0.5) } else { 0.0 };
        n as f64 + if delta.is_finite() { delta } else { 0.0 }
    }

    fn read(&self, t: f64, dc: f32, a: f32, sync: Sync) -> Burst {
        let g = self.pol / a.abs().max(1e-12);
        let d = std::array::from_fn(|k| {
            let v = (self.at(t + (k as f64 - 66.0) * self.sps) - dc) * g;
            if v > 2.0 / 3.0 {
                1
            } else if v > 0.0 {
                0
            } else if v > -2.0 / 3.0 {
                2
            } else {
                3
            }
        });
        Burst { d, sync }
    }

    fn kind(&self, pi: usize, a: f32) -> Sync {
        if a * self.pol > 0.0 {
            Sync::Data(pi)
        } else {
            Sync::Voice(pi)
        }
    }

    /// The bursts completed by this block (none while the rate is under 4 samples a symbol).
    pub fn push(&mut self, x: &[f32], meta: Meta, out: &mut Vec<Burst>) {
        if !(meta.rate >= 4.0 * BAUD && meta.rate.is_finite()) {
            return;
        }
        if meta.rate != self.rate || self.fm.is_none() {
            let fm = FmFront::new(meta.rate, 48000.0, 14e3);
            self.sps = fm.rate / BAUD;
            self.taps = rrc(self.sps, 0.2, 4.0);
            (self.hist, self.at, self.y, self.scan, self.lock) = (vec![0.0; self.taps.len()], 0, vec![], 0, None);
            (self.rate, self.fm) = (meta.rate, Some(fm));
        }
        self.t += (x.len() / 2) as f64 / meta.rate;
        self.f.clear();
        if let Some(fm) = self.fm.as_mut() {
            fm.run(x, &mut self.f);
        }
        let l = self.taps.len();
        for &v in &self.f {
            self.hist[self.at] = if v.is_finite() { v } else { 0.0 };
            self.at = (self.at + 1) % l;
            let y: f32 = self.taps.iter().enumerate().map(|(k, t)| t * self.hist[(self.at + k) % l]).sum();
            self.y.push(y);
        }
        let s = self.sps;
        let ahead = (79.0 * s).ceil() as usize + 3;
        let back = 66.0 * s;
        loop {
            if let Some(mut lk) = self.lock {
                // the next burst is due 144 symbols on: its sync looked for within ±2 samples
                let lo = (lk.next.round() as i64 - 2).max(1) as usize;
                if lo + 5 + ahead >= self.y.len() {
                    break;
                }
                let (c, n, pi) = (lo..=lo + 4).map(|n| (self.best(n), n)).fold((0.0f32, lo, 0), |b, ((c, pi), n)| if c.abs() > b.0.abs() { (c, n, pi) } else { b });
                if c.abs() >= 0.6 {
                    let t = self.refine(pi, n);
                    let (_, dc, a) = self.fit(pi, t);
                    out.push(self.read(t, dc, a, self.kind(pi, a)));
                    self.lock = Some(Lock { next: t + 144.0 * s, dc, a, fly: 0, from: None });
                } else if let Some(f) = lk.from {
                    (self.lock, self.scan) = (None, f);
                } else if lk.fly < FLY {
                    out.push(self.read(lk.next, lk.dc, lk.a, Sync::None));
                    (lk.next, lk.fly) = (lk.next + 144.0 * s, lk.fly + 1);
                    self.lock = Some(lk);
                } else {
                    (self.lock, self.scan) = (None, lk.next as usize);
                }
                continue;
            }
            let n = self.scan.max(1);
            let w = s.ceil() as usize;
            if n + w + 2 + ahead >= self.y.len() {
                break;
            }
            let (c, _) = self.best(n);
            // negated so that a NaN counts as no sync
            if !(c.abs() >= 0.8) {
                self.scan = n + 1;
                continue;
            }
            let (_, m, pi) = (n..=n + w).map(|m| (self.best(m), m)).fold((0.0f32, n, 0), |b, ((c, pi), m)| if c.abs() > b.0.abs() { (c, m, pi) } else { b });
            let t = self.refine(pi, m);
            let (_, dc, a) = self.fit(pi, t);
            if t >= back {
                out.push(self.read(t, dc, a, self.kind(pi, a)));
            }
            self.lock = Some(Lock { next: t + 144.0 * s, dc, a, fly: 0, from: Some(m + 1) });
        }
        // drop what no burst can still need
        let keep = match self.lock {
            Some(Lock { from: Some(f), .. }) => f as f64 - back - 2.0,
            Some(lk) => lk.next - back - 4.0 * s,
            None => self.scan as f64 - back - 2.0,
        }
        .max(0.0) as usize;
        if keep > 1 << 15 {
            self.y.drain(..keep.min(self.y.len()));
            self.scan = self.scan.saturating_sub(keep);
            if let Some(lk) = self.lock.as_mut() {
                lk.next -= keep as f64;
                lk.from = lk.from.map(|f| f.saturating_sub(keep));
            }
        }
    }
}

// ---------- layer 2 ----------

/// Hamming(15,11,3), (13,9,3) and (17,12,3) as each bit's syndrome contribution (SDRTrunk's CHECKSUMS; ETSI TS 102 361-1
/// Table B.15 and on).
const H15: [u32; 15] = [0x9, 0xD, 0xF, 0xE, 0x7, 0xA, 0x5, 0xB, 0xC, 0x6, 0x3, 0x8, 0x4, 0x2, 0x1];
const H13: [u32; 13] = [0xF, 0xE, 0x7, 0xA, 0x5, 0xB, 0xC, 0x6, 0x3, 0x8, 0x4, 0x2, 0x1];
const H17: [u32; 17] = [0x1B, 0x1F, 0x1D, 0x1C, 0x0E, 0x07, 0x11, 0x1A, 0x0D, 0x14, 0x0A, 0x05, 0x10, 0x08, 0x04, 0x02, 0x01];
/// The CACH's TACT, Hamming(7,4): AT, TC, LCSS and three parity bits (CACH.CHECKSUMS and the parity bits themselves).
const TACT: [u32; 7] = [5, 7, 6, 3, 4, 2, 1];
/// Golay24's data-bit checksums (11 bits), of which the slot type uses data bits 4–11.
const GOLAY: [u32; 12] = [0x63A, 0x31D, 0x7B4, 0x3DA, 0x1ED, 0x6CC, 0x366, 0x1B3, 0x6E3, 0x54B, 0x49F, 0x475];
/// CACH.INTERLEAVE_MATRIX: deinterleaved bit i is sent as bit CACH_MAP[i].
const CACH_MAP: [usize; 24] = [0, 4, 8, 12, 14, 18, 22, 1, 2, 3, 5, 6, 7, 9, 10, 11, 13, 15, 16, 17, 19, 20, 21, 23];

pub const MASK_CSBK: u16 = 0xA5A5;
pub const MASK_MBC: u16 = 0xAAAA;
pub const MASK_DATA: u16 = 0xCCCC;
pub const MASK_LC_HEADER: u8 = 0x96;
pub const MASK_LC_TERMINATOR: u8 = 0x99;

fn syn(w: &[u8], checks: &[u32]) -> u32 {
    w.iter().zip(checks).filter(|(b, _)| **b == 1).fold(0, |s, (_, c)| s ^ c)
}

/// Corrects a single bit error; false when the syndrome is no single bit's.
fn fix(w: &mut [u8], checks: &[u32]) -> bool {
    let s = syn(w, checks);
    if s == 0 {
        return true;
    }
    match checks.iter().position(|&c| c == s) {
        Some(i) => {
            w[i] ^= 1;
            true
        }
        None => false,
    }
}

/// The 20 slot-type bits of colour code and data type `v` (cc << 4 | dt): v, Golay24's 11 checksum bits, overall parity.
pub fn golay20(v: u32) -> u32 {
    let ck = (4..12).filter(|i| v >> (11 - i) & 1 == 1).fold(0, |c, i| c ^ GOLAY[i]);
    let w = (v & 0xFF) << 12 | ck << 1;
    w | (w.count_ones() & 1)
}

/// The slot type of a data burst: (colour code, data type), the nearest codeword within 3 bit errors. The parity bit is
/// left out of the distance.
pub fn slot_type(b: &[u8; 288]) -> Option<(u8, u8)> {
    let got = b[122..132].iter().chain(&b[180..190]).fold(0u32, |v, &x| v << 1 | x as u32);
    let (d, v) = (0..256u32).map(|v| (((golay20(v) ^ got) >> 1).count_ones(), v)).min()?;
    (d <= 3).then_some(((v >> 4) as u8, (v & 15) as u8))
}

/// BPTC(196,96): the burst's 196 info bits deinterleaved (bit x sent as bit 181·x mod 196), the 13×15 matrix corrected
/// row by row (Hamming 15,11) and column by column (Hamming 13,9), and its 96 data bits.
pub fn bptc196(b: &[u8; 288]) -> Option<[u8; 96]> {
    let info: Vec<u8> = b[24..122].iter().chain(&b[190..288]).copied().collect();
    let mut m: [u8; 196] = std::array::from_fn(|x| info[(x * 181) % 196]);
    let ok = |m: &[u8; 196]| (0..13).all(|r| syn(&m[r * 15 + 1..r * 15 + 16], &H15) == 0) && (0..15).all(|c| syn(&std::array::from_fn::<u8, 13, _>(|r| m[r * 15 + c + 1]), &H13) == 0);
    for _ in 0..3 {
        if ok(&m) {
            break;
        }
        for r in 0..13 {
            fix(&mut m[r * 15 + 1..r * 15 + 16], &H15);
        }
        for c in 0..15 {
            let mut w: [u8; 13] = std::array::from_fn(|r| m[r * 15 + c + 1]);
            fix(&mut w, &H13);
            for (r, v) in w.iter().enumerate() {
                m[r * 15 + c + 1] = *v;
            }
        }
    }
    if !ok(&m) {
        return None;
    }
    let mut out = [0u8; 96];
    let idx = (0..9).flat_map(|r| (if r == 0 { 3 } else { 0 }..11).map(move |c| r * 15 + c + 1));
    for (o, i) in out.iter_mut().zip(idx) {
        *o = m[i];
    }
    Some(out)
}

/// CRC-CCITT (x^16 + x^12 + x^5 + 1, from 0), MSB first.
pub fn crc16(b: &[u8]) -> u16 {
    b.iter().fold(0u16, |c, &x| if ((c >> 15) as u8 ^ x) & 1 == 1 { c << 1 ^ 0x1021 } else { c << 1 })
}

/// CRCDMR.correctCCITT80 without the one-bit correction: bits 80–95 hold the CRC of bits 0–79, inverted and masked.
pub fn crc_ok(m: &[u8; 96], mask: u16) -> bool {
    crc16(&m[..80]) ^ 0xFFFF ^ mask == u(m, 80, 16) as u16
}

/// CRC-8 (x^8 + x^2 + x + 1, from 0), MSB first (CRCDMR.crc8).
pub fn crc8(b: &[u8]) -> u8 {
    b.iter().fold(0u8, |c, &x| if ((c >> 7) ^ x) & 1 == 1 { c << 1 ^ 0x07 } else { c << 1 })
}

/// GF(2^8) of x^8 + x^4 + x^3 + x^2 + 1: (α^i for i < 510, log).
const fn gf() -> ([u8; 510], [u8; 256]) {
    let (mut exp, mut log) = ([0u8; 510], [0u8; 256]);
    let (mut x, mut i) = (1u16, 0);
    while i < 510 {
        exp[i] = x as u8;
        if i < 255 {
            log[x as usize] = i as u8;
        }
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x11D;
        }
        i += 1;
    }
    (exp, log)
}
static GF: ([u8; 510], [u8; 256]) = gf();

fn gmul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.0[GF.1[a as usize] as usize + GF.1[b as usize] as usize]
    }
}

/// RS(12,9): the full LC's 9 bytes and 3 parity bytes (each XORed with `mask`) evaluate to 0 at α, α², α³
/// (RS_12_9_DMR's syndromes; its single-symbol correction is not ported).
pub fn rs_ok(lc: &[u8; 96], mask: u8) -> bool {
    let c: [u8; 12] = std::array::from_fn(|i| u(lc, 8 * i, 8) as u8 ^ if i >= 9 { mask } else { 0 });
    (1..=3).all(|j| c.iter().fold(0u8, |s, &x| gmul(s, GF.0[j]) ^ x) == 0)
}

pub struct Cach {
    /// The timeslot of the burst that follows: 1 or 2.
    pub ts: u8,
    /// Link control start/stop: 0 single, 1 first, 2 last, 3 continuation.
    pub lcss: u8,
    pub payload: [u8; 17],
}

/// The CACH ahead of a burst: TACT corrected (Hamming 7,4), and the 17 short LC bits.
pub fn cach(b: &[u8; 288]) -> Option<Cach> {
    let d: [u8; 24] = std::array::from_fn(|i| b[CACH_MAP[i]]);
    let mut t: [u8; 7] = std::array::from_fn(|i| d[i]);
    if !fix(&mut t, &TACT) {
        return None;
    }
    Some(Cach { ts: t[1] + 1, lcss: t[2] << 1 | t[3], payload: std::array::from_fn(|i| d[7 + i]) })
}

/// SLCAssembler: four CACH fragments (first, continuation, continuation, last) → BPTC(68,36) → the 28-bit short LC if
/// its CRC-8 holds.
#[derive(Default)]
pub struct Slc {
    buf: Vec<u8>,
}

impl Slc {
    pub fn reset(&mut self) {
        self.buf.clear();
    }

    pub fn push(&mut self, c: &Cach) -> Option<[u8; 28]> {
        match c.lcss {
            1 => self.buf = c.payload.to_vec(),
            3 if !self.buf.is_empty() && self.buf.len() < 51 => self.buf.extend_from_slice(&c.payload),
            2 if self.buf.len() == 51 => {
                self.buf.extend_from_slice(&c.payload);
                let r = bptc68(&self.buf);
                self.buf.clear();
                return r;
            }
            _ => self.buf.clear(),
        }
        None
    }
}

/// BPTC(68,36): bit i sent as bit 17·i mod 67 (bit 67 as is), 4×17: rows 0–2 Hamming(17,12), row 3 even column parity.
fn bptc68(x: &[u8]) -> Option<[u8; 28]> {
    let mut m = [0u8; 68];
    for (i, &v) in x.iter().enumerate().take(67) {
        m[(i * 17) % 67] = v;
    }
    m[67] = x[67];
    for r in 0..3 {
        if !fix(&mut m[r * 17..r * 17 + 17], &H17) {
            return None;
        }
    }
    if (0..17).any(|c| (0..4).fold(0, |p, r| p ^ m[r * 17 + c]) != 0) {
        return None;
    }
    let p: [u8; 36] = std::array::from_fn(|i| m[(i / 12) * 17 + i % 12]);
    (crc8(&p[..28]) == u(&p, 28, 8) as u8).then(|| std::array::from_fn(|i| p[i]))
}

/// Bits as hex digits, for "raw".
pub fn hex(b: &[u8]) -> String {
    b.chunks(4).map(|c| format!("{:X}", c.iter().fold(0, |v, &x| v << 1 | x))).collect()
}

// ---------- test transmitter ----------

/// Encoders that follow SDRTrunk's framing (the inverse of each step above), and a 4FSK transmitter.
#[cfg(test)]
pub mod tx {
    use super::*;

    pub fn put(b: &mut [u8], a: usize, n: usize, v: u64) {
        for i in 0..n {
            b[a + i] = (v >> (n - 1 - i) & 1) as u8;
        }
    }

    /// 80 bits → 96 with the masked CRC.
    pub fn with_crc(m80: &[u8], mask: u16) -> [u8; 96] {
        let mut m = [0u8; 96];
        m[..80].copy_from_slice(&m80[..80]);
        put(&mut m, 80, 16, (crc16(&m80[..80]) ^ 0xFFFF ^ mask) as u64);
        m
    }

    /// 72 LC bits → 96 with the masked RS(12,9) parity (remainder of c(x)·x³ by (x+α)(x+α²)(x+α³)).
    pub fn with_rs(lc72: &[u8], mask: u8) -> [u8; 96] {
        let g = [1u8, 0x0E, 0x38, 0x40];
        let mut r = [0u8; 3];
        for i in 0..9 {
            let fb = u(lc72, 8 * i, 8) as u8 ^ r[0];
            r = [r[1] ^ gmul(fb, g[1]), r[2] ^ gmul(fb, g[2]), gmul(fb, g[3])];
        }
        let mut m = [0u8; 96];
        m[..72].copy_from_slice(&lc72[..72]);
        for (i, p) in r.iter().enumerate() {
            put(&mut m, 72 + 8 * i, 8, (p ^ mask) as u64);
        }
        m
    }

    fn parity(w: &[u8], checks: &[u32], k: usize) -> u32 {
        syn(&w[..k], &checks[..k])
    }

    /// 96 bits → the 196 interleaved BPTC bits.
    pub fn bptc196(d: &[u8; 96]) -> [u8; 196] {
        let mut m = [0u8; 196];
        let idx = (0..9).flat_map(|r| (if r == 0 { 3 } else { 0 }..11).map(move |c| r * 15 + c + 1));
        for (v, i) in d.iter().zip(idx) {
            m[i] = *v;
        }
        for r in 0..9 {
            let p = parity(&m[r * 15 + 1..r * 15 + 16], &H15, 11);
            put(&mut m, r * 15 + 12, 4, p as u64);
        }
        for c in 0..15 {
            let w: [u8; 9] = std::array::from_fn(|r| m[r * 15 + c + 1]);
            let p = parity(&w, &H13, 9);
            for k in 0..4 {
                m[(9 + k) * 15 + c + 1] = (p >> (3 - k) & 1) as u8;
            }
        }
        std::array::from_fn(|i| m[(0..196).find(|x| (x * 181) % 196 == i).unwrap()])
    }

    /// A 28-bit short LC → four 17-bit CACH payloads.
    pub fn slc(d28: &[u8]) -> [[u8; 17]; 4] {
        let mut p = [0u8; 36];
        p[..28].copy_from_slice(&d28[..28]);
        put(&mut p, 28, 8, crc8(&d28[..28]) as u64);
        let mut m = [0u8; 68];
        for r in 0..3 {
            m[r * 17..r * 17 + 12].copy_from_slice(&p[r * 12..r * 12 + 12]);
            let pr = parity(&m[r * 17..r * 17 + 17], &H17, 12);
            put(&mut m, r * 17 + 12, 5, pr as u64);
        }
        for c in 0..17 {
            m[51 + c] = m[c] ^ m[17 + c] ^ m[34 + c];
        }
        let mut x = [0u8; 68];
        for (i, v) in x.iter_mut().enumerate().take(67) {
            *v = m[(i * 17) % 67];
        }
        x[67] = m[67];
        std::array::from_fn(|f| std::array::from_fn(|i| x[f * 17 + i]))
    }

    /// The 24 CACH bits: TACT (AT 1, the burst's timeslot, LCSS) and a 17-bit payload.
    pub fn cach(ts: u8, lcss: u8, payload: &[u8; 17]) -> [u8; 24] {
        let mut t = [1, ts - 1, lcss >> 1, lcss & 1, 0, 0, 0];
        let p = parity(&t, &TACT, 4);
        put(&mut t, 4, 3, p as u64);
        let mut raw = [0u8; 24];
        for i in 0..24 {
            raw[CACH_MAP[i]] = if i < 7 { t[i] } else { payload[i - 7] };
        }
        raw
    }

    /// A data burst: CACH, the BPTC info around the slot type and the sync.
    pub fn data_burst(cach: &[u8; 24], cc: u8, dt: u8, info: &[u8; 196], sync: u64) -> Vec<u8> {
        let mut b = [0u8; 288];
        b[..24].copy_from_slice(cach);
        b[24..122].copy_from_slice(&info[..98]);
        b[190..288].copy_from_slice(&info[98..]);
        let st = golay20((cc as u32) << 4 | dt as u32);
        put(&mut b, 122, 10, (st >> 10) as u64);
        put(&mut b, 180, 10, (st & 0x3FF) as u64);
        put(&mut b, 132, 48, sync);
        dibits(&b)
    }

    /// A voice burst: CACH, random payload, the voice sync (burst A) or a random embedded field.
    pub fn voice_burst(cach: &[u8; 24], sync: Option<u64>, rng: &mut crate::dsp::Rng) -> Vec<u8> {
        let mut b: [u8; 288] = std::array::from_fn(|_| (rng.next() > 0.5) as u8);
        b[..24].copy_from_slice(cach);
        if let Some(s) = sync {
            put(&mut b, 132, 48, s);
        }
        dibits(&b)
    }

    pub fn dibits(b: &[u8]) -> Vec<u8> {
        b.chunks(2).map(|p| p[0] << 1 | p[1]).collect()
    }

    /// Dibits → 4FSK IQ: ±1944/±648 Hz through an RRC (0.2) filter at `rate` (a multiple of 4800), the carrier `off` Hz
    /// from the centre drifting by `drift` Hz/s, Gaussian noise of RMS `noise` per component; `invert` negates the
    /// deviation.
    pub fn fsk4(d: &[u8], rate: f64, off: f64, drift: f64, noise: f32, invert: bool) -> Vec<f32> {
        let sps = (rate / BAUD).round() as usize;
        let h = rrc(sps as f64, 0.2, 4.0);
        let n = d.len() * sps + h.len();
        let mut f = vec![0f64; n];
        for (k, &x) in d.iter().enumerate() {
            let s = [1.0, 3.0, -1.0, -3.0][x as usize] * if invert { -648.0 } else { 648.0 };
            for (j, t) in h.iter().enumerate() {
                f[k * sps + j] += s * sps as f64 * *t as f64;
            }
        }
        let mut rng = crate::dsp::Rng(4242);
        let mut ph = 0.0f64;
        let mut out = Vec::with_capacity(2 * n);
        for (i, fi) in f.iter().enumerate() {
            let t = i as f64 / rate;
            ph += 2.0 * std::f64::consts::PI * (fi + off + drift * t) / rate;
            out.push(ph.cos() as f32 + noise * rng.gauss());
            out.push(ph.sin() as f32 + noise * rng.gauss());
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::tx::*;
    use super::*;

    #[test]
    fn the_codes_match_sdrtrunks_tables() {
        // CRCDMR.CCITT_80_CHECKSUMS: bit 0 alone → 0xE434, bit 79 alone → 0x1021
        let mut m = [0u8; 80];
        m[0] = 1;
        assert_eq!(crc16(&m), 0xE434);
        let mut m = [0u8; 80];
        m[79] = 1;
        assert_eq!(crc16(&m), 0x1021);
        // RS_12_9_DMR's EXPONENTS_TABLE and LOG_TABLE, and its generator {0x40, 0x38, 0x0e, 0x01}
        assert_eq!((GF.0[8], GF.0[25], GF.1[3], GF.1[0x1D]), (0x1D, 0x03, 25, 8));
        let g = [GF.0[1], GF.0[2], GF.0[3]];
        assert_eq!(g[0] ^ g[1] ^ g[2], 0x0E);
        assert_eq!(gmul(gmul(g[0], g[1]), g[2]), 0x40);
        // BPTC_196_96.BPTC_DEINTERLEAVE starts 0, 181, 166, 151 …
        assert_eq!([1, 2, 3, 14].map(|x| (x * 181) % 196), [181, 166, 151, 182]);
        // every Hamming syndrome table corrects every single error
        for (t, n) in [(&H15[..], 15), (&H13[..], 13), (&H17[..], 17), (&TACT[..], 7)] {
            let mut s: Vec<u32> = t[..n].to_vec();
            s.sort();
            s.dedup();
            assert_eq!(s.len(), n);
        }
    }

    #[test]
    fn layer_two_survives_bit_errors() {
        let mut r = crate::dsp::Rng(9);
        let m80: Vec<u8> = (0..80).map(|_| (r.next() > 0.5) as u8).collect();
        let d = with_crc(&m80, MASK_CSBK);
        let info = super::tx::bptc196(&d);
        let ca = super::tx::cach(2, 1, &[1; 17]);
        let mut b: [u8; 288] = {
            let dib = data_burst(&ca, 7, 3, &info, BS_DATA);
            std::array::from_fn(|i| (dib[i / 2] >> (1 - i % 2)) & 1)
        };
        // three errors in the slot type, one per BPTC row in four rows, one in the CACH's TACT
        for i in [123, 150, 185, 30, 60, 200, 250, 4] {
            b[i] ^= 1;
        }
        assert_eq!(slot_type(&b), Some((7, 3)));
        let got = super::bptc196(&b).unwrap();
        assert_eq!(got, d);
        assert!(crc_ok(&got, MASK_CSBK) && !crc_ok(&got, MASK_DATA));
        let c = super::cach(&b).unwrap();
        assert_eq!((c.ts, c.lcss), (2, 1));
        // RS(12,9) with the header mask, not the terminator's
        let lc = with_rs(&m80[..72], MASK_LC_HEADER);
        assert!(rs_ok(&lc, MASK_LC_HEADER) && !rs_ok(&lc, MASK_LC_TERMINATOR));
        // the short LC over four CACHs
        let s28: Vec<u8> = (0..28).map(|_| (r.next() > 0.5) as u8).collect();
        let fr = super::tx::slc(&s28);
        let mut a = Slc::default();
        let mut out = None;
        for (i, lcss) in [1, 3, 3, 2].into_iter().enumerate() {
            out = a.push(&Cach { ts: 1, lcss, payload: fr[i] });
        }
        assert_eq!(out.map(|o| o.to_vec()), Some(s28));
    }

    #[test]
    fn bursts_come_back_from_noisy_drifting_4fsk() {
        let mut rng = crate::dsp::Rng(5);
        let mut d = vec![];
        let mut want = vec![];
        for k in 0..40 {
            let ca = super::tx::cach(1 + (k % 2) as u8, 0, &[0; 17]);
            let b = if k % 6 == 1 { voice_burst(&ca, Some(BS_VOICE), &mut rng) } else if k % 2 == 1 { voice_burst(&ca, None, &mut rng) } else { voice_burst(&ca, Some(BS_DATA), &mut rng) };
            want.push(b.clone());
            d.extend(b);
        }
        for rate in [48000.0, 96000.0, 240000.0] {
            let iq = fsk4(&d, rate, 900.0, -400.0, 0.2, false);
            let mut rx = Rx::new(&[sync_symbols(BS_DATA)], false);
            let mut got = vec![];
            for blk in iq.chunks(5000) {
                rx.push(blk, Meta { rate, center: 0.0 }, &mut got);
            }
            assert!(got.len() >= 38, "{rate}: {} bursts", got.len());
            // the bursts line up with what was sent, a handful of dibit errors at most
            let first = want.iter().position(|w| w[..] == got[0].d[..] || w.iter().zip(&got[0].d).filter(|(a, b)| a != b).count() < 8).unwrap();
            for (g, w) in got.iter().zip(&want[first..]) {
                let errs = g.d.iter().zip(w).filter(|(a, b)| a != b).count();
                assert!(errs <= 2, "{rate}: {errs} dibit errors");
            }
            assert!(got.iter().any(|b| matches!(b.sync, Sync::Voice(0))) && got.iter().any(|b| b.sync == Sync::None));
        }
    }
}
