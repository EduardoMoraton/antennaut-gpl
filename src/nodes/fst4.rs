//! dec.fst4: FST4 and FST4W (the WSPR-like beacon mode) from USB audio, one T/R period of 15 s to 30 min on the UTC
//! clock.
//!
//! Ported from WSJT-X (https://sourceforge.net/projects/wsjt/, mirror https://github.com/WSJTX/wsjtx): lib/fst4_decode.f90
//! (get_candidates_fst4, fst4_downsample, fst4_sync_search, sync_fst4, the decode loop), lib/fst4/genfst4.f90 (frame,
//! sync words, Gray map, the scrambling vector), get_fst4_bitmetrics.f90, fst4_baseline.f90, get_crc24.f90,
//! decode240_101.f90 / decode240_74.f90 (the LDPC decoder in wsjt.rs), ldpc_240_101_parity.f90,
//! ldpc_240_101_generator.f90, ldpc_240_74_parity.f90, ldpc_240_74_generator.f90 (the tables below).
//!
//! Copyright (C) 2001-2024 Joseph H Taylor, Jr, K1JT, and the WSJT Development Group (FST4: K1JT and Steven J. Franke,
//! K9AN). This program is free software: you can redistribute it and/or modify it under the terms of the GNU General
//! Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
//! later version.
//!
//! Changes: the slot is mixed down to a complex baseband around 1500 Hz first (WSJT-X keeps 12 kHz audio), so a 30-minute
//! slot fits in memory; FST4 searches 1500 ± 1350 Hz (less from 300 s on), FST4W 1500 ± 100 Hz as
//! WSJT-X's default. No noise blanker, no a-priori passes (they need "my call"), no Keff=50 pass of FST4W (it needs
//! WSJT-X's file of calls heard before), no Doppler spread; S/N from the symbol powers. OSD to order 2 (WSJT-X: 3).
use super::pack77::{unpack77, Hashes, Msg};
use super::wsjt::{bits_of, c, crc_bits, db, normalize, smooth, Fft, Ldpc, Slots, C, FS};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Fst4::new(60, false)) };

const MANIFEST: &str = r#"{"kind": "dec.fst4", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "FST4 / FST4W",
  "help": "FST4 and FST4W (LF and MF; FST4W is a beacon like WSPR) from USB audio around 1500 Hz, each period on the UTC clock. Needs the clock right to 1 s",
  "icon": "radio-tower", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}],
  "params": [{"id": "period", "type": "enum", "name": "Period", "unit": "s", "default": "60", "options": [{"id": "15", "name": "15"}, {"id": "30", "name": "30"}, {"id": "60", "name": "60"}, {"id": "120", "name": "120"}, {"id": "300", "name": "300"}, {"id": "900", "name": "900"}, {"id": "1800", "name": "1800"}]}, {"id": "beacon", "type": "bool", "name": "FST4W beacon", "default": false}],
  "requires": {"tx": "never"}, "cost": "medium", "aliases": ["fst4", "fst4w", "lf", "mf", "wsjt"]}"#;

const NN: usize = 160;
const NSS: usize = 40; // samples per symbol after the per-candidate downsampling
const SYNC1: [usize; 8] = [0, 1, 3, 2, 1, 0, 2, 3];
const SYNC2: [usize; 8] = [2, 3, 1, 0, 3, 2, 0, 1];
const GRAY: [usize; 4] = [0, 1, 3, 2];
#[rustfmt::skip]
const RVEC: [u8; 77] = [0,1,0,0,1,0,1,0,0,1,0,1,1,1,1,0,1,0,0,0,1,0,0,1,1,0,1,1,0,1,0,0,1,0,1,1,0,0,0,0,1,0,0,0,1,0,1,0,0,1,1,1,1,0,0,1,0,1,
    0,1,0,1,0,1,1,0,1,1,1,1,1,0,0,0,1,0,1];
const POLY24: u32 = 0x00065b; // 0x100065b without its top bit
const F_MIX: f64 = 1500.0;

fn nsps_of(period: u32) -> usize {
    match period {
        15 => 720,
        30 => 1680,
        120 => 8200,
        300 => 21504,
        900 => 66560,
        1800 => 134400,
        _ => 3888,
    }
}

fn l101() -> &'static Ldpc {
    static L: OnceLock<Ldpc> = OnceLock::new();
    L.get_or_init(|| Ldpc::new(240, 101, &L101_NM, &L101_GEN))
}
fn l74() -> &'static Ldpc {
    static L: OnceLock<Ldpc> = OnceLock::new();
    L.get_or_init(|| Ldpc::new(240, 74, &L74_NM, &L74_GEN))
}

/// The slot geometry of a period and mode.
#[derive(Clone, Copy)]
struct Geo {
    nsps: usize,
    baud: f64,
    hw: f64,
    d: usize,
    c: usize,
}

impl Geo {
    fn new(period: u32, beacon: bool) -> Geo {
        let nsps = nsps_of(period);
        let baud = FS / nsps as f64;
        let hw = if beacon { 100.0 } else { (300_000.0 / period as f64).min(1350.0) };
        let need = 2.0 * (hw + 100.0 + 3.0 * baud) / 0.86;
        let d = (1..=nsps.min(400)).rev().find(|&d| nsps % d == 0 && FS / d as f64 >= need).unwrap_or(1);
        Geo { nsps, baud, hw, d, c: smooth((period as f64 * FS / nsps as f64).ceil() as usize) }
    }
    fn nfft1(&self) -> usize {
        self.nsps / self.d * self.c
    }
}

struct Fst4 {
    period: u32,
    beacon: bool,
    slots: Slots,
    hashes: Hashes,
    out: Vec<(String, Value)>,
}

impl Fst4 {
    fn new(period: u32, beacon: bool) -> Fst4 {
        let g = Geo::new(period, beacon);
        Fst4 { period, beacon, slots: Slots::baseband(period as f64, 1.0, F_MIX, g.d), hashes: Hashes::default(), out: vec![] }
    }
}

impl Node for Fst4 {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        let (period, beacon, h, out) = (self.period, self.beacon, &mut self.hashes, &mut self.out);
        self.slots.push(x, meta, &mut |buf, at| {
            for d in decode(buf, period, beacon, h) {
                out.push(("out".into(), d.record(if beacon { "fst4w" } else { "fst4" }, at)));
            }
        });
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        let (mut p, mut b) = (self.period, self.beacon);
        match id {
            "period" => p = v.as_u64().or_else(|| v.as_str().and_then(|s| s.parse().ok())).filter(|p| [15, 30, 60, 120, 300, 900, 1800].contains(p)).unwrap_or(60) as u32,
            "beacon" => b = v.as_bool().unwrap_or(false),
            _ => return,
        }
        if (p, b) != (self.period, self.beacon) {
            *self = Fst4::new(p, b);
        }
    }
    fn clock(&mut self, ms: f64) {
        self.slots.clock(ms);
    }
}

pub struct Decode {
    pub msg: Msg,
    pub snr: i32,
    pub dt: f64,
    pub freq: f64,
}

impl Decode {
    /// A `messages` record like Antennaut's FT8 ones; `at` = the slot's start.
    pub fn record(&self, schema: &str, at: f64) -> Value {
        let mut f = self.msg.to_json();
        f["snr"] = json!(self.snr);
        f["dt"] = json!((self.dt * 10.0).round() / 10.0);
        f["freq"] = json!(self.freq.round());
        let key = f["de"].as_str().unwrap_or(&self.msg.text).to_string();
        json!({ "schema": schema, "key": key, "at": at, "fields": f, "ttl_s": 300 })
    }
}

/// pctile: the `pct` percentile of `x`.
pub fn pctile(x: &[f32], pct: usize) -> f32 {
    let mut t = x.to_vec();
    t.sort_by(f32::total_cmp);
    t.get(((t.len() * pct + 50) / 100).clamp(1, t.len().max(1)) - 1).copied().unwrap_or(0.0)
}

/// fst4_baseline: a quadratic (in dB) through the lowest 30 % of each of 8 segments of `s[a..=b]`, plus 0.2 dB.
fn baseline(s: &[f32], a: usize, b: usize) -> Vec<f32> {
    let mut base = vec![1f32; s.len()];
    if b <= a + 16 {
        return base;
    }
    let sw: Vec<f32> = s.iter().map(|v| 10.0 * v.max(1e-30).log10()).collect();
    let nlen = (b - a + 1) / 8;
    let mid = (a + b) as f64 / 2.0;
    let (mut xs, mut ys) = (vec![], vec![]);
    for n in 0..8 {
        let ja = a + n * nlen;
        let seg = &sw[ja..ja + nlen];
        let lo = pctile(seg, 30);
        for (i, &v) in seg.iter().enumerate() {
            if v <= lo && xs.len() < 1000 {
                xs.push((ja + i) as f64 - mid);
                ys.push(v as f64);
            }
        }
    }
    // least squares y = a0 + a1·x + a2·x² (polyfit, mode 0)
    let mut m = [[0f64; 4]; 3];
    for (&x, &y) in xs.iter().zip(&ys) {
        let p = [1.0, x, x * x];
        for r in 0..3 {
            for cc in 0..3 {
                m[r][cc] += p[r] * p[cc];
            }
            m[r][3] += p[r] * y;
        }
    }
    for col in 0..3 {
        let piv = (col..3).max_by(|&i, &j| m[i][col].abs().total_cmp(&m[j][col].abs())).unwrap_or(col);
        m.swap(col, piv);
        if m[col][col].abs() < 1e-12 {
            return base;
        }
        for r in 0..3 {
            if r != col {
                let f = m[r][col] / m[col][col];
                for cc in col..4 {
                    m[r][cc] -= f * m[col][cc];
                }
            }
        }
    }
    let k: Vec<f64> = (0..3).map(|i| m[i][3] / m[i][i]).collect();
    for (i, v) in base.iter_mut().enumerate().take(b + 1).skip(a) {
        let t = i as f64 - mid;
        *v = 10f64.powf((k[0] + t * (k[1] + t * k[2]) + 0.2) / 10.0) as f32;
    }
    base
}

/// The candidates: (centre frequency in baseband Hz, sync strength, baseline) by get_candidates_fst4's CLEAN search of
/// the 4-tone correlation of a half-baud spectrum.
fn candidates(big: &[C], g: &Geo, minsync: f32) -> Vec<(f64, f32, f32)> {
    let n1 = big.len() as isize;
    let df2 = g.baud / 2.0;
    let r = g.c as f64 / 2.0; // big-FFT bins per df2
    let ndh = (g.c / 2 / 2) as isize;
    let inb = ((g.hw + 100.0) / df2) as isize;
    let ib = (g.hw / df2) as isize;
    let len = (2 * inb + 1) as usize;
    // s[i + inb]: power around baseband i·df2
    let s: Vec<f32> = (-inb..=inb)
        .map(|i| {
            let j0 = (i as f64 * r).round() as isize;
            (j0 - ndh..=j0 + ndh).map(|j| big[j.rem_euclid(n1) as usize].norm() as f32).sum()
        })
        .collect();
    let mut s2 = vec![0f32; len];
    for i in 3..len.saturating_sub(3) {
        s2[i] = s[i - 3] + s[i - 1] + s[i + 1] + s[i + 3];
    }
    if len < 40 {
        return vec![];
    }
    let base = baseline(&s2, 6, len - 7);
    for (v, b) in s2.iter_mut().zip(&base) {
        *v /= b.max(1e-30);
    }
    let (ia, ibb) = ((inb - ib).max(6) as usize, ((inb + ib) as usize).min(len - 7));
    let xdb = [0.25, 0.5, 0.75, 1.0, 0.75, 0.5, 0.25];
    let mut out = vec![];
    while out.len() < 200 && ia < ibb {
        let (ip, &pv) = s2[ia..=ibb].iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap();
        let ip = ia + ip;
        if pv < minsync || !pv.is_finite() {
            break;
        }
        for (i, x) in xdb.iter().enumerate() {
            let k = ip as isize + 2 * (i as isize - 3);
            if k >= ia as isize && k <= ibb as isize {
                s2[k as usize] = (s2[k as usize] - 0.9 * pv * x).max(0.0);
            }
        }
        out.push(((ip as isize - inb) as f64 * df2, pv, base[ip]));
    }
    out
}

/// fst4_downsample: the bins around `f0` (baseband Hz) → complex samples at NSS per symbol from the slot start.
fn downsample(big: &[C], g: &Geo, f0: f64, ifft: &Fft) -> Vec<C> {
    let n1 = big.len() as isize;
    let n2 = NSS * g.c;
    let df = g.baud / g.c as f64;
    let i0 = (f0 / df).round() as isize;
    let nbw = (1.3 * 4.0 * g.baud / 2.0 / df).round() as usize;
    let mut c1 = vec![C::default(); n2];
    c1[0] = big[i0.rem_euclid(n1) as usize];
    for i in 1..=nbw.min(n2 / 2 - 1) {
        c1[i] = big[(i0 + i as isize).rem_euclid(n1) as usize];
        c1[n2 - i] = big[(i0 - i as isize).rem_euclid(n1) as usize];
    }
    ifft.run(&mut c1, true);
    let k = 1.0 / n2 as f64;
    c1.iter_mut().for_each(|v| *v = v.scale(k));
    c1
}

/// sync_fst4 with nsyncoh = 8: each 8-symbol sync word correlated coherently, at `i0` and `fc` Hz.
fn sync(cd: &[C], i0: isize, t1: &[C], t2: &[C]) -> f32 {
    let nz = t1.len();
    let at = |base: isize, t: &[C]| -> f32 {
        let mut z = C::default();
        for (k, w) in t.iter().enumerate() {
            let i = base + k as isize;
            if i >= 0 && (i as usize) < cd.len() {
                z = z + cd[i as usize] * w.conj();
            }
        }
        (z.abs() / nz as f64) as f32
    };
    let n = NSS as isize;
    at(i0, t1) + at(i0 + 38 * n, t2) + at(i0 + 76 * n, t1) + at(i0 + 114 * n, t2) + at(i0 + 152 * n, t1)
}

fn sync_templates(fc: f64, fs2: f64) -> (Vec<C>, Vec<C>) {
    let mk = |w: &[usize; 8]| {
        let mut ph = 0f64;
        let mut v = Vec::with_capacity(8 * NSS);
        for &t in w {
            let dphi = 2.0 * PI * (t as f64 - 1.5) / NSS as f64 + 2.0 * PI * fc / fs2;
            for _ in 0..NSS {
                v.push(C::expj(ph));
                ph = (ph + dphi) % (2.0 * PI);
            }
        }
        v
    };
    (mk(&SYNC1), mk(&SYNC2))
}

/// fst4_sync_search: coarse (±1.2 baud by 0.1, start every 4 samples over 0-3 s) then fine (±0.14 baud by 0.02, ±4).
fn sync_search(cd: &[C], fs2: f64, baud: f64) -> (f32, f64, isize) {
    let nspsec = fs2 as isize;
    let (is0, ishw) = ((1.5 * nspsec as f64) as isize, (1.5 * nspsec as f64) as isize);
    let mut best = (-1f32, 0f64, 0isize);
    for f in -12..=12 {
        let fc = 0.1 * baud * f as f64;
        let (t1, t2) = sync_templates(fc, fs2);
        let mut i = (is0 - ishw).max(1);
        while i <= is0 + ishw {
            let s = sync(cd, i, &t1, &t2);
            if s > best.0 {
                best = (s, fc, i);
            }
            i += 4;
        }
    }
    let (fc1, is1) = (best.1, best.2);
    for f in -7..=7 {
        let fc = fc1 + 0.02 * baud * f as f64;
        let (t1, t2) = sync_templates(fc, fs2);
        for i in (is1 - 4).max(1)..=is1 + 4 {
            let s = sync(cd, i, &t1, &t2);
            if s > best.0 {
                best = (s, fc, i);
            }
        }
    }
    best
}

/// get_fst4_bitmetrics: soft bits from 1-, 2-, 4- and 8-symbol noncoherent sequences (320 × 4), and the symbol
/// powers; None when the sync symbols do not read.
fn bitmetrics(cd: &[C]) -> Option<(Vec<[f32; 4]>, Vec<[f32; 4]>)> {
    let ci: Vec<Vec<C>> = (0..4).map(|t| (0..NSS).map(|j| C::expj(2.0 * PI * (t as f64 - 1.5) * j as f64 / NSS as f64)).collect()).collect();
    let mut cs = vec![[C::default(); 4]; NN];
    let mut s4 = vec![[0f32; 4]; NN];
    for k in 0..NN {
        for t in 0..4 {
            let mut z = C::default();
            for j in 0..NSS {
                z = z + cd[k * NSS + j] * ci[t][j].conj();
            }
            cs[k][t] = z;
            s4[k][t] = z.norm() as f32;
        }
    }
    let argmax = |v: &[f32; 4]| (0..4).max_by(|&a, &b| v[a].total_cmp(&v[b])).unwrap_or(0);
    let mut nsync = 0;
    for k in 0..8 {
        for (off, w) in [(0, &SYNC1), (38, &SYNC2), (76, &SYNC1), (114, &SYNC2), (152, &SYNC1)] {
            nsync += (argmax(&s4[k + off]) == w[k]) as usize;
        }
    }
    if nsync < 16 {
        return None;
    }
    let mut bm = vec![[0f32; 4]; 2 * NN];
    // max over indices with bit `b` (of `nb` bits) set minus max over those without
    let metric = |s: &[f32], nb: usize, out: &mut [[f32; 4]], ipt: usize, col: usize| {
        let mut hi = vec![f32::MIN; nb];
        let mut lo = vec![f32::MIN; nb];
        for (i, &v) in s.iter().enumerate() {
            for (ib, (h, l)) in hi.iter_mut().zip(lo.iter_mut()).enumerate() {
                if i >> (nb - 1 - ib) & 1 == 1 {
                    *h = h.max(v);
                } else {
                    *l = l.max(v);
                }
            }
        }
        for ib in 0..nb {
            if let Some(o) = out.get_mut(ipt + ib) {
                o[col] = hi[ib] - lo[ib];
            }
        }
    };
    for k in (0..NN).step_by(8) {
        let c1: Vec<[C; 4]> = (0..8).map(|m| [0, 1, 2, 3].map(|n| cs[k + m][GRAY[n]])).collect();
        for m in 0..8 {
            let s: Vec<f32> = c1[m].iter().map(|z| z.abs() as f32).collect();
            metric(&s, 2, &mut bm, 2 * (k + m), 0);
        }
        // consecutive symbols' phases differ by π (tones at -1.5…1.5 baud), hence the minus
        let c2: Vec<Vec<C>> = (0..4).map(|m| (0..16).map(|is| c1[2 * m][is / 4] - c1[2 * m + 1][is % 4]).collect()).collect();
        for m in 0..4 {
            let s: Vec<f32> = c2[m].iter().map(|z| z.abs() as f32).collect();
            metric(&s, 4, &mut bm, 2 * k + 4 * m, 1);
        }
        let c4: Vec<Vec<C>> = (0..2).map(|m| (0..256).map(|is| c2[2 * m][is / 16] + c2[2 * m + 1][is % 16]).collect()).collect();
        for m in 0..2 {
            let s: Vec<f32> = c4[m].iter().map(|z| z.abs() as f32).collect();
            metric(&s, 8, &mut bm, 2 * k + 8 * m, 2);
        }
        let mut s = vec![0f32; 65536];
        for i in 0..256 {
            for j in 0..256 {
                s[i * 256 + j] = (c4[0][i] + c4[1][j]).abs() as f32;
            }
        }
        metric(&s, 16, &mut bm, 2 * k, 3);
    }
    let pat1 = [0, 0, 0, 1, 1, 0, 1, 1, 0, 1, 0, 0, 1, 1, 1, 0];
    let pat2 = [1, 1, 1, 0, 0, 1, 0, 0, 1, 0, 1, 1, 0, 0, 0, 1];
    let mut q = 0;
    for (a, p) in [(0, &pat1), (76, &pat2), (152, &pat1), (228, &pat2), (304, &pat1)] {
        q += (0..16).filter(|&i| (bm[a + i][0] >= 0.0) as u8 == p[i]).count();
    }
    if q < 46 {
        return None;
    }
    for col in 0..4 {
        let mut v: Vec<f32> = bm.iter().map(|b| b[col]).collect();
        normalize(&mut v);
        for (b, x) in bm.iter_mut().zip(v) {
            b[col] = 2.83 * x;
        }
    }
    Some((bm, s4))
}

/// The tones of message bits (101 for FST4, 74 for FST4W): get_fst4_tones_from_bits.
pub fn tones(msgbits: &[u8]) -> Vec<usize> {
    let cw = if msgbits.len() == 101 { l101().encode(msgbits) } else { l74().encode(msgbits) };
    let data: Vec<usize> = (0..120).map(|i| GRAY[(cw[2 * i] * 2 + cw[2 * i + 1]) as usize]).collect();
    let mut t = vec![];
    for (i, w) in [&SYNC1, &SYNC2, &SYNC1, &SYNC2, &SYNC1].iter().enumerate() {
        t.extend_from_slice(&w[..]);
        if i < 4 {
            t.extend_from_slice(&data[30 * i..30 * i + 30]);
        }
    }
    t
}

/// One slot (interleaved complex baseband from `Slots::baseband`) → its decodes.
fn decode(buf: &[f32], period: u32, beacon: bool, h: &mut Hashes) -> Vec<Decode> {
    let g = Geo::new(period, beacon);
    let n1 = g.nfft1();
    let mut big = vec![C::default(); n1];
    for (b, p) in big.iter_mut().zip(buf.chunks_exact(2)) {
        *b = c(p[0] as f64, p[1] as f64);
    }
    if big.iter().all(|v| v.norm() == 0.0) {
        return vec![];
    }
    Fft::new(n1).run(&mut big, false);
    let minsync = if period == 15 { 1.15 } else { 1.20 };
    let fs2 = NSS as f64 * g.baud;
    let nspsec = fs2 as isize;
    let ifft = Fft::new(NSS * g.c);
    let mut cands: Vec<(f64, f32, f32, isize)> = vec![];
    for (f0, pv, base) in candidates(&big, &g, minsync) {
        let cd = downsample(&big, &g, f0, &ifft);
        let (_, fcb, isb) = sync_search(&cd, fs2, g.baud);
        let fc = f0 + fcb;
        if !cands.iter().any(|c| (c.0 - fc).abs() < 0.1 * g.baud && (c.3 - isb).abs() <= 2) {
            cands.push((fc, pv, base, isb));
        }
    }
    let mut out: Vec<Decode> = vec![];
    for (fc, _, _, isb) in cands {
        let cd = downsample(&big, &g, fc, &ifft);
        'jitter: for off in [0isize, 1, -1] {
            let is0 = isb + off;
            if is0 < 0 || is0 as usize + NN * NSS > cd.len() {
                continue;
            }
            let Some((bm, s4)) = bitmetrics(&cd[is0 as usize..is0 as usize + NN * NSS]) else { continue };
            for col in 0..4 {
                let llr: Vec<f32> = [16, 92, 168, 244].iter().flat_map(|&a| (a..a + 60).map(move |i| (i, col))).map(|(i, col)| bm[i][col]).collect();
                let Some((msg, mbits)) = try_decode(&llr, beacon, h) else { continue };
                if out.iter().any(|d| d.msg.text == msg.text) {
                    break 'jitter;
                }
                let t = tones(&mbits);
                let (mut sig, mut noise) = (0f64, 0f64);
                for (k, &tt) in t.iter().enumerate() {
                    sig += s4[k][tt] as f64;
                    noise += (0..4).filter(|&x| x != tt).map(|x| s4[k][x] as f64).sum::<f64>() / 3.0;
                }
                let snr = db((sig / noise.max(1e-30) - 1.0).max(1e-3)) + db(g.baud / 2500.0);
                let xdt = (is0 - if period == 15 { nspsec / 2 } else { nspsec }) as f64 / fs2;
                out.push(Decode { msg, snr: snr.round() as i32, dt: xdt, freq: F_MIX + fc - 1.5 * g.baud });
                break 'jitter;
            }
        }
    }
    out
}

/// decode240_101 + unpack77 (FST4) or decode240_74 + the 50-bit WSPR-style message (FST4W).
fn try_decode(llr: &[f32], beacon: bool, h: &mut Hashes) -> Option<(Msg, Vec<u8>)> {
    let ap = [false; 240];
    if beacon {
        let ok = |m: &[u8]| crc_bits(&m[..50], POLY24, 24) as u64 == super::wsjt::num(&m[50..74]);
        let d = l74().decode(llr, &ap, 30, 2, 2, &ok)?;
        let mut c77 = d.cw[..50].to_vec();
        c77.extend(bits_of(0b110000, 27));
        Some((unpack77(&c77, h)?, d.cw[..74].to_vec()))
    } else {
        let ok = |m: &[u8]| crc_bits(&m[..77], POLY24, 24) as u64 == super::wsjt::num(&m[77..101]);
        let d = l101().decode(llr, &ap, 30, 2, 2, &ok)?;
        if d.cw.iter().all(|&b| b == 0) {
            return None;
        }
        let c77: Vec<u8> = d.cw[..77].iter().zip(RVEC).map(|(a, b)| a ^ b).collect();
        Some((unpack77(&c77, h)?, d.cw[..101].to_vec()))
    }
}

/// genfst4's message bits: FST4 (77 bits, scrambled, + CRC24) or FST4W (50 bits + CRC24).
pub fn msgbits(c77: &[u8], beacon: bool) -> Vec<u8> {
    let mut m: Vec<u8> = if beacon { c77[..50].to_vec() } else { c77[..77].iter().zip(RVEC).map(|(a, b)| a ^ b).collect() };
    let crc = crc_bits(&m, POLY24, 24);
    m.extend(bits_of(crc as u64, 24));
    m
}

include!("fst4_tables.rs");

#[cfg(test)]
mod tests {
    use super::super::pack77::tx::{pack77, pack_wspr};
    use super::super::wsjt::tx::fsk;
    use super::*;

    fn run(period: u32, beacon: bool, audio: &[f32], rate: f64) -> Vec<Value> {
        let mut n = Fst4::new(period, beacon);
        // the slot starts at a whole period on the clock; blocks arrive 0.1 s apart
        let mut t = 1_700_000_000_000.0 - (1_700_000_000_000.0 % (period as f64 * 1000.0)) + period as f64 * 1000.0;
        let blk = (rate / 10.0) as usize;
        let mut recs = vec![];
        for b in audio.chunks(blk) {
            t += 100.0;
            n.clock(t);
            n.push("in", b, Meta { rate, center: 0.0 });
            recs.extend(n.take().into_iter().map(|r| r.1));
        }
        recs
    }

    fn pad(x: Vec<f32>, period: u32) -> Vec<f32> {
        let mut x = x;
        x.resize((period as f64 * 1.2 * FS) as usize, 0.0);
        x
    }

    #[test]
    fn fst4_15_through_noise_offset_and_drift() {
        let bits = msgbits(&pack77("CQ K1ABC FN42"), false);
        let t: Vec<u32> = tones(&bits).iter().map(|&v| v as u32).collect();
        let baud = FS / 720.0;
        let a = pad(fsk(&t, 720, baud, 1234.5, 0.8, 15.0, 1.5, Some(-14.0), 3), 15);
        let r = run(15, false, &a, FS);
        assert_eq!(r.len(), 1, "{r:?}");
        let f = &r[0]["fields"];
        assert_eq!((f["text"].as_str(), f["de"].as_str(), f["grid"].as_str()), (Some("CQ K1ABC FN42"), Some("K1ABC"), Some("FN42")));
        assert!((f["freq"].as_f64().unwrap() - 1234.5).abs() < 2.0, "{f}");
        assert!((f["dt"].as_f64().unwrap() - 0.3).abs() < 0.15, "{f}");
        assert!((f["snr"].as_i64().unwrap() + 14).abs() <= 3, "{f}");
        assert_eq!(r[0]["schema"], "fst4");
    }

    #[test]
    fn fst4w_120_beacon_at_48k() {
        let mut c77 = pack_wspr("K1ABC", "FN42", 37);
        c77.extend(bits_of(0b110000, 27));
        let t: Vec<u32> = tones(&msgbits(&c77, true)).iter().map(|&v| v as u32).collect();
        let baud = FS / 8200.0;
        let a = pad(fsk(&t, 8200, baud, 1550.0, 1.3, 120.0, 0.3, Some(-26.0), 5), 120);
        // the same audio at 48 kHz
        let a48: Vec<f32> = (0..a.len() * 4).map(|i| a[i / 4]).collect();
        let r = run(120, true, &a48, 48000.0);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["fields"]["text"], "K1ABC FN42 37");
        assert_eq!(r[0]["schema"], "fst4w");
    }

    #[test]
    fn noise_alone_decodes_nothing() {
        let a = pad(fsk(&[], 720, 1.0, 1000.0, 0.0, 15.0, 0.0, Some(0.0), 9), 15);
        assert!(run(15, false, &a, FS).is_empty());
    }
}
