//! dec.q65: Q65 (EME, scatter, fading paths) from USB audio, T/R period 15–300 s, submodes A–E, on the UTC clock.
//!
//! Ported from WSJT-X (https://sourceforge.net/projects/wsjt/, mirror https://github.com/WSJTX/wsjtx):
//! lib/qra/q65/q65.c (encoding, q65_intrinsics_fastfading, q65_decode, q65_esnodb_fastfading, the CRC-12),
//! lib/qra/q65/qracodes.c (qra_encode, qra_extrinsic, qra_mapdecode), npfwht.c (Walsh-Hadamard transform), pdmath.c,
//! qra15_65_64_irr_e23.c and fadenlorentz.c (the tables in q65_tables.rs), q65_subs.c; lib/qra/q65/q65.f90
//! (q65_symspec, q65_ccf_22, q65_bzap, q65_dec2), q65_loops.f90, lib/q65_decode.f90 (the candidate loop),
//! spec64.f90, twkfreq.f90, smo121.f90, genq65.f90 and q65_encoding_modules.f90 (frame, sync pattern, tones).
//!
//! QRA codes and decoder: (c) 2016-2020 Nico Palermo, IV3NWV - Microtelecom Srl, Italy. WSJT-X: Copyright (C) 2001-2024
//! Joseph H Taylor, Jr, K1JT, and the WSJT Development Group. This program is free software: you can redistribute it
//! and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation,
//! either version 3 of the License, or (at your option) any later version.
//!
//! Changes: the slot is mixed down to a 3 kS/s complex baseband around 1500 Hz (WSJT-X: a 6 kS/s analytic signal), so
//! tones from 200 to 2700 Hz are searched; WSJT-X's "Fast" depth (no ½-bin and ¹⁄₁₆-symbol retries); no decode at "my"
//! QSO frequency first, no a-priori passes or list decoding (they need "my call"), no averaging over periods, no
//! drift search; S/N from the decoder's Es/No.
use super::fst4::{pctile, Decode};
use super::pack77::{unpack77, Hashes};
use super::wsjt::{bits_of, c, db, Fft, Slots, C, FS};
use crate::{Kind, Meta, Node};
use serde_json::Value;
use std::f64::consts::PI;

include!("q65_tables.rs");

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Q65::new(60, 0)) };

const MANIFEST: &str = r#"{"kind": "dec.q65", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "Q65",
  "help": "Q65 for EME, scatter and fading paths, from USB audio (200–2700 Hz), each period on the UTC clock. Needs the clock right to 1 s",
  "icon": "radio-tower", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}],
  "params": [{"id": "mode", "type": "enum", "name": "Mode", "default": "60A", "options": [{"id": "15A", "name": "15A"}, {"id": "15B", "name": "15B"}, {"id": "15C", "name": "15C"}, {"id": "15D", "name": "15D"}, {"id": "15E", "name": "15E"}, {"id": "30A", "name": "30A"}, {"id": "30B", "name": "30B"}, {"id": "30C", "name": "30C"}, {"id": "30D", "name": "30D"}, {"id": "30E", "name": "30E"}, {"id": "60A", "name": "60A"}, {"id": "60B", "name": "60B"}, {"id": "60C", "name": "60C"}, {"id": "60D", "name": "60D"}, {"id": "60E", "name": "60E"}, {"id": "120A", "name": "120A"}, {"id": "120B", "name": "120B"}, {"id": "120C", "name": "120C"}, {"id": "120D", "name": "120D"}, {"id": "120E", "name": "120E"}, {"id": "300A", "name": "300A"}, {"id": "300B", "name": "300B"}, {"id": "300C", "name": "300C"}, {"id": "300D", "name": "300D"}, {"id": "300E", "name": "300E"}]}],
  "requires": {"tx": "never"}, "cost": "heavy", "aliases": ["q65", "eme", "scatter", "qra64", "wsjt"]}"#;

const ISYNC: [usize; 22] = [1, 9, 12, 13, 15, 22, 23, 26, 27, 33, 35, 38, 46, 50, 55, 60, 62, 66, 69, 74, 76, 85];
const F_MIX: f64 = 1500.0;
const D: usize = 4;
const FS3: f64 = FS / D as f64;
/// tones searched (Hz): the lowest and the highest
const FA: f64 = 200.0;
const FB: f64 = 2700.0;
const MAXITERS: usize = 40;

fn nsps_of(period: u32) -> usize {
    match period {
        15 => 1800,
        30 => 3600,
        120 => 16000,
        300 => 41472,
        _ => 7200,
    }
}

pub struct Q65 {
    period: u32,
    sub: u32,
    slots: Slots,
    hashes: Hashes,
    out: Vec<(String, Value)>,
}

impl Q65 {
    pub fn new(period: u32, sub: u32) -> Q65 {
        Q65 { period, sub, slots: Slots::baseband(period as f64, 1.0, F_MIX, D), hashes: Hashes::default(), out: vec![] }
    }
}

impl Node for Q65 {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        let (period, sub, h, out) = (self.period, self.sub, &mut self.hashes, &mut self.out);
        self.slots.push(x, meta, &mut |buf, at| {
            for d in decode(buf, period, sub, h) {
                out.push(("out".into(), d.record("q65", at)));
            }
        });
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        if id != "mode" {
            return;
        }
        let s = v.as_str().unwrap_or("60A");
        let (p, m) = s.split_at(s.len().saturating_sub(1));
        let period = p.parse().ok().filter(|p| [15, 30, 60, 120, 300].contains(p)).unwrap_or(60);
        let sub = m.bytes().next().filter(|b| (b'A'..=b'E').contains(b)).map_or(0, |b| (b - b'A') as u32);
        if (period, sub) != (self.period, self.sub) {
            *self = Q65::new(period, sub);
        }
    }
    fn clock(&mut self, ms: f64) {
        self.slots.clock(ms);
    }
}

// ---------- the QRA code over GF(64) (qracodes.c, q65.c) ----------
fn gf_mul_log(t: u8, wlog: u32) -> u8 {
    if t == 0 {
        0
    } else {
        Q_EXP[((Q_LOG[t as usize] as u32 + wlog) % 63) as usize]
    }
}

/// qra_encode: 15 information symbols (13 + the CRC) → 65.
fn qra_encode(x: &[u8; 15]) -> [u8; 65] {
    let mut y = [0u8; 65];
    y[..15].copy_from_slice(x);
    let mut chk = 0;
    for k in 0..50 {
        chk ^= gf_mul_log(x[Q_ACC_INPUT_IDX[k] as usize], Q_ACC_INPUT_WLOG[k] as u32);
        y[15 + k] = chk;
    }
    y
}

/// _q65_crc12 of 13 six-bit symbols, as two symbols.
fn crc12(x: &[u8]) -> [u8; 2] {
    let mut sr = 0u32;
    for &s in x {
        let mut t = s as u32;
        for _ in 0..6 {
            sr = if (t ^ sr) & 1 != 0 { (sr >> 1) ^ 0xF01 } else { sr >> 1 };
            t >>= 1;
        }
    }
    [(sr & 63) as u8, (sr >> 6) as u8]
}

/// 13 message symbols → the 63 sent (the two CRC symbols are punctured).
pub fn encode(msg: &[u8]) -> Vec<u8> {
    let mut x = [0u8; 15];
    x[..13].copy_from_slice(&msg[..13]);
    x[13..].copy_from_slice(&crc12(&msg[..13]));
    let y = qra_encode(&x);
    y[..13].iter().chain(&y[15..]).copied().collect()
}

/// genq65: 63 code symbols → 85 tones (sync = tone 0, symbol v at tone v + 1).
pub fn tones(cw: &[u8]) -> Vec<usize> {
    let mut d = cw.iter();
    (1..=85).map(|k| if ISYNC.contains(&k) { 0 } else { d.next().map_or(0, |&v| v as usize + 1) }).collect()
}

type Pd = [f32; 64];

/// np_fwht: the (unnormalised) Walsh-Hadamard transform of 64 values.
fn wht(x: &mut Pd) {
    let mut h = 1;
    while h < 64 {
        for i in (0..64).step_by(2 * h) {
            for j in i..i + h {
                let (a, b) = (x[j], x[j + h]);
                x[j] = a + b;
                x[j + h] = a - b;
            }
        }
        h *= 2;
    }
}

fn pd_norm(x: &mut Pd) {
    let t: f32 = x.iter().sum();
    if t > 0.0 {
        x.iter_mut().for_each(|v| *v /= t);
    } else {
        *x = [1.0 / 64.0; 64];
    }
}

/// qra_pmat row `w`: multiplication by α^−w.
fn perm(w: u8, k: usize) -> usize {
    if k == 0 {
        0
    } else {
        Q_EXP[(Q_LOG[k] as usize + 63 - w as usize) % 63] as usize
    }
}

/// qra_extrinsic: message passing on the code graph; the extrinsic distributions once it converges.
fn extrinsic(ix: &[Pd], maxiter: usize) -> Option<Vec<Pd>> {
    const V: usize = 65;
    const C_: usize = 116;
    let mut c2v = vec![[0f32; 64]; Q_MSGW.len()];
    let mut v2c = vec![[0f32; 64]; Q_MSGW.len()];
    c2v[..V].copy_from_slice(&ix[..V]);
    for nv in 0..V {
        for k in 1..Q_VDEG[nv] as usize {
            v2c[Q_V2CMIDX[nv * 5 + k] as usize] = ix[nv];
        }
    }
    for _ in 0..maxiter {
        for nc in V..C_ {
            let deg = Q_CDEG[nc] as usize;
            let idx: Vec<usize> = (0..deg).map(|k| Q_C2VMIDX[nc * 3 + k] as usize).collect();
            for &m in &idx {
                wht(&mut v2c[m]);
            }
            for (k, &m) in idx.iter().enumerate() {
                let mut out = [1.0 / 64.0; 64];
                for (kk, &mm) in idx.iter().enumerate() {
                    if kk != k {
                        out.iter_mut().zip(&v2c[mm]).for_each(|(o, v)| *o *= v);
                    }
                }
                out[0] += 1e-7;
                wht(&mut out);
                match Q_MSGW[m] {
                    0 => c2v[m] = out,
                    w => (0..64).for_each(|j| c2v[m][perm(w, j)] = out[j]),
                }
            }
        }
        for nv in 0..V {
            let deg = Q_VDEG[nv] as usize;
            let idx: Vec<usize> = (0..deg).map(|k| Q_V2CMIDX[nv * 5 + k] as usize).collect();
            for (k, &m) in idx.iter().enumerate() {
                let mut out = [1.0 / 64.0; 64];
                for (kk, &mm) in idx.iter().enumerate() {
                    if kk != k {
                        out.iter_mut().zip(&c2v[mm]).for_each(|(o, v)| *o *= v);
                    }
                }
                pd_norm(&mut out);
                match Q_MSGW[m] {
                    0 => v2c[m] = out,
                    w => (0..64).for_each(|j| v2c[m][j] = out[perm(w, j)]),
                }
            }
        }
        let totex: f32 = (0..V).map(|nv| v2c[nv].iter().fold(0f32, |a, &b| a.max(b))).sum();
        if totex > V as f32 - 0.01 {
            return Some(v2c[..V].to_vec());
        }
    }
    None
}

/// The decoder's view of one candidate after q65_intrinsics_fastfading.
struct Intrinsics {
    prob: Vec<Pd>,
    noise: f32,
    esno: f32,
    hlen: usize,
}

/// q65_intrinsics_fastfading with the Lorentzian model: energies (63 symbols of `64·(2 + 2^sub)` bins) → symbol
/// probabilities for a spread of `b90ts` (B90 · T_symbol).
fn intrinsics(s3: &[f32], sub: usize, b90ts: f32) -> Intrinsics {
    let b90 = b90ts / 0.576;
    let hidx = ((b90.ln() / 1.09f32.ln() - 0.499) as i32).clamp(0, 63) as usize;
    let hlen = LORENTZ_LEN[hidx] as usize;
    let off = LORENTZ_OFF[hidx] as usize;
    let h = &LORENTZ[off..off + hlen];
    // decoderEsNoMetric: 6 bits · R (13/63) · Eb/No 2.8 dB, less the fading loss
    let esno = 6.0 * 13.0 / 63.0 * 10f32.powf(0.28) * 10f32.powf(0.8 * b90.ln() / 240f32.ln());
    let (nbt, nbs) = (1usize << sub, 64 * (2 + (1usize << sub)));
    let noise = s3[..63 * nbs].iter().sum::<f32>() / (63 * nbs) as f32 / (1.0 + esno / nbs as f32);
    let w: Vec<f32> = h.iter().map(|&v| v * esno / (1.0 + v * esno) / noise).collect();
    let hh = hlen - 1;
    let prob = (0..63)
        .map(|n| {
            let mut p = [0f32; 64];
            for (k, pk) in p.iter_mut().enumerate() {
                let b = &s3[n * nbs + 64 + k * nbt - hh..];
                *pk = (0..hh).map(|j| w[j] * (b[j] + b[2 * hh - j])).sum::<f32>() + w[hh] * b[hh];
            }
            let mx = p.iter().fold(0f32, |a, &b| a.max(b));
            p.iter_mut().for_each(|v| *v = (*v - mx).clamp(-85.0, 85.0).exp());
            pd_norm(&mut p);
            p
        })
        .collect();
    Intrinsics { prob, noise, esno, hlen }
}

/// q65_decode + q65_esnodb_fastfading: the 13 message symbols and Es/No (dB).
fn decode_symbols(s3: &[f32], sub: usize, it: &Intrinsics) -> Option<(Vec<u8>, f32)> {
    let mut ix = vec![[1.0 / 64.0; 64]; 65];
    ix[..13].copy_from_slice(&it.prob[..13]);
    ix[15..].copy_from_slice(&it.prob[13..]);
    if it.prob.iter().flatten().any(|v| !v.is_finite()) {
        return None;
    }
    let ex = extrinsic(&ix, MAXITERS)?;
    let mut x = [0u8; 15];
    for k in 0..15 {
        // pd_argmax: the lowest index among equals
        let mut best = (0, -1f32);
        for j in (0..64).rev() {
            let v = ex[k][j] * ix[k][j];
            if v >= best.1 {
                best = (j, v);
            }
        }
        x[k] = best.0 as u8;
    }
    if crc12(&x[..13]) != [x[13], x[14]] || x[..13].iter().all(|&v| v == 0) {
        return None;
    }
    let y = qra_encode(&x);
    let cw: Vec<u8> = y[..13].iter().chain(&y[15..]).copied().collect();
    // Q65_CHECKLLH
    let llh: f32 = cw.iter().zip(&it.prob).map(|(&v, p)| p[v as usize].max(1e-36).ln()).sum();
    if llh < -260.0 {
        return None;
    }
    let (nbt, nbs) = (1usize << sub, 64 * (2 + (1usize << sub)));
    let tot = 2 * it.hlen - 1;
    let es: f32 = cw.iter().enumerate().map(|(n, &v)| s3[n * nbs + 64 + v as usize * nbt + 1 - it.hlen..][..tot].iter().sum::<f32>()).sum::<f32>() / 63.0;
    let u = (es / (it.noise * (1.0 + it.esno / nbs as f32))).max(tot as f32 + 0.316);
    let u = (u - tot as f32) / (1.0 - u / nbs as f32);
    let esnodb = if u > 0.0 && u.is_finite() { 10.0 * u.log10() } else { 50.0 };
    Some((x[..13].to_vec(), esnodb))
}

// ---------- the signal ----------
/// One slot of complex baseband (3 kS/s, 1500 Hz at 0) → its decodes.
pub fn decode(z: &[f32], period: u32, sub: u32, hashes: &mut Hashes) -> Vec<Decode> {
    let nsps = nsps_of(period);
    let n = nsps / D;
    let mode = 1usize << sub;
    let ll = 64 * (mode + 2);
    let baud = FS / nsps as f64;
    let tsym = 1.0 / baud;
    let npts = z.len() / 2;
    if npts < 2 * n || z.iter().any(|v| !v.is_finite()) {
        return vec![];
    }
    let at = |i: usize| if i < npts { c(z[2 * i] as f64, z[2 * i + 1] as f64) } else { C::default() };
    let fft = Fft::new(n);
    // q65_symspec: symbol-long spectra, 8 per symbol (every other one interpolated); bin i = i·baud Hz of audio
    let istep = n as f64 / 8.0;
    let dtstep = tsym / 8.0;
    let txt = 85.0 * tsym;
    let jz = (((txt + if nsps >= 6912 { 2.0 } else { 1.0 }) / dtstep) as usize).min(((npts - n) as f64 / istep) as usize + 1);
    let rot = nsps / 8; // 1500 Hz in bins
    let nsmo = if mode == 1 { 0 } else { mode * mode / 2 };
    let mut s1 = vec![0f32; jz * n];
    let mut buf = vec![C::default(); n];
    for j in (0..jz).step_by(2) {
        let a = (j as f64 * istep).round() as usize;
        for (t, b) in buf.iter_mut().enumerate() {
            *b = at(a + t);
        }
        fft.run(&mut buf, false);
        let row = &mut s1[j * n..(j + 1) * n];
        for (i, r) in row.iter_mut().enumerate() {
            *r = buf[(i + n - rot) % n].norm() as f32;
        }
        for _ in 0..nsmo {
            // smo121
            let mut x0 = row[0];
            for i in 1..n - 1 {
                let x1 = row[i];
                row[i] = 0.5 * row[i] + 0.25 * (x0 + row[i + 1]);
                x0 = x1;
            }
        }
        if j >= 2 {
            for i in 0..n {
                s1[(j - 1) * n + i] = 0.5 * (s1[(j - 2) * n + i] + s1[j * n + i]);
            }
        }
    }
    // q65_ccf_22: the 22 sync tones over ±1 s of lag
    let lag1 = (-1.0 / dtstep) as i64;
    let lag2 = (1.0 / dtstep + 0.9999) as i64;
    let nominal = if nsps >= 7200 { 1.0 } else { 0.5 };
    let j0 = (nominal / dtstep) as i64;
    let ia = (FA / baud).round() as usize;
    let ib = ((FB - 64.0 * mode as f64 * baud) / baud).round() as i64;
    if ib <= ia as i64 + 2 * mode as i64 {
        return vec![];
    }
    let ib = ib as usize;
    let mut ccf2 = vec![0f32; n];
    let mut lagpk = vec![0i64; n];
    for i in ia..=ib {
        let avg = (0..jz).map(|j| s1[j * n + i]).sum::<f32>() * 22.0 / jz as f32;
        let mut best = (0f32, 0i64);
        for lag in lag1..=lag2 {
            let mut t = 0f32;
            for &k in &ISYNC {
                let j = j0 + 8 * (k as i64 - 1) + lag;
                if j >= 0 && (j as usize) < jz {
                    t += s1[j as usize * n + i];
                }
            }
            if t - avg > best.0 {
                best = (t - avg, lag);
            }
        }
        (ccf2[i], lagpk[i]) = best;
    }
    let v = &ccf2[ia..=ib];
    let (ave, base) = (pctile(v, 50), pctile(v, 84));
    let rms = base - ave;
    if !(rms > 0.0) {
        return vec![];
    }
    let mut order: Vec<usize> = (ia..=ib).collect();
    order.sort_by(|a, b| ccf2[*b].total_cmp(&ccf2[*a]));
    let mut cands: Vec<(usize, i64)> = vec![];
    for &i in order.iter().take(20) {
        let big = ccf2[i.saturating_sub(mode)..=(i + mode).min(n - 1)].iter().fold(0f32, |a, &b| a.max(b));
        if ccf2[i] != big {
            continue;
        }
        if (ccf2[i] - ave) / rms < 6.0 {
            break;
        }
        cands.push((i, lagpk[i]));
    }
    cands.sort();
    // q65_loops at "Fast" depth for each candidate not inside a decoded signal
    let (ibwa, ibwb) = match sub {
        0 => (1, 7),
        1 => (3, 9),
        _ => (8, 14),
    };
    let ibw0 = (ibwa + ibwb) / 2;
    let mut out: Vec<Decode> = vec![];
    let mut done: Vec<f64> = vec![];
    for (i, lag) in cands {
        let f0 = i as f64 * baud;
        if done.iter().any(|&fd| f0 - fd > -baud * mode as f64 && f0 - fd < 65.0 * baud * mode as f64) {
            continue;
        }
        let jpk = ((j0 + lag) as f64 * istep).round().max(0.0) as usize;
        let mut s3 = spec64(&at, &fft, jpk, f0 - F_MIX, n, mode, ll);
        let base = pctile(&s3, 40);
        if !(base > 0.0) {
            continue;
        }
        s3.iter_mut().for_each(|v| *v = (*v / base).min(20.0));
        bzap(&mut s3, ll);
        for ibw in ibwa..=ibwb {
            if (ibw - ibw0) * (ibw - ibw0) > 4 {
                continue;
            }
            let b90ts = 1.72f32.powi(ibw) / baud as f32;
            let it = intrinsics(&s3, sub as usize, b90ts);
            let Some((sym, esnodb)) = decode_symbols(&s3, sub as usize, &it) else { continue };
            let bits: Vec<u8> = sym.iter().flat_map(|&s| bits_of(s as u64, 6)).collect();
            if let Some(msg) = unpack77(&bits[..77], hashes) {
                if !out.iter().any(|d| d.msg.text == msg.text) {
                    let snr = (esnodb as f64 - db(2500.0 / baud)).round() as i32;
                    out.push(Decode { msg, snr, dt: jpk as f64 / FS3 - nominal, freq: f0 });
                }
                done.push(f0);
            }
            break;
        }
    }
    out
}

/// spec64: the 63 data symbols' spectra around `fbb` (Hz of baseband), `ll` bins each from 64 below tone 1, with
/// WSJT-X's frequency equalisation.
fn spec64(at: &impl Fn(usize) -> C, fft: &Fft, jpk: usize, fbb: f64, n: usize, mode: usize, ll: usize) -> Vec<f32> {
    let mut s3 = vec![0f32; 63 * ll];
    let mut buf = vec![C::default(); n];
    let step = C::expj(-2.0 * PI * fbb / FS3);
    let mut j = 0;
    for k in 0..84 {
        if ISYNC.contains(&(k + 1)) {
            continue;
        }
        let ja = jpk + k * n;
        let mut w = C::expj(-2.0 * PI * fbb * ja as f64 / FS3);
        for (t, b) in buf.iter_mut().enumerate() {
            *b = at(ja + t) * w;
            w = w * step;
        }
        fft.run(&mut buf, false);
        for ii in 0..ll {
            let bin = (ii as i64 - 64 + mode as i64).rem_euclid(n as i64) as usize;
            s3[j * ll + ii] = buf[bin].norm() as f32;
        }
        j += 1;
    }
    // passband shape: the 45th percentile of each bin over the symbols, smoothed over ±25 bins
    let x0: Vec<f32> = (0..ll).map(|i| pctile(&(0..63).map(|j| s3[j * ll + i]).collect::<Vec<_>>(), 45)).collect();
    let nh = 25;
    let mut xb = vec![0f32; ll];
    let lo = x0[..nh - 1].iter().sum::<f32>() / (nh - 1) as f32;
    let hi = x0[ll - nh..].iter().sum::<f32>() / (nh - 1) as f32;
    xb[..nh - 1].fill(lo);
    xb[ll - nh..].fill(hi);
    for i in nh - 1..ll - nh {
        xb[i] = x0[i + 1 - nh..=i + nh].iter().sum::<f32>() / (2 * nh + 1) as f32;
    }
    for j in 0..63 {
        for i in 0..ll {
            s3[j * ll + i] /= xb[i] + 0.001;
        }
    }
    s3
}

/// q65_bzap: a bin that is the loudest in more than 15 symbols is a birdie.
fn bzap(s3: &mut [f32], ll: usize) {
    let mut hist = vec![0; ll];
    for j in 0..63 {
        let r = &s3[j * ll..(j + 1) * ll];
        let mut best = 0;
        for (i, &v) in r.iter().enumerate() {
            if v > r[best] {
                best = i;
            }
        }
        hist[best] += 1;
    }
    for (i, &h) in hist.iter().enumerate() {
        if h > 15 {
            (0..63).for_each(|j| s3[j * ll + i] = 1.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::pack77::tx::pack77;
    use super::super::wsjt::{num, tx::fsk};
    use super::*;
    use serde_json::json;

    fn symbols(msg: &str) -> Vec<u8> {
        let mut b = pack77(msg);
        b.push(0);
        b.chunks(6).map(|w| num(w) as u8).collect()
    }

    #[test]
    fn codec_round_trip() {
        let x = symbols("K1ABC W9XYZ EN37");
        let cw = encode(&x);
        assert_eq!(cw.len(), 63);
        // clean energies: 1 at each sent tone, 64 rows below and spare rows above
        let ll = 64 * 3;
        let mut s3 = vec![0.01f32; 63 * ll];
        for (j, &v) in cw.iter().enumerate() {
            s3[j * ll + 64 + v as usize] = 30.0;
        }
        let it = intrinsics(&s3, 0, 1.72f32.powi(4) / 1.6667);
        assert_eq!(decode_symbols(&s3, 0, &it).map(|d| d.0), Some(x));
        assert_eq!(tones(&cw).iter().filter(|&&t| t == 0).count(), 22);
    }

    fn audio(msg: &str, period: u32, sub: u32, f0: f64, dt: f64, drift: f64, snr: f64, seed: u64) -> Vec<f32> {
        let nsps = nsps_of(period);
        let t: Vec<u32> = tones(&encode(&symbols(msg))).iter().map(|&v| v as u32).collect();
        let spacing = FS / nsps as f64 * (1 << sub) as f64;
        let start = if nsps >= 7200 { 1.0 } else { 0.5 } + dt;
        let mut a = fsk(&t, nsps, spacing, f0, start, period as f64, drift, Some(snr), seed);
        a.resize((period as f64 * 1.2 * FS) as usize, 0.0);
        a
    }

    fn run(mode: &str, a: &[f32], rate: f64) -> Vec<Value> {
        let mut q = Q65::new(15, 0);
        q.param("mode", &json!(mode));
        let p = q.period as f64 * 1000.0;
        let mut t = 1_700_000_000_000.0 - 1_700_000_000_000.0 % p + p;
        let blk = (rate / 10.0) as usize;
        let mut recs = vec![];
        for b in a.chunks(blk) {
            t += 100.0;
            q.clock(t);
            q.push("in", b, Meta { rate, center: 0.0 });
            recs.extend(q.take().into_iter().map(|r| r.1));
        }
        recs
    }

    #[test]
    fn q65_60a_through_noise_offset_and_drift() {
        let a = audio("K1ABC W9XYZ -21", 60, 0, 1234.0, 0.4, 0.5, -24.0, 7);
        let r = run("60A", &a, FS);
        assert_eq!(r.len(), 1, "{r:?}");
        let f = &r[0]["fields"];
        assert_eq!(f["text"], "K1ABC W9XYZ -21");
        assert!((f["snr"].as_f64().unwrap() + 24.0).abs() <= 3.0 && (f["dt"].as_f64().unwrap() - 0.4).abs() < 0.1, "{f}");
        assert!((f["freq"].as_f64().unwrap() - 1234.0).abs() <= 2.0, "{f}");
    }

    #[test]
    fn q65_15c_at_48k() {
        let a = audio("CQ K1ABC FN42", 15, 2, 800.0, -0.2, 1.0, -16.0, 9);
        let a48: Vec<f32> = (0..a.len() * 4).map(|i| a[i / 4]).collect();
        let r = run("15C", &a48, 48000.0);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["fields"]["text"], "CQ K1ABC FN42");
        assert_eq!(r[0]["schema"], "q65");
    }

    #[test]
    fn noise_alone_decodes_nothing() {
        for (p, m) in [("15A", 15), ("60E", 60)] {
            let a = fsk(&[], 1800, 1.0, 1000.0, 0.0, m as f64 * 1.2, 0.0, Some(0.0), 3);
            assert!(run(p, &a, FS).is_empty(), "{p}");
        }
    }
}
