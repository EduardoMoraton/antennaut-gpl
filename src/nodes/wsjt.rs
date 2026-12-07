//! What the slotted weak-signal modes share (FST4/FST4W, MSK144, Q65, SuperFox from WSJT-X; JS8 from JS8Call): the UTC
//! slot collector, a mixed-radix FFT, CRCs, and the LDPC decoder of WSJT-X: the belief-propagation loop of
//! lib/fst4/decode240_101.f90 (and bpdecode174/bpdecode128_90, the same loop), its piecewise atanh (lib/platanh.f90) and
//! an ordered-statistics pass after lib/fst4/osd240_101.f90 (the most reliable basis by Gaussian elimination, then
//! order-1 and order-2 flips; the lowest-cost codeword is the answer, checked by the CRC once).
//!
//! WSJT-X: Copyright (C) 2001-2024 Joseph H Taylor, Jr, K1JT, and the WSJT Development Group (Steven J. Franke K9AN,
//! Bill Somerville G4WJS, Nico Palermo IV3NWV and others). JS8Call: Copyright (C) 2018-2024 Jordan Sherer KN4CRD.
//! Both are free software: you can redistribute them and/or modify them under the terms of the GNU General Public
//! License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
//! later version.
//!
//! The FFT, the slot collector and the resampling front end are this pack's own (WSJT-X uses FFTW and 12 kHz audio
//! from its own sound card thread).
use super::afsk::Resampler;
use crate::Meta;
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::ops::{Add, Mul, Sub};

// ---------- complex numbers and the FFT ----------
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct C {
    pub re: f32,
    pub im: f32,
}
pub const fn c(re: f32, im: f32) -> C {
    C { re, im }
}
impl C {
    pub fn cis(ph: f64) -> C {
        c(ph.cos() as f32, ph.sin() as f32)
    }
    pub fn conj(self) -> C {
        c(self.re, -self.im)
    }
    pub fn norm(self) -> f32 {
        self.re * self.re + self.im * self.im
    }
    pub fn abs(self) -> f32 {
        self.norm().sqrt()
    }
    pub fn scale(self, k: f32) -> C {
        c(self.re * k, self.im * k)
    }
}
impl Add for C {
    type Output = C;
    fn add(self, o: C) -> C {
        c(self.re + o.re, self.im + o.im)
    }
}
impl Sub for C {
    type Output = C;
    fn sub(self, o: C) -> C {
        c(self.re - o.re, self.im - o.im)
    }
}
impl Mul for C {
    type Output = C;
    fn mul(self, o: C) -> C {
        c(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
}

/// A complex FFT of any length (mixed radix, decimation in time; factors other than 2, 3, 4, 5 by a plain DFT).
pub struct Fft {
    n: usize,
    f: Vec<usize>,
    tw: Vec<C>,
}

impl Fft {
    pub fn new(n: usize) -> Fft {
        let (mut f, mut m) = (vec![], n.max(1));
        for p in [4, 2, 3, 5] {
            while m % p == 0 {
                f.push(p);
                m /= p;
            }
        }
        let mut p = 7;
        while m > 1 {
            while m % p == 0 {
                f.push(p);
                m /= p;
            }
            p += 2;
        }
        let tw = (0..n).map(|k| C::cis(-2.0 * PI * k as f64 / n as f64)).collect();
        Fft { n, f, tw }
    }
    /// In place; `inverse` without the 1/n.
    pub fn run(&self, x: &mut [C], inverse: bool) {
        if x.len() != self.n || self.n < 2 {
            return;
        }
        if inverse {
            x.iter_mut().for_each(|v| v.im = -v.im);
        }
        let inp = x.to_vec();
        self.work(x, &inp, 1, &self.f);
        if inverse {
            x.iter_mut().for_each(|v| v.im = -v.im);
        }
    }
    fn work(&self, out: &mut [C], inp: &[C], stride: usize, f: &[usize]) {
        let p = f[0];
        let m = out.len() / p;
        if m == 1 {
            for q in 0..p {
                out[q] = inp[q * stride];
            }
        } else {
            for q in 0..p {
                self.work(&mut out[q * m..(q + 1) * m], &inp[q * stride..], stride * p, &f[1..]);
            }
        }
        let tw = &self.tw;
        // q·u·stride < n for q < p, u < m
        match p {
            2 => {
                for u in 0..m {
                    let (a, b) = (out[u], out[u + m] * tw[u * stride]);
                    out[u] = a + b;
                    out[u + m] = a - b;
                }
            }
            3 => {
                let h = (3f32).sqrt() / 2.0;
                for u in 0..m {
                    let a = out[u];
                    let b = out[u + m] * tw[u * stride];
                    let cc = out[u + 2 * m] * tw[2 * u * stride];
                    let (s, d) = (b + cc, (b - cc).scale(h));
                    let t = a - s.scale(0.5);
                    let jd = c(d.im, -d.re); // -j·d
                    out[u] = a + s;
                    out[u + m] = t + jd;
                    out[u + 2 * m] = t - jd;
                }
            }
            4 => {
                for u in 0..m {
                    let a = out[u];
                    let b = out[u + m] * tw[u * stride];
                    let cc = out[u + 2 * m] * tw[2 * u * stride];
                    let d = out[u + 3 * m] * tw[3 * u * stride];
                    let (s0, s1, s2, s3) = (a + cc, a - cc, b + d, b - d);
                    let s3j = c(s3.im, -s3.re); // -j·s3
                    out[u] = s0 + s2;
                    out[u + m] = s1 + s3j;
                    out[u + 2 * m] = s0 - s2;
                    out[u + 3 * m] = s1 - s3j;
                }
            }
            _ => {
                let mut t = vec![C::default(); p];
                for u in 0..m {
                    for q in 0..p {
                        t[q] = out[u + q * m] * tw[q * u * stride];
                    }
                    for s in 0..p {
                        let mut acc = t[0];
                        for q in 1..p {
                            acc = acc + t[q] * tw[(q * s % p) * m * stride];
                        }
                        out[u + s * m] = acc;
                    }
                }
            }
        }
    }
}

/// The smallest n ≥ `min` whose prime factors are all 2, 3, 5 or 7.
pub fn smooth(min: usize) -> usize {
    (min.max(1)..).find(|&n| {
        let mut m = n;
        for p in [2, 3, 5, 7] {
            while m % p == 0 {
                m /= p;
            }
        }
        m == 1
    })
    .unwrap_or(min)
}

// ---------- audio → whole slots on the UTC clock ----------
/// WSJT-X's working rate.
pub const FS: f64 = 12000.0;

/// Input audio at any rate → 12 kHz (or, with `baseband`, mixed down and decimated to complex pairs) → each UTC slot
/// from its start, handed over whole. The worker tells the wall-clock time a block arrived (`clock`); a block's first
/// sample is placed at the smallest arrival offset seen over the last 10 s (a busy worker only makes blocks look late),
/// and without a clock the stream starts at time 0. A slot joined later than `late` s is skipped; before that, what was
/// missed is silence.
pub struct Slots {
    rs: Option<(f64, Resampler)>,
    down: Option<Down>,
    pub fs: f64,
    w: usize,
    period: f64,
    late: f64,
    n_in: f64,
    wall: Option<f64>,
    offs: VecDeque<(f64, f64)>,
    slot: i64,
    on: bool,
    pub buf: Vec<f32>,
}

/// 12 kHz real → complex baseband around `f0`, decimated by `d` (windowed-sinc low-pass, 24·d+1 taps).
pub struct Down {
    d: usize,
    taps: Vec<f32>,
    hi: Vec<f32>,
    hq: Vec<f32>,
    at: usize,
    ph: f64,
    dph: f64,
    k: usize,
}

impl Down {
    pub fn new(f0: f64, d: usize) -> Down {
        let taps = crate::dsp::lowpass(0.5 / d as f64, 24 * d + 1);
        let n = taps.len();
        Down { d, taps, hi: vec![0.0; n], hq: vec![0.0; n], at: 0, ph: 0.0, dph: 2.0 * PI * f0 / FS, k: 0 }
    }
    pub fn run(&mut self, x: &[f32], out: &mut Vec<f32>) {
        let n = self.taps.len();
        for &v in x {
            let (s, co) = self.ph.sin_cos();
            self.hi[self.at] = v * co as f32;
            self.hq[self.at] = -v * s as f32;
            self.at = (self.at + 1) % n;
            self.ph = (self.ph + self.dph) % (2.0 * PI);
            self.k += 1;
            if self.k == self.d {
                self.k = 0;
                let (a, b) = self.taps.split_at(n - self.at);
                let dot = |h: &[f32]| a.iter().zip(&h[self.at..]).chain(b.iter().zip(&h[..self.at])).map(|(t, v)| t * v).sum::<f32>();
                out.push(dot(&self.hi));
                out.push(dot(&self.hq));
            }
        }
    }
}

impl Slots {
    /// `period` and `late` in s; slots of 12 kHz real samples.
    pub fn new(period: f64, late: f64) -> Slots {
        Slots { rs: None, down: None, fs: FS, w: 1, period, late, n_in: 0.0, wall: None, offs: VecDeque::new(), slot: i64::MIN, on: false, buf: vec![] }
    }
    /// Slots of interleaved complex pairs at 12000/`d` S/s, `f0` Hz of the audio at 0 Hz.
    pub fn baseband(period: f64, late: f64, f0: f64, d: usize) -> Slots {
        Slots { down: Some(Down::new(f0, d)), fs: FS / d as f64, w: 2, ..Slots::new(period, late) }
    }
    pub fn clock(&mut self, ms: f64) {
        self.wall = Some(ms);
    }
    /// Feeds a block; `f(samples from the slot start, slot start in ms since the epoch)` for each slot completed.
    pub fn push(&mut self, x: &[f32], meta: Meta, f: &mut impl FnMut(&[f32], f64)) {
        if !(meta.rate.is_finite() && meta.rate >= 1000.0) || x.is_empty() {
            return;
        }
        if self.rs.as_ref().is_none_or(|(r, _)| *r != meta.rate) {
            self.rs = Some((meta.rate, Resampler::new(meta.rate, FS, 5000.0)));
        }
        let rate = meta.rate;
        // ms of the block's first sample
        let off = match self.wall.take() {
            Some(w) => {
                let o = w - (self.n_in + x.len() as f64) / rate * 1000.0;
                self.offs.retain(|&(t, _)| w - t < 10_000.0 && t <= w);
                self.offs.push_back((w, o));
                self.offs.iter().map(|p| p.1).fold(f64::INFINITY, f64::min)
            }
            None => self.offs.iter().map(|p| p.1).fold(f64::INFINITY, f64::min),
        };
        let t0 = if off.is_finite() { off } else { 0.0 } + self.n_in / rate * 1000.0;
        self.n_in += x.len() as f64;
        let mut y = vec![];
        if let Some((_, rs)) = self.rs.as_mut() {
            rs.run(x, &mut y);
        }
        if let Some(d) = self.down.as_mut() {
            let mut z = vec![];
            d.run(&y, &mut z);
            y = z;
        }
        self.place(&y, t0, f);
    }
    fn place(&mut self, mut y: &[f32], mut t0: f64, f: &mut impl FnMut(&[f32], f64)) {
        let (pms, fs, w) = (self.period * 1000.0, self.fs, self.w);
        let full = (self.period * fs).round() as usize * w;
        while !y.is_empty() {
            let s = (t0 / pms).floor() as i64;
            let n = (((((s + 1) as f64 * pms - t0) * fs / 1000.0).ceil().max(1.0) as usize) * w).min(y.len());
            let (a, rest) = y.split_at(n);
            if s != self.slot {
                if self.on && !self.buf.is_empty() {
                    self.buf.resize(full, 0.0);
                    f(&self.buf, pms * self.slot as f64);
                }
                let late = t0 - pms * s as f64;
                (self.slot, self.on) = (s, late <= self.late * 1000.0);
                self.buf.clear();
                if self.on {
                    self.buf.resize(((late * fs / 1000.0).round() as usize * w).min(full), 0.0);
                }
            }
            if self.on {
                let k = a.len().min(full - self.buf.len());
                self.buf.extend_from_slice(&a[..k]);
                if self.buf.len() == full {
                    self.on = false;
                    f(&self.buf, pms * s as f64);
                    self.buf = vec![];
                }
            }
            t0 += (a.len() / w) as f64 * 1000.0 / fs;
            y = rest;
        }
    }
}

// ---------- CRC over bits ----------
/// The remainder of `bits` (MSB first, then `width` zero bits) divided by `poly` (without its top bit): WSJT-X's
/// get_crc24, crc13/crc14 and JS8Call's crc12 compute this over a message whose CRC field is zero.
pub fn crc_bits(bits: &[u8], poly: u32, width: u32) -> u32 {
    let top = 1u32 << (width - 1);
    let mask = if width == 32 { u32::MAX } else { (1u32 << width) - 1 };
    let mut r = 0u32;
    for &b in bits.iter().chain(std::iter::repeat_n(&0u8, width as usize)) {
        let fb = r & top != 0;
        r = ((r << 1) | (b & 1) as u32) & mask;
        if fb {
            r ^= poly;
        }
    }
    r
}

pub fn bits_of(v: u64, n: usize) -> Vec<u8> {
    (0..n).rev().map(|i| ((v >> i) & 1) as u8).collect()
}
pub fn num(b: &[u8]) -> u64 {
    b.iter().fold(0u64, |v, &x| v << 1 | (x & 1) as u64)
}

// ---------- LDPC ----------
/// A systematic LDPC code as WSJT-X stores it: each check's bits (1-based, 0 = none) and the parity generator rows in
/// hex (row i gives parity bit i from the message bits, MSB first). Codewords are message bits then parity bits.
pub struct Ldpc {
    pub n: usize,
    pub k: usize,
    nm: Vec<Vec<usize>>,
    mn: Vec<Vec<usize>>,
    par: Vec<Vec<u8>>,
}

/// What a decode found: the codeword and its hard errors against the channel.
pub struct Decoded {
    pub cw: Vec<u8>,
    pub hard: usize,
    pub osd: bool,
}

fn platanh(x: f32) -> f32 {
    // lib/platanh.f90
    let (s, z) = (x.signum(), x.abs());
    if z <= 0.664 {
        x / 0.83
    } else if z <= 0.9217 {
        s * (z - 0.4064) / 0.322
    } else if z <= 0.9951 {
        s * (z - 0.8378) / 0.0524
    } else if z <= 0.9998 {
        s * (z - 0.9914) / 0.0012
    } else {
        s * 7.0
    }
}

impl Ldpc {
    pub fn new<const W: usize>(n: usize, k: usize, nm: &[[u8; W]], gen: &[&str]) -> Ldpc {
        let nm: Vec<Vec<usize>> = nm.iter().map(|r| r.iter().filter(|&&v| v > 0).map(|&v| v as usize - 1).collect()).collect();
        let mut mn = vec![vec![]; n];
        for (j, r) in nm.iter().enumerate() {
            for &b in r {
                mn[b].push(j);
            }
        }
        let par = gen
            .iter()
            .map(|h| (0..k).map(|j| h.as_bytes().get(j / 4).and_then(|c| (*c as char).to_digit(16)).map_or(0, |d| (d >> (3 - j % 4)) as u8 & 1)).collect())
            .collect();
        Ldpc { n, k, nm, mn, par }
    }
    pub fn encode(&self, msg: &[u8]) -> Vec<u8> {
        let mut cw = msg[..self.k].to_vec();
        cw.extend(self.par.iter().map(|r| r.iter().zip(msg).fold(0, |a, (g, m)| a ^ (g & m))));
        cw
    }
    fn parity_ok(&self, cw: &[u8]) -> usize {
        self.nm.iter().filter(|r| r.iter().fold(0, |a, &b| a ^ cw[b]) != 0).count()
    }
    /// decode240_101: `iters` of belief propagation (`apmask` bits keep their channel value), then OSD of order `order`
    /// on the sums saved after the first `maxosd` iterations (on the channel LLRs if 0; none if negative). LLR > 0 = 1.
    /// `ok` checks the message (CRC). None when nothing passes.
    pub fn decode(&self, llr: &[f32], apmask: &[bool], iters: usize, maxosd: i32, order: usize, ok: &impl Fn(&[u8]) -> bool) -> Option<Decoded> {
        let (n, m) = (self.n, self.nm.len());
        if llr.len() < n || llr.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let ap = |i: usize| apmask.get(i).copied().unwrap_or(false);
        let mut tov: Vec<Vec<f32>> = self.mn.iter().map(|c| vec![0.0; c.len()]).collect();
        let mut toc: Vec<Vec<f32>> = self.nm.iter().map(|r| r.iter().map(|&b| llr[b]).collect()).collect();
        let (mut zn, mut zsum) = (vec![0f32; n], vec![0f32; n]);
        let mut zsave: Vec<Vec<f32>> = vec![];
        let hard = |cw: &[u8]| (0..n).filter(|&i| (llr[i] >= 0.0) as u8 != cw[i]).count();
        let (mut ncnt, mut nclast) = (0, 0);
        for iter in 0..=iters {
            for i in 0..n {
                zn[i] = llr[i] + if ap(i) { 0.0 } else { tov[i].iter().sum::<f32>() };
                zsum[i] += zn[i];
            }
            if iter > 0 && iter as i32 <= maxosd {
                zsave.push(zsum.clone());
            }
            let cw: Vec<u8> = zn.iter().map(|&v| (v > 0.0) as u8).collect();
            let ncheck = self.parity_ok(&cw);
            if ncheck == 0 && ok(&cw[..self.k]) {
                let h = hard(&cw);
                return Some(Decoded { cw, hard: h, osd: false });
            }
            if iter > 0 {
                ncnt = if ncheck < nclast { 0 } else { ncnt + 1 };
                if ncnt >= 5 && iter >= 10 && ncheck > 15 {
                    break;
                }
            }
            nclast = ncheck;
            // bits → checks
            for j in 0..m {
                for (i, &b) in self.nm[j].iter().enumerate() {
                    let back = self.mn[b].iter().position(|&c| c == j).map_or(0.0, |p| tov[b][p]);
                    toc[j][i] = zn[b] - back;
                }
            }
            // checks → bits
            let th: Vec<Vec<f32>> = toc.iter().map(|r| r.iter().map(|v| (-v / 2.0).tanh()).collect()).collect();
            for (b, cs) in self.mn.iter().enumerate() {
                for (i, &j) in cs.iter().enumerate() {
                    let t: f32 = self.nm[j].iter().zip(&th[j]).filter(|(&bb, _)| bb != b).map(|(_, &v)| v).product();
                    tov[b][i] = 2.0 * platanh(-t);
                }
            }
        }
        if maxosd == 0 {
            zsave.push(llr[..n].to_vec());
        }
        for z in &zsave {
            if let Some(cw) = self.osd(z, apmask, order) {
                if ok(&cw[..self.k]) {
                    let h = hard(&cw);
                    return Some(Decoded { cw, hard: h, osd: true });
                }
            }
        }
        None
    }

    /// Ordered statistics: the lowest-cost codeword within `order` flips of the hard decisions on the most reliable
    /// basis (order 2 over its 40 least reliable bits). AP bits are made the most reliable.
    pub fn osd(&self, llr: &[f32], apmask: &[bool], order: usize) -> Option<Vec<u8>> {
        let (n, k) = (self.n, self.k);
        let words = n.div_ceil(64);
        let rel = |i: usize| if apmask.get(i).copied().unwrap_or(false) { f32::INFINITY } else { llr[i].abs() };
        let mut idx: Vec<usize> = (0..n).collect();
        idx.sort_by(|&a, &b| rel(b).total_cmp(&rel(a)));
        // generator rows (message bit i → codeword) in the reliability order, as bit sets
        let mut g: Vec<Vec<u64>> = (0..k)
            .map(|i| {
                let mut r = vec![0u64; words];
                for (p, &col) in idx.iter().enumerate() {
                    let bit = if col < k { (col == i) as u8 } else { self.par[col - k][i] };
                    if bit == 1 {
                        r[p / 64] |= 1 << (p % 64);
                    }
                }
                r
            })
            .collect();
        let get = |r: &[u64], p: usize| (r[p / 64] >> (p % 64)) & 1 == 1;
        let mut piv = vec![];
        for col in 0..n {
            if piv.len() == k {
                break;
            }
            let r0 = piv.len();
            let Some(r) = (r0..k).find(|&r| get(&g[r], col)) else { continue };
            g.swap(r0, r);
            for r in 0..k {
                if r != r0 && get(&g[r], col) {
                    let (a, b) = if r < r0 { let (x, y) = g.split_at_mut(r0); (&mut x[r], &y[0]) } else { let (x, y) = g.split_at_mut(r); (&mut y[0], &x[r0]) };
                    a.iter_mut().zip(b.iter()).for_each(|(u, v)| *u ^= v);
                }
            }
            piv.push(col);
        }
        if piv.len() < k {
            return None;
        }
        let mut hd = vec![0u64; words];
        let mut w = vec![0f32; n];
        for (p, &col) in idx.iter().enumerate() {
            if llr[col] >= 0.0 {
                hd[p / 64] |= 1 << (p % 64);
            }
            w[p] = llr[col].abs();
        }
        let cost = |c: &[u64]| -> f32 {
            let mut s = 0.0;
            for (q, (a, b)) in c.iter().zip(&hd).enumerate() {
                let mut d = a ^ b;
                while d != 0 {
                    s += w[q * 64 + d.trailing_zeros() as usize];
                    d &= d - 1;
                }
            }
            s
        };
        let mut c0 = vec![0u64; words];
        for (r, &col) in piv.iter().enumerate() {
            if get(&hd, col) {
                c0.iter_mut().zip(&g[r]).for_each(|(u, v)| *u ^= v);
            }
        }
        let (mut best, mut bc) = (c0.clone(), cost(&c0));
        let mut t = c0.clone();
        if order >= 1 {
            for r in 0..k {
                t.iter_mut().zip(c0.iter().zip(&g[r])).for_each(|(u, (a, b))| *u = a ^ b);
                let d = cost(&t);
                if d < bc {
                    (bc, best) = (d, t.clone());
                }
            }
        }
        if order >= 2 {
            let lo = k.saturating_sub(40);
            for r1 in lo..k {
                for r2 in r1 + 1..k {
                    for q in 0..words {
                        t[q] = c0[q] ^ g[r1][q] ^ g[r2][q];
                    }
                    let d = cost(&t);
                    if d < bc {
                        (bc, best) = (d, t.clone());
                    }
                }
            }
        }
        let mut cw = vec![0u8; n];
        for (p, &col) in idx.iter().enumerate() {
            cw[col] = get(&best, p) as u8;
        }
        (self.parity_ok(&cw) == 0).then_some(cw)
    }
}

/// normalizebmet (WSJT-X): bit metrics over their standard deviation.
pub fn normalize(b: &mut [f32]) {
    let n = b.len().max(1) as f32;
    let av = b.iter().sum::<f32>() / n;
    let av2 = b.iter().map(|v| v * v).sum::<f32>() / n;
    let var = av2 - av * av;
    let sig = if var > 0.0 { var.sqrt() } else { av2.sqrt() };
    if sig > 0.0 {
        b.iter_mut().for_each(|v| *v /= sig);
    }
}

/// The 10·log10 of `x`, or -99 for nothing.
pub fn db(x: f64) -> f64 {
    if x > 0.0 { 10.0 * x.log10() } else { -99.0 }
}

#[cfg(test)]
pub mod tx {
    //! Test transmitter: tones → continuous-phase FSK audio at 12 kHz with noise, an offset and a drift.
    use super::*;

    /// `tones` of `sps` samples each, tone spacing `spacing` Hz from `f0`, starting `delay` s into the returned slot of
    /// `len` s; `drift` Hz over the transmission; `snr` dB in 2500 Hz (Gaussian noise), unless `None`.
    #[allow(clippy::too_many_arguments)]
    pub fn fsk(tones: &[u32], sps: usize, spacing: f64, f0: f64, delay: f64, len: f64, drift: f64, snr: Option<f64>, seed: u64) -> Vec<f32> {
        let mut out = vec![0f32; (len * FS) as usize];
        let start = (delay * FS) as usize;
        let total = tones.len() * sps;
        let mut ph = 0f64;
        for (i, &t) in tones.iter().enumerate() {
            for j in 0..sps {
                let n = i * sps + j;
                let f = f0 + t as f64 * spacing + drift * (n as f64 / total as f64 - 0.5);
                ph += 2.0 * PI * f / FS;
                if let Some(o) = out.get_mut(start + n) {
                    *o = ph.sin() as f32;
                }
            }
        }
        if let Some(snr) = snr {
            // signal power 1/2; noise in 2500 Hz at -snr dB → per-sample σ² = 0.5 / 10^(snr/10) · (6000 / 2500)
            let sigma = (0.5 / 10f64.powf(snr / 10.0) * (FS / 2.0) / 2500.0).sqrt() as f32;
            let mut r = crate::dsp::Rng(seed);
            out.iter_mut().for_each(|v| *v += sigma * r.gauss());
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_matches_a_plain_dft() {
        for n in [1usize, 2, 8, 12, 30, 49, 64, 105, 162, 221] {
            let x: Vec<C> = (0..n).map(|i| c((i as f32 * 0.7).sin(), (i as f32 * 0.3).cos())).collect();
            let mut y = x.clone();
            Fft::new(n).run(&mut y, false);
            for k in 0..n {
                let mut s = C::default();
                for (i, v) in x.iter().enumerate() {
                    s = s + *v * C::cis(-2.0 * PI * (i * k) as f64 / n as f64);
                }
                assert!((s - y[k]).abs() < 1e-3 * n as f32, "n {n} k {k}");
            }
            Fft::new(n).run(&mut y, true);
            for (a, b) in x.iter().zip(&y) {
                assert!((*a - b.scale(1.0 / n as f32)).abs() < 1e-4);
            }
        }
    }

    #[test]
    fn crc_of_message_and_crc_is_zero() {
        let m: Vec<u8> = (0..77).map(|i| ((i * 7 + 3) % 5 < 2) as u8).collect();
        let r = crc_bits(&m, 0x100065b & 0xffffff, 24);
        let mut all = m.clone();
        all.extend(bits_of(r as u64, 24));
        // dividing message+CRC (then 24 zeros) leaves nothing: the check WSJT-X makes on a received word
        let mut rr = 0u32;
        for &b in &all {
            let fb = rr & 0x800000 != 0;
            rr = ((rr << 1) | b as u32) & 0xffffff;
            if fb {
                rr ^= 0x00065b;
            }
        }
        assert_eq!(rr, 0);
    }

    #[test]
    fn slots_follow_the_clock() {
        let mut s = Slots::new(15.0, 2.0);
        let mut got = vec![];
        let meta = Meta { rate: 12000.0, center: 0.0 };
        // join 1 s into the slot at 60 s; blocks of 0.1 s; the clock gives each block's arrival
        let mut t = 61_000.0;
        for _ in 0..200 {
            t += 100.0;
            s.clock(t);
            s.push(&[0.1; 1200], meta, &mut |b, at| got.push((b.len(), at)));
        }
        assert_eq!(got, vec![(180000, 60_000.0)]);
    }
}
