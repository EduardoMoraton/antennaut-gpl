//! dec.msk144: MSK144 meteor-scatter pings from USB audio around 1500 Hz (2000 bit/s MSK, 72 ms frames sent over and
//! over), decoded as they come.
//!
//! Ported from WSJT-X (https://sourceforge.net/projects/wsjt/, mirror https://github.com/WSJTX/wsjtx): lib/mskrtd.f90
//! (the real-time loop: 7168-sample blocks, noise level, frame averaging), lib/analytic.f90 (the analytic signal and its
//! band-pass), lib/msk144spd.f90 (ping detection on the squared signal), lib/msk144sync.f90 and msk144_freq_search.f90
//! (sync word correlation over frequency), lib/msk144decodeframe.f90 (soft bits, LDPC, message types),
//! lib/genmsk_128_90.f90 and encode_128_90.f90 (frame layout, for the tests), lib/crc13.cpp and lib/ft8/chkcrc13a.f90,
//! lib/bpdecode128_90.f90 (the belief propagation in wsjt.rs), lib/ldpc_128_90_reordered_parity.f90 and
//! ldpc_128_90_generator.f90 (the tables below). Short messages: lib/msk40spd.f90, msk40sync.f90, msk40_freq_search.f90,
//! msk40decodeframe.f90, genmsk40.f90, encode_msk40.f90, lib/hash.f90; the hash is lib/nhash.c (Bob Jenkins' lookup3,
//! public domain).
//!
//! Copyright (C) 2001-2024 Joseph H Taylor, Jr, K1JT, and the WSJT Development Group (MSK144: Steven J. Franke, K9AN, and
//! K1JT). This program is free software: you can redistribute it and/or modify it under the terms of the GNU General
//! Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any
//! later version.
//!
//! Changes: the sync correlation runs through an FFT and the frames are averaged before the frequency tweak (the same
//! sums, fewer operations); no receive equaliser (pcoeffs); the T/R period is not known, so a message is repeated only
//! after 15 s. Short messages (MSK40) are matched by trying every codeword of the hashes of the 10 calls heard last in
//! MSK144 messages (WSJT-X runs belief propagation, then the same acceptance test; as a listener it also matches
//! those recent calls, but prints unknown hashes as <nnnn> when seen twice: not done here).
use super::afsk::Resampler;
use super::pack77::{unpack77, Hashes, Msg};
use super::wsjt::{c, crc_bits, num, Fft, Ldpc, C, FS};
use crate::dsp::fft;
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Msk::default()) };

const MANIFEST: &str = r#"{"kind": "dec.msk144", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "MSK144",
  "help": "MSK144 meteor scatter pings from USB audio around 1500 Hz. Short messages decode once both calls were heard",
  "icon": "radio-tower", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}],
  "params": [{"id": "short", "type": "bool", "name": "Short messages", "default": false}],
  "requires": {"tx": "never"}, "cost": "medium", "aliases": ["msk144", "meteor scatter", "ms", "wsjt"]}"#;

const NSPM: usize = 864; // samples per frame
const NZ: usize = 7168; // block
const NSTEP: usize = 6912; // 8 frames: blocks overlap by 256 samples
const NFFT1: usize = 8192;
const FC: f64 = 1500.0;
const NTOL: f64 = 100.0;
const S8: [i8; 8] = [0, 1, 1, 1, 0, 0, 1, 0];
const S8R: [i8; 8] = [1, 0, 1, 1, 0, 0, 0, 1];
const POLY13: u32 = 0x15d7;

fn l90() -> &'static Ldpc {
    static L: OnceLock<Ldpc> = OnceLock::new();
    L.get_or_init(|| Ldpc::new(128, 90, &L90_NM, &L90_GEN))
}

fn pp() -> [f32; 12] {
    std::array::from_fn(|i| (i as f64 * PI / 12.0).sin() as f32)
}

/// The sync word as 42 complex samples (half-sine pulses, odd bits on Q offset by half a bit).
fn sync_wave(s8: &[i8; 8]) -> [C; 42] {
    let p = pp();
    let s: Vec<f32> = s8.iter().map(|&b| 2.0 * b as f32 - 1.0).collect();
    let (mut i, mut q) = ([0f32; 42], [0f32; 42]);
    for k in 0..6 {
        q[k] = p[6 + k] * s[0];
        i[36 + k] = p[k] * s[7];
    }
    for (k, b) in [2, 4, 6].iter().enumerate() {
        q[6 + 12 * k..18 + 12 * k].copy_from_slice(&p.map(|v| v * s[*b]));
    }
    for (k, b) in [1, 3, 5].iter().enumerate() {
        i[12 * k..12 * k + 12].copy_from_slice(&p.map(|v| v * s[*b]));
    }
    std::array::from_fn(|k| c(i[k] as f64, q[k] as f64))
}

#[derive(Default)]
struct Msk {
    rs: Option<(f64, Resampler)>,
    d: Vec<f32>,
    short: bool,
    pnoise: f32,
    t: f64,
    hashes: Hashes,
    recent: Vec<String>,
    last: Vec<(String, f64)>,
    out: Vec<(String, Value)>,
}

impl Node for Msk {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if !(meta.rate.is_finite() && meta.rate >= 1000.0) {
            return;
        }
        if self.rs.as_ref().is_none_or(|(r, _)| *r != meta.rate) {
            self.rs = Some((meta.rate, Resampler::new(meta.rate, FS, 5000.0)));
        }
        let mut y = vec![];
        if let Some((_, rs)) = self.rs.as_mut() {
            rs.run(x, &mut y);
        }
        self.d.extend(y);
        while self.d.len() >= NZ {
            let blk: Vec<f32> = self.d[..NZ].to_vec();
            self.d.drain(..NSTEP);
            self.t += NSTEP as f64 / FS;
            self.block(&blk);
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        if id == "short" {
            self.short = v.as_bool().unwrap_or(false);
        }
    }
}

impl Msk {
    /// mskrtd: one block → a message, at most.
    fn block(&mut self, d: &[f32]) {
        let rms = (d.iter().map(|v| v * v).sum::<f32>() / NZ as f32).sqrt();
        if !(rms > 1e-6) || !rms.is_finite() {
            return;
        }
        let cdat = analytic(d, 1.0 / rms);
        let pow: Vec<f32> = (0..8).map(|i| cdat[i * NSPM..(i + 1) * NSPM].iter().map(|v| v.norm() as f32).sum::<f32>() * rms * rms).collect();
        let pmax = pow.iter().copied().fold(0.0, f32::max);
        let pavg = pow.iter().sum::<f32>() / 8.0;
        let h = &mut self.hashes;
        let mut found = spd(&cdat[..8 * NSPM], &MSK144, &mut |c, _| decode_frame(c, h)).map(|(m, f)| (m, f, false));
        if found.is_none() && self.short && self.recent.len() >= 2 {
            let recent = &self.recent;
            found = spd(&cdat[..8 * NSPM], &MSK40, &mut |c, _| decode40(c, recent)).map(|(m, f)| (m, f, true));
        }
        if found.is_none() {
            // averaging patterns over the 8 frames (ndepth 3)
            for mask in [[1, 1, 1, 1, 0, 0, 0, 0], [0, 0, 1, 1, 1, 1, 0, 0], [1, 1, 1, 1, 1, 0, 0, 0], [1, 1, 1, 1, 1, 1, 1, 0]] {
                let navg = mask.iter().sum::<i32>() as f64;
                let h = &mut self.hashes;
                if let Some(m) = sync(&MSK144, &cdat[..8 * NSPM], &mask, NTOL, 10.0 / navg, 2, FC).and_then(|s| try_peaks(&s, &mut |c| decode_frame(c, h))) {
                    found = Some((m.0, m.1, false));
                    break;
                }
            }
        }
        let Some((msg, fest, short)) = found else {
            self.pnoise = if self.pnoise <= 0.0 || pavg < self.pnoise { pavg } else { 0.9 * self.pnoise + 0.1 * pavg };
            return;
        };
        let snr = if self.pnoise > 0.0 { (10.0 * (pmax / self.pnoise - 1.0).max(1e-3).log10()).round() as i32 } else { 0 }.clamp(-8, 24);
        if !short {
            for call in [&msg.to, &msg.de].into_iter().flatten() {
                let call = call.trim_start_matches('<').trim_end_matches('>').to_string();
                if call.len() >= 3 && !call.starts_with("CQ") && !call.contains("...") {
                    self.recent.retain(|c| *c != call);
                    self.recent.insert(0, call);
                    self.recent.truncate(10);
                }
            }
        }
        let t = self.t;
        self.last.retain(|(_, at)| t - at < 15.0);
        if self.last.iter().any(|(m, _)| *m == msg.text) {
            return;
        }
        self.last.push((msg.text.clone(), t));
        let mut f = msg.to_json();
        f["snr"] = json!(snr);
        f["freq"] = json!(fest.round());
        let key = f["de"].as_str().unwrap_or(&msg.text).to_string();
        self.out.push(("out".into(), json!({ "schema": "msk144", "key": key, "fields": f, "ttl_s": 300 })));
    }
}

/// analytic: the block (scaled by `fac`) → analytic signal, band-passed to 1500 ± 1100 Hz (raised cosine, β = 0.1).
fn analytic(d: &[f32], fac: f32) -> Vec<C> {
    static H: OnceLock<Vec<f64>> = OnceLock::new();
    let h = H.get_or_init(|| {
        let (t, beta, df) = (1.0 / 2000.0, 0.1, FS / NFFT1 as f64);
        (0..=NFFT1 / 2)
            .map(|i| {
                let f = (i as f64 * df - 1500.0).abs();
                if f <= (1.0 - beta) / (2.0 * t) {
                    1.0
                } else if f <= (1.0 + beta) / (2.0 * t) {
                    0.5 * (1.0 + (PI * t / beta * (f - (1.0 - beta) / (2.0 * t))).cos())
                } else {
                    0.0
                }
            })
            .collect()
    });
    let k = 2.0 / NFFT1 as f32 * fac;
    let mut x: Vec<C> = (0..NFFT1).map(|i| c(d.get(i).map_or(0.0, |v| (v * k) as f64), 0.0)).collect();
    fft(&mut x);
    for (i, v) in x.iter_mut().enumerate() {
        // the inverse by conjugation: conj(fft(conj(X)))
        *v = if i <= NFFT1 / 2 { v.scale(h[i]).conj() } else { C::default() };
    }
    x[0] = x[0].scale(0.5);
    fft(&mut x);
    x.iter_mut().for_each(|v| *v = v.conj());
    x
}

/// A frame format: MSK144 (864 samples, sync words at bits 1 and 57) or MSK40 (240 samples, one reversed sync word).
struct Spec {
    nspm: usize,
    /// sync word starts (samples)
    at: &'static [usize],
    s8: [i8; 8],
    /// msk144_freq_search's 48 or msk40_freq_search's 24
    fac: f32,
    /// msk144spd / msk40spd: detection step (samples), threshold, then the sync search's tolerance and step (Hz)
    step: usize,
    thr: f32,
    ntol0: f64,
    delf: f64,
}

const MSK144: Spec = Spec { nspm: NSPM, at: &[0, 336], s8: S8, fac: 48.0, step: 216, thr: 3.0, ntol0: 8.0, delf: 2.0 };
const MSK40: Spec = Spec { nspm: 240, at: &[0], s8: S8R, fac: 24.0, step: 60, thr: 3.5, ntol0: 29.0, delf: 7.2 };

impl Spec {
    /// The FFT of the frame length and the FFT of the sync template (sync words at their places, zeros elsewhere).
    fn tables(&self) -> &'static (Fft, Vec<C>) {
        static T144: OnceLock<(Fft, Vec<C>)> = OnceLock::new();
        static T40: OnceLock<(Fft, Vec<C>)> = OnceLock::new();
        (if self.nspm == NSPM { &T144 } else { &T40 }).get_or_init(|| {
            let cb = sync_wave(&self.s8);
            let mut b = vec![C::default(); self.nspm];
            for &a in self.at {
                b[a..a + 42].copy_from_slice(&cb);
            }
            let f = Fft::new(self.nspm);
            f.run(&mut b, false);
            (f, b)
        })
    }
}

/// What msk144sync finds: the averaged frame mixed to baseband, its frequency, sync peaks (frame starts).
struct Synced {
    c: Vec<C>,
    fest: f64,
    peaks: Vec<usize>,
}

/// msk144sync / msk144_freq_search (msk40sync / msk40_freq_search): the frequency (fc ± ntol by delf) and frame start
/// that maximise the sync correlation of the frames picked by `mask`; None below 1.3.
fn sync(sp: &Spec, cdat: &[C], mask: &[i32], ntol: f64, delf: f64, npeaks: usize, fc: f64) -> Option<Synced> {
    let n = sp.nspm;
    let (fft, bf) = sp.tables();
    let navg = mask.iter().sum::<i32>().max(1) as f32;
    let fac = 1.0 / (sp.fac * navg.sqrt());
    let nf = (ntol / delf).round() as i32;
    let mut best: Option<(f32, f64, Vec<C>, Vec<f32>)> = None;
    for ifr in -nf..=nf {
        let ferr = ifr as f64 * delf;
        let w = 2.0 * PI * (fc + ferr) / FS;
        // Σ frames · e^{-jω(t + n·i)} = e^{-jωt} · Σ frames · e^{-jω·n·i}
        let mut cf = vec![C::default(); n];
        for (i, &m) in mask.iter().enumerate() {
            if m == 1 && (i + 1) * n <= cdat.len() {
                let ph = C::expj(-w * (i * n) as f64);
                for (a, b) in cf.iter_mut().zip(&cdat[i * n..(i + 1) * n]) {
                    *a = *a + *b * ph;
                }
            }
        }
        let (sr, si) = ((-w).cos(), (-w).sin());
        let (mut zr, mut zi) = (1f64, 0f64);
        for v in cf.iter_mut() {
            *v = *v * c(zr, zi);
            (zr, zi) = (zr * sr - zi * si, zr * si + zi * sr);
        }
        // the circular correlation with the sync words, by FFT
        let mut x = cf.clone();
        fft.run(&mut x, false);
        for (a, b) in x.iter_mut().zip(bf) {
            *a = *a * b.conj();
        }
        fft.run(&mut x, true);
        let xcc: Vec<f32> = x.iter().map(|v| (v.abs() / n as f64) as f32).collect();
        let xb = xcc.iter().copied().fold(0.0, f32::max) * fac;
        if best.as_ref().is_none_or(|b| xb > b.0) {
            best = Some((xb, ferr, cf, xcc));
        }
    }
    let (xmax, ferr, c, mut xcc) = best?;
    if !(xmax >= 1.3) {
        return None;
    }
    let mut peaks = vec![];
    for _ in 0..npeaks {
        let (ic, _) = xcc.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1))?;
        peaks.push(ic);
        for v in &mut xcc[ic.saturating_sub(7)..(ic + 8).min(n)] {
            *v = 0.0;
        }
    }
    Some(Synced { c, fest: fc + ferr, peaks })
}

/// Each sync peak and its neighbours as the frame start → `dec`.
fn try_peaks(s: &Synced, dec: &mut impl FnMut(&[C]) -> Option<Msg>) -> Option<(Msg, f64)> {
    let n = s.c.len();
    for &p in &s.peaks {
        for ic0 in [p, p.saturating_sub(1), (p + 1).min(n - 1)] {
            let mut ct = s.c.clone();
            ct.rotate_left(ic0);
            if let Some(m) = dec(&ct) {
                return Some((m, s.fest));
            }
        }
    }
    None
}

/// Soft bits of a frame (6 samples a bit, odd bits on Q half a bit early) after the phase of its sync words.
fn softbits(c: &[C], sp: &Spec) -> Vec<f32> {
    let n = c.len();
    let cb = sync_wave(&sp.s8);
    let mut z = C::default();
    for &a in sp.at {
        for k in 0..42 {
            z = z + c[a + k] * cb[k].conj();
        }
    }
    let ph = C::expj(-(z.im as f64).atan2(z.re as f64));
    let c: Vec<C> = c.iter().map(|v| *v * ph).collect();
    let p = pp();
    let nb = n / 6;
    let mut sb = vec![0f32; nb];
    sb[0] = (0..6).map(|i| c[i].im as f32 * p[6 + i]).sum::<f32>() + (0..6).map(|i| c[n - 6 + i].im as f32 * p[i]).sum::<f32>();
    sb[1] = (0..12).map(|i| c[i].re as f32 * p[i]).sum();
    for i in 2..=nb / 2 {
        let a = (i - 1) * 12 - 6;
        sb[2 * i - 2] = (0..12).map(|k| c[a + k].im as f32 * p[k]).sum();
        let b = (i - 1) * 12;
        sb[2 * i - 1] = (0..12).map(|k| c[b + k].re as f32 * p[k]).sum();
    }
    sb
}

/// The sync bits that do not read, over the frame's sync words.
fn bad_sync(sb: &[f32], sp: &Spec) -> usize {
    sp.at.iter().map(|&a| (0..8).filter(|&i| (sb[a / 6 + i] >= 0.0) as i8 != sp.s8[i]).count()).sum()
}

/// msk144decodeframe
fn decode_frame(c: &[C], h: &mut Hashes) -> Option<Msg> {
    let mut sb = softbits(c, &MSK144);
    if bad_sync(&sb, &MSK144) > 4 {
        return None;
    }
    super::wsjt::normalize(&mut sb);
    let sig2 = 0.6f32 * 0.6;
    let llr: Vec<f32> = sb[8..56].iter().chain(&sb[64..144]).map(|v| 2.0 * v / sig2).collect();
    let ok = |m: &[u8]| {
        let mut b = m[..77].to_vec();
        b.extend([0; 6]);
        crc_bits(&b, POLY13, 13) as u64 == num(&m[77..90])
    };
    // bpdecode128_90: belief propagation only, 10 iterations
    let d = l90().decode(&llr, &[], 10, -1, 0, &ok).filter(|d| d.hard < 18)?;
    let m = &d.cw[..77];
    let (n3, i3) = (num(&m[71..74]), num(&m[74..77]));
    if (i3 == 0 && [1, 3, 4].contains(&n3)) || (i3 == 0 && n3 > 5) || i3 == 3 || i3 > 5 {
        return None;
    }
    unpack77(m, h)
}

/// msk144spd (msk40spd): pings found on the squared signal (MSK² has lines at 2000 and 4000 Hz), then each one's three
/// frames synchronised and decoded with 6 averaging patterns. `dec(frame, xsnr)`.
fn spd(cbig: &[C], sp: &Spec, dec: &mut impl FnMut(&[C], f32) -> Option<Msg>) -> Option<(Msg, f64)> {
    let (n, nspm) = (cbig.len(), sp.nspm);
    let nstep = (n - nspm) / sp.step;
    let (fft, _) = sp.tables();
    let df = FS / nspm as f64;
    let rcw: Vec<f32> = (0..12).map(|i| ((1.0 - (i as f64 * PI / 12.0).cos()) / 2.0) as f32).collect();
    let (nfhi, nflo) = (2.0 * (FC + 500.0), 2.0 * (FC - 500.0));
    let r = |f: f64| (f / df).round() as usize;
    let (ih, il) = ((r(nfhi - 2.0 * NTOL), r(nfhi + 2.0 * NTOL)), (r(nflo - 2.0 * NTOL), r(nflo + 2.0 * NTOL)));
    let (i2000, i4000) = (r(nflo) as f64, r(nfhi) as f64);
    let (mut det, mut det2, mut fer) = (vec![0f32; nstep], vec![0f32; nstep], vec![0f64; nstep]);
    for istp in 0..nstep {
        let ns = sp.step * istp;
        let mut t: Vec<C> = cbig[ns..ns + nspm].iter().map(|v| *v * *v).collect();
        for i in 0..12 {
            t[i] = t[i].scale(rcw[i] as f64);
            t[nspm - 12 + i] = t[nspm - 12 + i].scale(rcw[11 - i] as f64);
        }
        fft.run(&mut t, false);
        let spec: Vec<f32> = t.iter().map(|v| v.norm() as f32).collect();
        let peak = |(a, b): (usize, usize)| {
            let k = (a..=b).max_by(|&x, &y| spec[x].total_cmp(&spec[y])).unwrap_or(a);
            let den = t[k].scale(2.0) - t[k - 1] - t[k + 1];
            let q = t[k - 1] - t[k + 1];
            let dd = den.norm();
            let delta = if dd > 0.0 { -((q.re * den.re + q.im * den.im) / dd) } else { 0.0 };
            let avg = ((a..=b).map(|i| spec[i]).sum::<f32>() - spec[k]) / (b - a + 1) as f32;
            (k as f64 + delta as f64, spec[k], spec[k] / (avg + 0.01))
        };
        let (kh, ah, trh) = peak(ih);
        let (kl, al, trl) = peak(il);
        det[istp] = ah.max(al);
        det2[istp] = trh.max(trl);
        fer[istp] = if ah >= al { (kh - i4000) * df / 2.0 } else { (kl - i2000) * df / 2.0 };
    }
    let mut srt = det.clone();
    srt.sort_by(f32::total_cmp);
    let xmed = srt[(nstep / 4).max(1) - 1].max(1e-30);
    det.iter_mut().for_each(|v| *v /= xmed);
    // (start, frequency error, xsnr)
    let mut cands: Vec<(usize, f64, f32)> = vec![];
    for (dv, thr) in [(&mut det, sp.thr), (&mut det2, 12.0)] {
        if cands.len() >= 3 {
            break;
        }
        for _ in 0..5 - cands.len() {
            let (i, &v) = dv.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1))?;
            if v < thr {
                break;
            }
            if fer[i].abs() <= NTOL {
                cands.push((sp.step * i + 1, fer[i], 12.0 * v.log10() / 2.0 - 9.0));
            }
            dv[i] = 0.0;
        }
    }
    for (start, ferr, xsnr) in cands {
        let ib = start.saturating_sub(nspm).min(n - 3 * nspm);
        let cdat = &cbig[ib..ib + 3 * nspm];
        for mask in [[0, 1, 0], [1, 0, 0], [0, 0, 1], [1, 1, 0], [0, 1, 1], [1, 1, 1]] {
            if let Some(m) = sync(sp, cdat, &mask, sp.ntol0, sp.delf, 2, FC + ferr).and_then(|s| try_peaks(&s, &mut |c| dec(c, xsnr))) {
                return Some(m);
            }
        }
    }
    None
}

// ---------- short messages (MSK40) ----------
const RPT: [&str; 16] = ["-03", "+00", "+03", "+06", "+10", "+13", "+16", "R-03", "R+00", "R+03", "R+06", "R+10", "R+13", "R+16", "RRR", "73"];
const G40: [u16; 16] = [0x4428, 0x5a6b, 0x1b04, 0x2c12, 0x60c4, 0x1071, 0xbe6a, 0x36dd, 0xc580, 0xad9a, 0xeca2, 0x7843, 0x332e, 0xa685, 0x5906, 0x1efe];
const COLORDER: [usize; 32] = [4, 1, 2, 3, 0, 8, 6, 10, 13, 28, 20, 23, 17, 15, 27, 25, 16, 12, 18, 19, 7, 21, 22, 11, 24, 5, 26, 14, 9, 29, 30, 31];

/// encode_msk40: 16 message bits (12-bit hash, 4-bit report) → 32 code bits.
pub fn encode40(ig: u16) -> [u8; 32] {
    let msg: Vec<u8> = (0..16).map(|i| ((ig >> (15 - i)) & 1) as u8).collect();
    let mut t = [0u8; 32];
    for i in 0..16 {
        t[i] = (0..16).fold(0, |a, j| a ^ (((G40[i] >> (15 - j)) & 1) as u8 & msg[j]));
        t[16 + i] = msg[i];
    }
    let mut cw = [0u8; 32];
    for i in 0..32 {
        cw[COLORDER[i]] = t[i];
    }
    cw
}

/// lookup3's hashlittle (Bob Jenkins, public domain), as WSJT-X's nhash.c.
pub fn lookup3(k: &[u8], initval: u32) -> u32 {
    let rot = |x: u32, n: u32| x.rotate_left(n);
    let mut a = 0xdeadbeefu32.wrapping_add(k.len() as u32).wrapping_add(initval);
    let (mut b, mut c) = (a, a);
    let w = |i: usize| (0..4).fold(0u32, |v, j| v | (k.get(i + j).copied().unwrap_or(0) as u32) << (8 * j));
    let mut i = 0;
    while k.len() - i > 12 {
        a = a.wrapping_add(w(i));
        b = b.wrapping_add(w(i + 4));
        c = c.wrapping_add(w(i + 8));
        a = a.wrapping_sub(c) ^ rot(c, 4);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ rot(a, 6);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ rot(b, 8);
        b = b.wrapping_add(a);
        a = a.wrapping_sub(c) ^ rot(c, 16);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a) ^ rot(a, 19);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b) ^ rot(b, 4);
        b = b.wrapping_add(a);
        i += 12;
    }
    if k.len() == i {
        return c;
    }
    // the last 1-12 bytes, zero-padded
    a = a.wrapping_add(w(i));
    if k.len() - i > 4 {
        b = b.wrapping_add(w(i + 4));
    }
    if k.len() - i > 8 {
        c = c.wrapping_add(w(i + 8));
    }
    c = (c ^ b).wrapping_sub(rot(b, 14));
    a = (a ^ c).wrapping_sub(rot(c, 11));
    b = (b ^ a).wrapping_sub(rot(a, 25));
    c = (c ^ b).wrapping_sub(rot(b, 16));
    a = (a ^ c).wrapping_sub(rot(c, 4));
    b = (b ^ a).wrapping_sub(rot(a, 14));
    (c ^ b).wrapping_sub(rot(b, 24))
}

/// WSJT-X's hash() of "CALL1 CALL2" (blank-padded to 37 characters, initval 146), 12 bits.
pub fn hash12(pair: &str) -> u16 {
    let mut k = [b' '; 37];
    for (d, s) in k.iter_mut().zip(pair.bytes()) {
        *d = s;
    }
    (lookup3(&k, 146) & 4095) as u16
}

/// msk40decodeframe's acceptance (sync ≤ 3 errors; ≤ 4 hard errors and < 0.65 weighted against the codeword) for the
/// closest codeword of a pair of recent calls with a report from R-03 on.
fn decode40(c: &[C], recent: &[String]) -> Option<Msg> {
    let mut sb = softbits(c, &MSK40);
    if bad_sync(&sb, &MSK40) > 3 {
        return None;
    }
    super::wsjt::normalize(&mut sb);
    let hard: Vec<u8> = sb[8..40].iter().map(|&v| (v >= 0.0) as u8).collect();
    let mut best: Option<(f32, usize, &String, &String, u16)> = None;
    for a in recent {
        for b in recent.iter().filter(|b| *b != a) {
            let hh = hash12(&format!("{a} {b}"));
            for r in 7..16u16 {
                let cw = encode40(hh << 4 | r);
                let (mut cord, mut nh) = (0f32, 0);
                for k in 0..32 {
                    if cw[k] != hard[k] {
                        cord += sb[8 + k].abs();
                        nh += 1;
                    }
                }
                if best.is_none_or(|x| cord < x.0) {
                    best = Some((cord, nh, a, b, r));
                }
            }
        }
    }
    let (cord, nh, a, b, r) = best?;
    if nh > 4 || cord >= 0.65 {
        return None;
    }
    let rp = RPT[r as usize];
    Some(Msg { text: format!("<{a} {b}> {rp}"), to: Some(a.clone()), de: Some(b.clone()), extra: Some(rp.into()), grid: None })
}

include!("msk144_tables.rs");

#[cfg(test)]
mod tests {
    use super::super::pack77::tx::pack77;
    use super::super::wsjt::bits_of;
    use super::*;

    /// genmsk_128_90's frame (or genmsk40's) as I/Q half-sine pulses, then on a carrier: `frames` frames from `start` s.
    fn ping(bits: &[u8], f: f64, start: f64, frames: usize, amp: f32, len: f64, noise: f32, seed: u64) -> Vec<f32> {
        let n = bits.len() * 6;
        let p = pp();
        let b: Vec<f32> = bits.iter().map(|&x| 2.0 * x as f32 - 1.0).collect();
        let (mut xi, mut xq) = (vec![0f32; n], vec![0f32; n]);
        for k in 0..6 {
            xq[k] = p[6 + k] * b[0];
            xq[n - 6 + k] = p[k] * b[0];
        }
        for i in 1..bits.len() / 2 {
            let is = (i - 1) * 12 + 6;
            xq[is..is + 12].copy_from_slice(&p.map(|v| v * b[2 * i]));
        }
        for i in 0..bits.len() / 2 {
            xi[i * 12..i * 12 + 12].copy_from_slice(&p.map(|v| v * b[2 * i + 1]));
        }
        let mut out = vec![0f32; (len * FS) as usize];
        let s0 = (start * FS) as usize;
        let mut r = crate::dsp::Rng(seed);
        for (k, o) in out.iter_mut().enumerate() {
            if k >= s0 && k < s0 + frames * n {
                let j = (k - s0) % n;
                let ph = 2.0 * PI * f * k as f64 / FS;
                *o = amp * (xi[j] * ph.cos() as f32 - xq[j] * ph.sin() as f32);
            }
            *o += noise * r.gauss();
        }
        out
    }

    fn frame144(msg: &str) -> Vec<u8> {
        let m77 = pack77(msg);
        let mut b = m77.clone();
        b.extend([0; 6]);
        let mut m = m77;
        m.extend(bits_of(crc_bits(&b, POLY13, 13) as u64, 13));
        let cw = l90().encode(&m);
        [&S8.map(|v| v as u8)[..], &cw[..48], &S8.map(|v| v as u8)[..], &cw[48..]].concat()
    }

    fn run(n: &mut Msk, a: &[f32], rate: f64) -> Vec<Value> {
        let mut r = vec![];
        for b in a.chunks(4096) {
            n.push("in", b, Meta { rate, center: 0.0 });
            r.extend(n.take().into_iter().map(|x| x.1));
        }
        r
    }

    #[test]
    fn a_ping_decodes_once() {
        // 0.1 s ping (a single frame is 72 ms) 20 Hz off, in noise; then the same message again 3 s later: one record
        let bits = frame144("K1ABC W9XYZ R-07");
        let mut a = ping(&bits, 1520.0, 1.03, 2, 1.0, 6.0, 0.25, 1);
        let b = ping(&bits, 1520.0, 4.2, 3, 1.0, 6.0, 0.0, 2);
        a.iter_mut().zip(b).for_each(|(x, y)| *x += y);
        let mut n = Msk::default();
        let r = run(&mut n, &a, FS);
        assert_eq!(r.len(), 1, "{r:?}");
        let f = &r[0]["fields"];
        assert_eq!(f["text"], "K1ABC W9XYZ R-07");
        assert!((f["freq"].as_f64().unwrap() - 1520.0).abs() < 4.0, "{f}");
    }

    #[test]
    fn a_weak_steady_signal_decodes_by_averaging() {
        let bits = frame144("CQ K1ABC FN42");
        let a = ping(&bits, 1490.0, 0.0, 80, 0.25, 6.0, 0.5, 3);
        let mut a48: Vec<f32> = vec![];
        for v in &a {
            a48.extend([*v; 4]);
        }
        let r = run(&mut Msk::default(), &a48, 48000.0);
        assert!(r.iter().any(|x| x["fields"]["text"] == "CQ K1ABC FN42"), "{r:?}");
    }

    #[test]
    fn short_messages_once_the_calls_are_known() {
        let mut n = Msk::default();
        n.param("short", &json!(true));
        let a = ping(&frame144("K1ABC W9XYZ -05"), 1500.0, 0.5, 3, 1.0, 2.0, 0.1, 4);
        assert_eq!(run(&mut n, &a, FS).len(), 1);
        let ig = hash12("K1ABC W9XYZ") << 4 | 9; // R+03
        let cw = encode40(ig);
        let bits: Vec<u8> = S8R.iter().map(|&v| v as u8).chain(cw).collect();
        let a = ping(&bits, 1510.0, 0.3, 12, 1.0, 2.0, 0.1, 5);
        let r = run(&mut n, &a, FS);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["fields"]["text"], "<K1ABC W9XYZ> R+03");
        // noise with the calls known: nothing
        let a = ping(&bits, 1510.0, 0.0, 0, 1.0, 20.0, 0.3, 6);
        assert!(run(&mut n, &a, FS).is_empty());
    }

    #[test]
    fn nhash_matches_lookup3() {
        // lookup3.c's own self-test values
        assert_eq!(lookup3(b"Four score and seven years ago", 0), 0x17770551);
        assert_eq!(lookup3(b"Four score and seven years ago", 1), 0xcd628161);
        assert_eq!(lookup3(b"", 0), 0xdeadbeef);
    }
}
