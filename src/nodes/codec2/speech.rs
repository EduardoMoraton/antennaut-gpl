//! The Codec 2 speech decoder for the two modes FreeDV uses here: 700C (newamp1: two-stage rate-K VQ, minimum-phase
//! synthesis) and 1300 (scalar LSPs, LPC spectrum). From codec2: codec2.c (codec2_decode_700c, codec2_decode_1300,
//! synthesise_one_frame, ear_protection, codec2_rebuild_spare_bit), newamp1.c, sine.c (c2const_create,
//! make_synthesis_window, synthesise, codec2_rand), phase.c (phase_synth_zero_order, mag_to_phase, sample_phase),
//! postfilter.c, quantise.c (decode_log_Wo, decode_Wo, decode_energy, decode_lsps_scalar, check_lsp_order,
//! bw_expand_lsps, aks_to_M2, lpc_post_filter, apply_lpc_correction), interp.c (interp_Wo2, interp_energy2,
//! interpolate_lsp_ver2), lsp.c (lsp_to_lpc) and pack.c (unpack_natural_or_gray); codebooks in codebook.rs.
//! Copyright (C) 2009-2020 David Rowe. LGPL-2.1, used here under GPL-3.0-or-later.
use super::codebook::{ENERGY, LSP, VQ1, VQ2};
use super::{fft, fftr, fftri, ifft, C};

const PI: f64 = 3.141592654;
const TWO_PI: f64 = 6.283185307;
const M_PI: f64 = std::f64::consts::PI;
const N_SAMP: usize = 80;
const TW: usize = 40;
const FFT_DEC: usize = 512;
const MAX_AMP: usize = 160;
const K: usize = 20;
const LPC_ORD: usize = 10;
const WO_MIN: f64 = TWO_PI / 160.0;
const WO_MAX: f64 = TWO_PI / 20.0;
const LSP_BITS: [usize; 10] = [4, 4, 4, 4, 4, 4, 4, 3, 3, 2];

#[derive(Clone)]
struct Model {
    wo: f64,
    l: usize,
    a: [f64; MAX_AMP + 1],
    phi: [f64; MAX_AMP + 1],
    voiced: bool,
}

impl Default for Model {
    fn default() -> Model {
        Model { wo: 0.0, l: 0, a: [0.0; MAX_AMP + 1], phi: [0.0; MAX_AMP + 1], voiced: false }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub enum Mode {
    C700,
    C1300,
}

pub struct Decoder {
    mode: Mode,
    ex_phase: f64,
    bg_est: f64,
    sn_: [f64; 2 * N_SAMP],
    pn: [f64; 2 * N_SAMP],
    rand: u64,
    freqs_k: [f64; K],
    prev_rate_k: [f64; K],
    wo_left: f64,
    voicing_left: bool,
    prev_model: Model,
    prev_lsps: [f64; LPC_ORD],
    prev_e: f64,
}

/// unpack_natural_or_gray over unpacked bits, MSB first.
fn field(bits: &[u8], at: &mut usize, n: usize, gray: bool) -> usize {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | (bits.get(*at).copied().unwrap_or(0) & 1) as usize;
        *at += 1;
    }
    if gray {
        let mut t = v ^ (v >> 8);
        t ^= t >> 4;
        t ^= t >> 2;
        t ^= t >> 1;
        v = t;
    }
    v
}

/// interp_para: parabolic interpolation of (xp, yp) at x.
fn interp_para(xp: &[f64], yp: &[f64], x: &[f64]) -> Vec<f64> {
    let np = xp.len();
    let mut k = 0;
    x.iter()
        .map(|&xi| {
            while xp[k + 1] < xi && k < np - 3 {
                k += 1;
            }
            let (x1, y1, x2, y2, x3, y3) = (xp[k], yp[k], xp[k + 1], yp[k + 1], xp[k + 2], yp[k + 2]);
            let a = ((y3 - y2) / (x3 - x2) - (y2 - y1) / (x2 - x1)) / (x3 - x1);
            let b = ((y3 - y2) / (x3 - x2) * (x2 - x1) + (y2 - y1) / (x2 - x1) * (x3 - x2)) / (x3 - x1);
            a * (xi - x2) * (xi - x2) + b * (xi - x2) + y2
        })
        .collect()
}

fn ftomel(f: f64) -> f64 {
    (2595.0 * (1.0 + f / 700.0).log10() + 0.5).floor()
}

impl Decoder {
    pub fn new(mode: Mode) -> Decoder {
        let mut pn = [0f64; 2 * N_SAMP];
        let mut win = 0.0;
        for p in pn.iter_mut().take(N_SAMP / 2 + TW).skip(N_SAMP / 2 - TW) {
            *p = win;
            win += 1.0 / (2 * TW) as f64;
        }
        win = 1.0;
        for p in pn.iter_mut().take(3 * N_SAMP / 2 + TW).skip(3 * N_SAMP / 2 - TW) {
            *p = win;
            win -= 1.0 / (2 * TW) as f64;
        }
        let (m0, m1) = (ftomel(200.0), ftomel(3700.0));
        let step = (m1 - m0) / (K - 1) as f64;
        let mut freqs_k = [0f64; K];
        for (k, f) in freqs_k.iter_mut().enumerate() {
            *f = 0.7 * (10f64.powf((m0 + step * k as f64) / 2595.0) - 1.0);
        }
        let wo = TWO_PI / 160.0;
        let prev_model = Model { wo, l: (PI / wo) as usize, ..Model::default() };
        Decoder {
            mode,
            ex_phase: 0.0,
            bg_est: 0.0,
            sn_: [0.0; 2 * N_SAMP],
            pn,
            rand: 1,
            freqs_k,
            prev_rate_k: [0.0; K],
            wo_left: 0.0,
            voicing_left: false,
            prev_model,
            prev_lsps: std::array::from_fn(|i| i as f64 * PI / (LPC_ORD + 1) as f64),
            prev_e: 1.0,
        }
    }

    pub fn bits_per_frame(&self) -> usize {
        match self.mode {
            Mode::C700 => 28,
            Mode::C1300 => 52,
        }
    }

    /// codec2_rand.
    fn rand(&mut self) -> f64 {
        self.rand = self.rand.wrapping_mul(1103515245).wrapping_add(12345);
        ((self.rand / 65536) as u32 % 32768) as f64
    }

    /// One codec frame (unpacked bits) to 320 samples (40 ms at 8 kHz), in codec2's 16-bit scale.
    pub fn decode(&mut self, bits: &[u8]) -> Vec<f64> {
        match self.mode {
            Mode::C700 => self.decode_700c(bits),
            Mode::C1300 => self.decode_1300(bits),
        }
    }

    fn decode_700c(&mut self, bits: &[u8]) -> Vec<f64> {
        let mut at = 0;
        let idx: Vec<usize> = [9, 9, 4, 6].iter().map(|&n| field(bits, &mut at, n, false)).collect();
        // newamp1_indexes_to_rate_K_vec, with its post filter
        let mut v: [f64; K] = std::array::from_fn(|k| VQ1[K * idx[0] + k] as f64 + VQ2[K * idx[1] + k] as f64);
        let (mut eb, mut ea) = (0.0f64, 0.0f64);
        let pre: [f64; K] = std::array::from_fn(|k| 20.0 * (self.freqs_k[k] / 0.3).log10());
        for k in 0..K {
            v[k] += pre[k];
            eb += 10f64.powf(v[k] / 10.0);
            v[k] *= 1.5;
            ea += 10f64.powf(v[k] / 10.0);
        }
        let gdb = 10.0 * (ea / eb).log10();
        let mean = ENERGY[idx[2]] as f64;
        let right: [f64; K] = std::array::from_fn(|k| v[k] - gdb - pre[k] + mean);
        let (wo_r, voiced_r) = if idx[3] > 0 {
            let step = (WO_MAX.log10() - WO_MIN.log10()) / 64.0;
            (10f64.powf(WO_MIN.log10() + step * idx[3] as f64), true)
        } else {
            (2.0 * M_PI / 100.0, false)
        };
        // interp_Wo_v
        let unv = 2.0 * M_PI / 100.0;
        let (wl, vl) = (self.wo_left, self.voicing_left);
        let (wo, vo): ([f64; 4], [bool; 4]) = match (vl, voiced_r) {
            (false, false) => ([unv; 4], [false; 4]),
            (true, false) => ([wl, wl, unv, unv], [true, true, false, false]),
            (false, true) => ([unv, unv, wo_r, wo_r], [false, false, true, true]),
            (true, true) => (std::array::from_fn(|i| {
                let c = 1.0 - i as f64 / 4.0;
                wl * c + wo_r * (1.0 - c)
            }), [true; 4]),
        };
        let mut out = Vec::with_capacity(4 * N_SAMP);
        for i in 0..4 {
            let c = 1.0 - i as f64 / 4.0;
            let surf: [f64; K] = std::array::from_fn(|k| self.prev_rate_k[k] * c + right[k] * (1.0 - c));
            let mut m = Model { wo: wo[i], l: (M_PI / wo[i]).floor() as usize, voiced: vo[i], ..Model::default() };
            m.l = m.l.min(MAX_AMP);
            // resample_rate_L
            let mut xk = vec![0.0];
            xk.extend_from_slice(&self.freqs_k);
            xk.push(4.0);
            let mut yk = vec![0.0];
            yk.extend_from_slice(&surf);
            yk.push(0.0);
            let fl: Vec<f64> = (1..=m.l).map(|j| j as f64 * m.wo * 4.0 / M_PI).collect();
            for (j, a) in interp_para(&xk, &yk, &fl).iter().enumerate() {
                m.a[j + 1] = 10f64.powf(a / 20.0);
            }
            let h = Self::determine_phase(&m, &fl);
            out.extend(self.synth(&mut m, &h, 1.5));
        }
        self.prev_rate_k = right;
        self.wo_left = wo_r;
        self.voicing_left = voiced_r;
        out
    }

    /// determine_phase + mag_to_phase: minimum phase from the rate-L magnitudes, sampled at the harmonics.
    fn determine_phase(m: &Model, fl: &[f64]) -> Vec<C> {
        const NFFT: usize = 128;
        const NS: usize = NFFT / 2 + 1;
        let amdb: Vec<f64> = (1..=m.l).map(|j| 20.0 * m.a[j].max(1e-30).log10()).collect();
        let sf: Vec<f64> = (0..NS).map(|i| 8.0 * i as f64 / NFFT as f64).collect();
        let g = interp_para(fl, &amdb, &sf);
        let mut sdb = vec![C::default(); NFFT];
        sdb[0] = C::new(g[0], 0.0);
        for i in 1..NS {
            sdb[i] = C::new(g[i], 0.0);
            sdb[NFFT - i] = C::new(g[i], 0.0);
        }
        ifft(&mut sdb);
        let c: Vec<C> = sdb.iter().map(|v| *v * (1.0 / NFFT as f64)).collect();
        let mut cf = vec![C::default(); NFFT];
        cf[0] = c[0];
        for i in 1..NS - 1 {
            cf[i] = c[i] + c[NFFT - i];
        }
        cf[NS - 1] = c[NS - 1];
        fft(&mut cf);
        let scale = 20.0 / 10f64.ln();
        let mut h = vec![C::default(); MAX_AMP + 1];
        for (j, hj) in h.iter_mut().enumerate().take(m.l + 1).skip(1) {
            let b = ((0.5 + j as f64 * m.wo * NFFT as f64 / (2.0 * M_PI)).floor() as usize).min(NS - 1);
            *hj = C::expj(cf[b].im / scale);
        }
        h
    }

    fn decode_1300(&mut self, bits: &[u8]) -> Vec<f64> {
        let mut at = 0;
        let mut model: [Model; 4] = std::array::from_fn(|_| Model::default());
        for m in model.iter_mut() {
            m.voiced = field(bits, &mut at, 1, true) == 1;
        }
        let wo_index = field(bits, &mut at, 7, true);
        model[3].wo = WO_MIN + (WO_MAX - WO_MIN) / 128.0 * wo_index as f64;
        model[3].l = ((PI / model[3].wo) as usize).min(MAX_AMP);
        let e_index = field(bits, &mut at, 5, true);
        let mut e = [0f64; 4];
        e[3] = 10f64.powf((-10.0 + 50.0 / 32.0 * e_index as f64) / 10.0);
        let mut lsps = [[0f64; LPC_ORD]; 4];
        for i in 0..LPC_ORD {
            let ix = field(bits, &mut at, LSP_BITS[i], true);
            lsps[3][i] = (PI / 4000.0) * LSP[i].get(ix).map_or(0.0, |&v| v as f64);
        }
        check_lsp_order(&mut lsps[3]);
        bw_expand_lsps(&mut lsps[3], 50.0, 100.0);
        let next = model[3].clone();
        for i in 0..3 {
            let w = 0.25 * (i + 1) as f64;
            for k in 0..LPC_ORD {
                lsps[i][k] = (1.0 - w) * self.prev_lsps[k] + w * lsps[3][k];
            }
            // interp_Wo2
            let (p, m) = (&self.prev_model, &mut model[i]);
            if m.voiced && !p.voiced && !next.voiced {
                m.voiced = false;
            }
            m.wo = if m.voiced {
                match (p.voiced, next.voiced) {
                    (true, true) => (1.0 - w) * p.wo + w * next.wo,
                    (false, true) => next.wo,
                    _ => p.wo,
                }
            } else {
                WO_MIN
            };
            m.l = ((PI / m.wo) as usize).min(MAX_AMP);
            e[i] = 10f64.powf((1.0 - w) * self.prev_e.log10() + w * e[3].log10());
        }
        let mut out = Vec::with_capacity(4 * N_SAMP);
        for i in 0..4 {
            let ak = lsp_to_lpc(&lsps[i]);
            let aw = aks_to_m2(&ak, &mut model[i], e[i]);
            if model[i].wo < PI * 150.0 / 4000.0 {
                model[i].a[1] *= 0.032;
            }
            // sample_phase: the synthesis filter 1/A has the opposite phase of A
            let r = TWO_PI / 512.0;
            let mut h = vec![C::default(); MAX_AMP + 1];
            for (j, hj) in h.iter_mut().enumerate().take(model[i].l + 1).skip(1) {
                let b = ((j as f64 * model[i].wo / r + 0.5) as usize).min(aw.len() - 1);
                *hj = aw[b].conj();
            }
            let mut m = model[i].clone();
            out.extend(self.synth(&mut m, &h, 1.0));
        }
        self.prev_model = model[3].clone();
        self.prev_e = e[3];
        self.prev_lsps = lsps[3];
        out
    }

    /// synthesise_one_frame: phase_synth_zero_order, postfilter, synthesise, gain, ear_protection.
    fn synth(&mut self, m: &mut Model, h: &[C], gain: f64) -> Vec<f64> {
        self.ex_phase += m.wo * N_SAMP as f64;
        self.ex_phase -= TWO_PI * (self.ex_phase / TWO_PI + 0.5).floor();
        for j in 1..=m.l {
            let ex = if m.voiced { C::expj(self.ex_phase * j as f64) } else { C::expj(TWO_PI * self.rand() / 32767.0) };
            let a = h[j] * ex;
            m.phi[j] = a.im.atan2(a.re + 1e-12);
        }
        // postfilter: harmonics under the background noise estimate get random phases
        let e = 10.0 * ((1e-12 + (1..=m.l).map(|j| m.a[j] * m.a[j]).sum::<f64>()) / m.l.max(1) as f64).log10();
        if e < 40.0 && !m.voiced {
            self.bg_est = self.bg_est * 0.9 + e * 0.1;
        }
        let thresh = 10f64.powf((self.bg_est + 6.0) / 20.0);
        if m.voiced {
            for j in 1..=m.l {
                if m.a[j] < thresh {
                    m.phi[j] = (TWO_PI / 32767.0) * self.rand();
                }
            }
        }
        // synthesise: overlap-add of an inverse FFT
        self.sn_.copy_within(N_SAMP..2 * N_SAMP, 0);
        self.sn_[N_SAMP - 1] = 0.0;
        let mut sw = vec![C::default(); FFT_DEC / 2 + 1];
        for l in 1..=m.l {
            let b = ((l as f64 * m.wo * FFT_DEC as f64 / TWO_PI + 0.5) as usize).min(FFT_DEC / 2 - 1);
            sw[b] = C::expj(m.phi[l]) * m.a[l];
        }
        let s = fftri(&sw, FFT_DEC);
        for i in 0..N_SAMP - 1 {
            self.sn_[i] += s[FFT_DEC - N_SAMP + 1 + i] * self.pn[i];
        }
        for (j, i) in (N_SAMP - 1..2 * N_SAMP).enumerate() {
            self.sn_[i] = s[j] * self.pn[i];
        }
        let mut out: Vec<f64> = self.sn_[..N_SAMP].iter().map(|v| v * gain).collect();
        // ear_protection: x dB over 30000 → 2x dB down
        let over = out.iter().fold(0.0f64, |a, &v| a.max(v)) / 30000.0;
        if over > 1.0 {
            let g = 1.0 / (over * over);
            out.iter_mut().for_each(|v| *v *= g);
        }
        out.iter_mut().for_each(|v| *v = v.clamp(-32767.0, 32767.0));
        out
    }
}

fn check_lsp_order(lsp: &mut [f64; LPC_ORD]) {
    let mut i = 1;
    let mut guard = 0;
    while i < LPC_ORD && guard < 1000 {
        if lsp[i] < lsp[i - 1] {
            let t = lsp[i - 1];
            lsp[i - 1] = lsp[i] - 0.1;
            lsp[i] = t + 0.1;
            i = 1; // codec2 restarts the check (from i = 2 after its loop increment)
            guard += 1;
        }
        i += 1;
    }
}

fn bw_expand_lsps(lsp: &mut [f64; LPC_ORD], low: f64, high: f64) {
    for i in 1..LPC_ORD {
        let sep = if i < 4 { low } else { high } * (PI / 4000.0);
        if lsp[i] - lsp[i - 1] < sep {
            lsp[i] = lsp[i - 1] + sep;
        }
    }
}

/// lsp.c lsp_to_lpc.
fn lsp_to_lpc(lsp: &[f64; LPC_ORD]) -> [f64; LPC_ORD + 1] {
    let freq: Vec<f64> = lsp.iter().map(|v| v.cos()).collect();
    let mut wp = [0f64; 4 * LPC_ORD + 2];
    let mut ak = [0f64; LPC_ORD + 1];
    let (mut xin1, mut xin2) = (1.0f64, 1.0f64);
    for a in ak.iter_mut() {
        let mut n4 = 0;
        for i in 0..LPC_ORD / 2 {
            let n1 = i * 4;
            let (n2, n3) = (n1 + 1, n1 + 2);
            n4 = n1 + 3;
            let xout1 = xin1 - 2.0 * freq[2 * i] * wp[n1] + wp[n2];
            let xout2 = xin2 - 2.0 * freq[2 * i + 1] * wp[n3] + wp[n4];
            wp[n2] = wp[n1];
            wp[n4] = wp[n3];
            wp[n1] = xin1;
            wp[n3] = xin2;
            xin1 = xout1;
            xin2 = xout2;
        }
        let xout1 = xin1 + wp[n4 + 1];
        let xout2 = xin2 - wp[n4 + 2];
        *a = (xout1 + xout2) * 0.5;
        wp[n4 + 1] = xin1;
        wp[n4 + 2] = xin2;
        xin1 = 0.0;
        xin2 = 0.0;
    }
    ak
}

/// aks_to_M2 with lpc_post_filter (beta 0.2, gamma 0.5, bass boost): harmonic amplitudes from the LPC spectrum; returns
/// A(e^jw) (257 bins) for sample_phase.
fn aks_to_m2(ak: &[f64; LPC_ORD + 1], m: &mut Model, e: f64) -> Vec<C> {
    const N: usize = 512;
    let mut a = vec![0f64; N];
    a[..=LPC_ORD].copy_from_slice(ak);
    let aw = fftr(&a);
    let mut pw: Vec<f64> = (0..N / 2).map(|i| 1.0 / (aw[i].norm() + 1e-6)).collect();
    // lpc_post_filter
    let mut x = vec![0f64; N];
    x[0] = ak[0];
    let mut coeff = 0.5f64;
    for i in 1..=LPC_ORD {
        x[i] = ak[i] * coeff;
        coeff *= 0.5;
    }
    let ww = fftr(&x);
    let e_before = 1e-4 + pw.iter().sum::<f64>();
    let mut e_after = 1e-4;
    for i in 0..N / 2 {
        let rw = (ww[i].norm() * pw[i]).sqrt();
        let pfw = rw.powf(0.2);
        pw[i] *= pfw * pfw;
        e_after += pw[i];
    }
    let gain = e_before / e_after * e;
    for (i, p) in pw.iter_mut().enumerate() {
        *p *= gain;
        if i < N / 8 {
            *p *= 1.4 * 1.4;
        }
    }
    let r = TWO_PI / N as f64;
    for j in 1..=m.l {
        let am = ((j as f64 - 0.5) * m.wo / r + 0.5) as usize;
        let bm = (((j as f64 + 0.5) * m.wo / r + 0.5) as usize).min(N / 2);
        m.a[j] = pw[am.min(bm)..bm].iter().sum::<f64>().sqrt();
    }
    aw
}

/// codec2_rebuild_spare_bit (1300): the third voicing bit, which FreeDV 1600 uses for text, from its neighbours.
pub fn rebuild_spare_bit_1300(bits: &mut [u8]) {
    if bits.len() > 3 {
        bits[2] = (bits[1] | bits[3]) & 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The decoders on fixed frames: bounded, finite output; louder for a higher energy index; a voiced frame repeats
    /// at the decoded pitch period.
    #[test]
    fn decoders_are_stable_and_follow_their_parameters() {
        for mode in [Mode::C700, Mode::C1300] {
            let mut rng = crate::dsp::Rng(11);
            let mut d = Decoder::new(mode);
            let nb = d.bits_per_frame();
            for _ in 0..200 {
                let bits: Vec<u8> = (0..nb).map(|_| (rng.next() > 0.5) as u8).collect();
                let s = d.decode(&bits);
                assert_eq!(s.len(), 320);
                assert!(s.iter().all(|v| v.is_finite() && v.abs() <= 32767.0));
            }
        }
        // 700C: VQ 0/0, energy index 4 vs 12, Wo index 32 (voiced)
        let frame = |e: usize, w: usize| -> Vec<u8> {
            let v = (0usize << 19) | (e << 6) | w;
            (0..28).rev().map(|i| ((v >> i) & 1) as u8).collect()
        };
        let rms = |e: usize| {
            let mut d = Decoder::new(Mode::C700);
            let mut s = vec![];
            for _ in 0..10 {
                s = d.decode(&frame(e, 32));
            }
            (s.iter().map(|v| v * v).sum::<f64>() / s.len() as f64).sqrt()
        };
        let (lo, hi) = (rms(4), rms(12));
        assert!(hi > lo * 5.0, "{lo} {hi}");
        let mut d = Decoder::new(Mode::C700);
        let mut s = vec![];
        for _ in 0..10 {
            s.extend(d.decode(&frame(12, 32)));
        }
        let s = &s[s.len() - 640..];
        let wo = 10f64.powf(WO_MIN.log10() + (WO_MAX.log10() - WO_MIN.log10()) / 64.0 * 32.0);
        let period = (TWO_PI / wo).round() as usize;
        let ac = |lag: usize| (0..320).map(|i| s[i] * s[i + lag]).sum::<f64>();
        let best = (20..160).max_by(|&a, &b| ac(a).total_cmp(&ac(b))).unwrap();
        assert!(best.abs_diff(period) <= 1 || best.abs_diff(2 * period) <= 2, "pitch {best} vs {period}");
    }
}
