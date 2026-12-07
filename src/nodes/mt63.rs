//! dec.mt63: MT63 (64 differential-BPSK carriers, Walsh-coded 7-bit characters) at 500, 1000 and 2000 Hz, short and
//! long interleave.
//!
//! Ported from fldigi (https://github.com/w1hkj/fldigi): src/mt63/mt63base.cxx (MT63rx, MT63decoder, MT63encoder,
//! MT63tx), src/mt63/dsp.cxx and src/include/dsp.h (the FFT, Walsh transforms, two-pole integrators, selective average,
//! band-pass I/Q splitter and combiner, overlapping window), src/mt63/symbol.dat (the symbol shape),
//! src/mt63/mt63intl.dat (the interleave patterns) and src/mt63/mt63.cxx. Copyright (C) 1999-2004 Pawel Jalocha,
//! SP9VRC; Copyright (C) 2007-2019 Dave Freese, W1HKJ. This program is free software: you can redistribute it and/or
//! modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either
//! version 3 of the License, or (at your option) any later version.
//!
//! As fldigi's receiver: 8 kHz audio through the blackman3 band-pass splitter into complex samples (decimated by 8, 4
//! or 2), a 512-point FFT four times a symbol for the time/frequency synchroniser (squared carriers correlated symbol
//! to symbol, fitted over ±8 carriers), the data FFTs taken where it says (odd carriers half a symbol later), the
//! differential phase normalised by the carrier power, and the Walsh decoder trying ±8 carrier offsets through the
//! de-interleaver, the best by its smoothed SNR. Integration 16 symbols, as fldigi's default. Changes: the squelch is
//! fixed at a decoder SNR of 4 (fldigi's slider; noise sits near 3); the receiver assumes the
//! signal centred on 1500 Hz (fldigi's "centred" setting: the search reaches ±8 carriers, 62 Hz at MT63-500, 125 Hz
//! at 1000, 250 Hz at 2000); and DoCorrelSum adds the imaginary part of each carrier entering its sliding sum where
//! fldigi subtracts it (a slip: the first sum and the parts leaving add and subtract it the usual way). The 8-bit
//! escape (127, then the character − 128) is decoded as Latin-1.
use super::afsk::Resampler;
use crate::dsp::{fft, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::f64::consts::PI;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Mt63::default()) };

const MANIFEST: &str = r#"{"kind": "dec.mt63", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "MT63",
  "help": "MT63 text (64 carriers) from USB audio, signal centred on 1500 Hz", "icon": "audio-lines", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "text"}],
  "params": [{"id": "bw", "type": "enum", "name": "Bandwidth", "unit": "Hz", "default": "1000", "options": [{"id": "500", "name": "500"}, {"id": "1000", "name": "1000"}, {"id": "2000", "name": "2000"}]},
    {"id": "interleave", "type": "enum", "name": "Interleave", "default": "long", "options": [{"id": "short", "name": "Short"}, {"id": "long", "name": "Long"}]}],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["mt63"]}"#;

const FS: f64 = 8000.0;
const CENTRE: f64 = 1500.0;
const WIN: usize = 512; // SymbolLen, the FFT size
const MASK: usize = WIN - 1;
const SEPAR: usize = 200; // SymbolSepar
const CSEP: usize = 4; // DataCarrSepar
const CARR: usize = 64;
const DIV: usize = 4; // SymbolDiv
const STEP: usize = SEPAR / DIV;
const MARGIN: usize = 8; // ScanMargin and DataScanMargin
const INTEG: usize = 16;
const SQUELCH: f64 = 4.0;

/// symbol.dat, the first half (the shape is symmetric: s[512 − i] = s[i]).
#[rustfmt::skip]
const SHAPE: [f64; 257] = [
0.0, 0.00000665, 0.00002657, 0.00005975, 0.00010613, 0.00016562, 0.00023810, 0.00032341, 0.00042134, 0.00053162,
0.00065389, 0.00078773, 0.00093261, 0.00108789, 0.00125283, 0.00142653, 0.00160798, 0.00179599, 0.00198926, 0.00218628,
0.00238542, 0.00258487, 0.00278264, 0.00297662, 0.00316452, 0.00334394, 0.00351232, 0.00366701, 0.00380526, 0.00392424,
0.00402109, 0.00409288, 0.00413671, 0.00414969, 0.00412898, 0.00407182, 0.00397555, 0.00383764, 0.00365574, 0.00342767,
0.00315145, 0.00282534, 0.00244787, 0.00201781, 0.00153424, 0.00099653, 0.00040435, -0.00024231, -0.00094314, -0.00169753,
-0.00250453, -0.00336293, -0.00427118, -0.00522749, -0.00622977, -0.00727569, -0.00836272, -0.00948809, -0.01064886, -0.01184193,
-0.01306405, -0.01431189, -0.01558198, -0.01687083, -0.01817486, -0.01949051, -0.02081416, -0.02214223, -0.02347113, -0.02479733,
-0.02611728, -0.02742752, -0.02872457, -0.03000504, -0.03126551, -0.03250262, -0.03371298, -0.03489320, -0.03603988, -0.03714954,
-0.03821868, -0.03924367, -0.04022079, -0.04114620, -0.04201589, -0.04282570, -0.04357126, -0.04424801, -0.04485118, -0.04537575,
-0.04581648, -0.04616787, -0.04642421, -0.04657955, -0.04662769, -0.04656225, -0.04637665, -0.04606414, -0.04561786, -0.04503082,
-0.04429599, -0.04340631, -0.04235475, -0.04113436, -0.03973834, -0.03816006, -0.03639316, -0.03443155, -0.03226956, -0.02990192,
-0.02732385, -0.02453112, -0.02152012, -0.01828789, -0.01483216, -0.01115146, -0.00724508, -0.00311317, 0.00124328, 0.00582236,
0.01062127, 0.01563627, 0.02086273, 0.02629504, 0.03192674, 0.03775043, 0.04375787, 0.04993995, 0.05628681, 0.06278780,
0.06943159, 0.07620621, 0.08309914, 0.09009732, 0.09718730, 0.10435526, 0.11158715, 0.11886870, 0.12618560, 0.13352351,
0.14086819, 0.14820561, 0.15552198, 0.16280389, 0.17003841, 0.17721311, 0.18431620, 0.19133661, 0.19826401, 0.20508896,
0.21180289, 0.21839823, 0.22486845, 0.23120806, 0.23741270, 0.24347919, 0.24940549, 0.25519079, 0.26083547, 0.26634116,
0.27171067, 0.27694807, 0.28205857, 0.28704860, 0.29192571, 0.29669855, 0.30137684, 0.30597130, 0.31049362, 0.31495636,
0.31937292, 0.32375741, 0.32812465, 0.33249001, 0.33686936, 0.34127898, 0.34573545, 0.35025554, 0.35485613, 0.35955412,
0.36436627, 0.36930915, 0.37439902, 0.37965170, 0.38508250, 0.39070609, 0.39653642, 0.40258662, 0.40886890, 0.41539446,
0.42217341, 0.42921470, 0.43652603, 0.44411383, 0.45198311, 0.46013753, 0.46857925, 0.47730896, 0.48632585, 0.49562756,
0.50521021, 0.51506840, 0.52519520, 0.53558220, 0.54621950, 0.55709582, 0.56819849, 0.57951351, 0.59102568, 0.60271860,
0.61457478, 0.62657574, 0.63870210, 0.65093366, 0.66324951, 0.67562817, 0.68804763, 0.70048553, 0.71291922, 0.72532590,
0.73768272, 0.74996688, 0.76215572, 0.77422687, 0.78615828, 0.79792836, 0.80951602, 0.82090079, 0.83206287, 0.84298315,
0.85364335, 0.86402598, 0.87411443, 0.88389296, 0.89334677, 0.90246195, 0.91122553, 0.91962547, 0.92765062, 0.93529073,
0.94253642, 0.94937916, 0.95581122, 0.96182562, 0.96741616, 0.97257728, 0.97730410, 0.98159233, 0.98543825, 0.98883864,
0.99179079, 0.99429241, 0.99634163, 0.99793696, 0.99907728, 0.99976178, 0.99999000
];

fn shape(i: usize) -> f64 {
    SHAPE[if i <= 256 { i } else { WIN - i }]
}

const SHORT_PATT: [usize; 64] = [4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7, 4, 5, 6, 7];
#[rustfmt::skip]
const LONG_PATT: [usize; 64] = [
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32,
    33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 0,
];

/// The mode's FFT index of the first carrier (for the signal centred on `freq`), splitter length and decimation.
fn mode(bw: u32, freq: f64) -> (usize, usize, usize) {
    let (scale, len, dec) = match bw {
        500 => (256.0, 128, 8),
        2000 => (64.0, 64, 2),
        _ => (128.0, 64, 4),
    };
    let first = ((freq - bw as f64 / 2.0) * scale / 500.0 + 0.5).floor() as i64;
    (first.rem_euclid(WIN as i64) as usize, len, dec)
}

/// Twiddle[k] = e^(j2πk/512), as dsp_r2FFT.
fn twiddles() -> Vec<C> {
    (0..WIN).map(|k| C::expj(2.0 * PI * k as f64 / WIN as f64)).collect()
}

/// dspWalshTrans.
fn walsh(d: &mut [f64]) {
    let mut step = 1;
    while step < d.len() {
        for p in (0..d.len()).step_by(2 * step) {
            for q in p..p + step {
                let (a, b) = (d[q], d[q + step]);
                d[q] = a + b;
                d[q + step] = b - a;
            }
        }
        step *= 2;
    }
}

/// dspWalshInvTrans (the transmitter's; here for the test encoder).
#[cfg(test)]
fn walsh_inv(d: &mut [f64]) {
    let mut step = d.len() / 2;
    while step > 0 {
        for p in (0..d.len()).step_by(2 * step) {
            for q in p..p + step {
                let (a, b) = (d[q], d[q + step]);
                d[q] = a - b;
                d[q + step] = a + b;
            }
        }
        step /= 2;
    }
}

/// dspLowPass2Coeff: (W1, W2, W5).
fn lp2_coeff(integ: f64) -> (f64, f64, f64) {
    (1.0 / integ, 2.0 / integ, 5.0 / integ)
}

/// dspLowPass2: a two-pole integrator.
fn lp2(inp: f64, mid: &mut f64, out: &mut f64, w: (f64, f64, f64)) {
    let (sum, diff) = (*mid + *out, *mid - *out);
    *mid += w.1 * inp - w.0 * sum;
    *out += w.2 * diff;
}

fn lp2c(inp: C, mid: &mut C, out: &mut C, w: (f64, f64, f64)) {
    lp2(inp.re, &mut mid.re, &mut out.re, w);
    lp2(inp.im, &mut mid.im, &mut out.im, w);
}

/// dspSelFitAver for reals: the mean of the values within `thres` RMS of it, refined `loops` times; and their RMS.
fn sel_fit(d: &[f64], thres: f64, loops: usize) -> (f64, f64) {
    let n = d.len() as f64;
    let mut lev = d.iter().sum::<f64>() / n;
    let mut err = d.iter().map(|v| v * v).sum::<f64>() / n - lev * lev;
    for _ in 0..loops {
        let t = thres * thres * err;
        let sel: Vec<f64> = d.iter().copied().filter(|v| (v - lev).powi(2) <= t).collect();
        if sel.is_empty() {
            break;
        }
        let k = sel.len() as f64;
        let dl = sel.iter().sum::<f64>() / k - lev;
        err = (sel.iter().map(|v| (v - lev).powi(2)).sum::<f64>() / k - dl * dl).abs();
        lev += dl;
    }
    (lev, err.max(0.0).sqrt())
}

/// dspSelFitAver for complex values.
fn sel_fit_c(d: &[C], thres: f64, loops: usize) -> C {
    let n = d.len() as f64;
    let mut lev = d.iter().fold(C::default(), |s, &v| s + v).scale(1.0 / n);
    let mut err = d.iter().map(|v| v.norm()).sum::<f64>() / n - lev.norm();
    for _ in 0..loops {
        let t = 0.5 * thres * thres * err;
        let sel: Vec<C> = d.iter().copied().filter(|&v| (v - lev).norm() <= t).collect();
        if sel.is_empty() {
            break;
        }
        let k = sel.len() as f64;
        let dl = sel.iter().fold(C::default(), |s, &v| s + v).scale(1.0 / k) - lev;
        err = (sel.iter().map(|&v| (v - lev).norm()).sum::<f64>() / k - dl.norm()).abs();
        lev += dl;
    }
    lev
}

/// MT63decoder: the de-interleaver and Walsh decoder over 2·margin + 1 carrier offsets.
struct Decoder {
    patt: Vec<usize>,
    pipe: Vec<f64>,
    ptr: usize,
    snr_mid: Vec<f64>,
    snr_out: Vec<f64>,
    codes: Vec<u8>,
    dptr: usize,
    output: u8,
    snr: f64,
    carr_ofs: i32,
}

const SCAN: usize = 2 * MARGIN + 1;
const SCAN_SIZE: usize = CARR + 2 * MARGIN;

impl Decoder {
    fn new(intlv: usize, pattern: &[usize; 64]) -> Self {
        let mut p = 0;
        let patt = pattern
            .iter()
            .map(|&s| {
                let v = p * SCAN_SIZE;
                p = (p + s) % intlv;
                v
            })
            .collect();
        Decoder {
            patt,
            pipe: vec![0.0; (intlv + 1) * SCAN_SIZE],
            ptr: 0,
            snr_mid: vec![0.0; SCAN],
            snr_out: vec![0.0; SCAN],
            codes: vec![0; INTEG / 2 * SCAN],
            dptr: 0,
            output: 0,
            snr: 0.0,
            carr_ofs: 0,
        }
    }

    fn process(&mut self, data: &[f64]) {
        let size = self.pipe.len();
        self.pipe[self.ptr..self.ptr + SCAN_SIZE].copy_from_slice(data);
        let w = lp2_coeff(INTEG as f64);
        let mut wb = [0.0; CARR];
        for s in 0..SCAN {
            for (i, v) in wb.iter_mut().enumerate() {
                let mut k = (self.ptr + 2 * size - SCAN_SIZE - self.patt[i]) % size;
                if s & 1 == 1 && i & 1 == 1 {
                    k = (k + SCAN_SIZE) % size;
                }
                *v = self.pipe[k + s + i];
            }
            walsh(&mut wb);
            let (mut minp, mut maxp) = (0, 0);
            for i in 1..CARR {
                if wb[i] < wb[minp] {
                    minp = i;
                }
                if wb[i] > wb[maxp] {
                    maxp = i;
                }
            }
            let (code, sig) = if wb[maxp].abs() > wb[minp].abs() {
                let s = wb[maxp].abs();
                wb[maxp] = 0.0;
                (maxp + CARR, s)
            } else {
                let s = wb[minp].abs();
                wb[minp] = 0.0;
                (minp, s)
            };
            let noise = (wb.iter().map(|v| v * v).sum::<f64>() / CARR as f64).sqrt();
            let snr = if noise > 0.0 { sig / noise } else { 0.0 };
            lp2(snr, &mut self.snr_mid[s], &mut self.snr_out[s], w);
            self.codes[self.dptr + s] = code as u8;
        }
        self.ptr += SCAN_SIZE;
        if self.ptr >= size {
            self.ptr = 0;
        }
        self.dptr += SCAN;
        if self.dptr >= self.codes.len() {
            self.dptr = 0;
        }
        let mut best = 0;
        for s in 1..SCAN {
            if self.snr_out[s] > self.snr_out[best] {
                best = s;
            }
        }
        self.output = self.codes[self.dptr + best];
        self.snr = self.snr_out[best];
        self.carr_ofs = best as i32 - MARGIN as i32;
    }
}

/// dspQuadrSplit with dspWinFirI/WinFirQ shapes (blackman3): real 8 kHz → complex band-pass, decimated.
struct Split {
    si: Vec<f64>,
    sq: Vec<f64>,
    tap: Vec<f64>,
    rate: usize,
}

fn blackman3(ph: f64) -> f64 {
    0.35875 + 0.48829 * ph.cos() + 0.14128 * (2.0 * ph).cos() + 0.01168 * (3.0 * ph).cos()
}

/// The I and Q shapes of a flat band from `lo` to `hi` (radians per sample).
fn band_shapes(lo: f64, hi: f64, len: usize) -> (Vec<f64>, Vec<f64>) {
    (0..len)
        .map(|i| {
            let t = i as f64 + 1.0 - len as f64 / 2.0;
            let w = blackman3(2.0 * PI * t / len as f64) / PI;
            if t == 0.0 {
                ((hi - lo) * w, 0.0)
            } else {
                (((hi * t).sin() - (lo * t).sin()) / t * w, ((hi * t).cos() - (lo * t).cos()) / t * w)
            }
        })
        .unzip()
}

/// The splitter's band for a mode: ±1.5·bw/2 around the centre, within 100–4000 Hz.
fn band(bw: u32) -> (f64, f64) {
    let h = 1.5 * bw as f64 / 2.0;
    ((CENTRE - h).max(100.0) * PI / 4000.0, (CENTRE + h).min(4000.0) * PI / 4000.0)
}

impl Split {
    fn new(bw: u32, len: usize, rate: usize) -> Self {
        let (lo, hi) = band(bw);
        let (si, sq) = band_shapes(lo, hi, len);
        Split { si, sq, tap: vec![0.0; len], rate }
    }
    fn run(&mut self, x: &[f32], out: &mut Vec<C>) {
        self.tap.extend(x.iter().map(|&v| v as f64));
        let len = self.si.len();
        let mut i = 0;
        while i + len < self.tap.len() {
            let w = &self.tap[i..i + len];
            let re = w.iter().zip(&self.si).map(|(a, b)| a * b).sum();
            let im = w.iter().zip(&self.sq).map(|(a, b)| a * b).sum();
            out.push(C::new(re, im));
            i += self.rate;
        }
        self.tap.drain(..i);
    }
}

/// MT63rx.
struct Rx {
    split: Split,
    dec: usize,
    tw: Vec<C>,
    line: Vec<C>,
    sync_proc: isize,
    data_proc: isize,
    // synchroniser
    scan_first: usize,
    sync_pipe: Vec<Vec<C>>,
    sync_ptr: usize,
    symb_ptr: usize,
    ph_corr: Vec<C>,
    cor_mid: Vec<Vec<C>>,
    cor_out: Vec<Vec<C>>,
    pow_mid: Vec<f64>,
    pow_out: Vec<f64>,
    aver: Vec<Vec<C>>,
    fit_pos: isize,
    symb_pipe: Vec<C>,
    freq_pipe: Vec<f64>,
    track: usize,
    aver_freq: f64,
    aver_symb: C,
    locked: bool,
    conf: f64,
    freq_ofs: f64,
    freq_dev: f64,
    symb_shift: f64,
    // data
    data_first: usize,
    ref_slice: Vec<C>,
    data_pipe: Vec<Vec<C>>,
    data_ptr: usize,
    dpw_mid: Vec<f64>,
    dpw_out: Vec<f64>,
    decoder: Decoder,
    output: Vec<u8>,
}

const PROC_DELAY: usize = INTEG * SEPAR;
const HIST: usize = PROC_DELAY + WIN + SEPAR;
const SCAN_LEN: usize = (CARR + 2 * MARGIN) * CSEP;
const FIT_LEN: usize = 2 * MARGIN * CSEP;
const DATA_LEN: usize = CARR + 2 * MARGIN;
const HOLD: f64 = 0.046875; // 1.5·√(1/(IntegLen·DataCarriers))
const LOCK: f64 = 1.5 * HOLD;

impl Rx {
    fn new(bw: u32, long: bool) -> Self {
        let (first, len, dec) = mode(bw, CENTRE);
        let tw = twiddles();
        let scan_first = (first + WIN - MARGIN * CSEP) & MASK;
        let ph_corr = (0..SCAN_LEN)
            .map(|i| {
                let t = tw[(scan_first * SEPAR + i * SEPAR) & MASK];
                t * t
            })
            .collect();
        let (intlv, patt) = if long { (64, &LONG_PATT) } else { (32, &SHORT_PATT) };
        Rx {
            split: Split::new(bw, len, dec),
            dec,
            line: vec![C::default(); HIST],
            sync_proc: 0,
            data_proc: -(PROC_DELAY as isize),
            scan_first,
            sync_pipe: vec![vec![C::default(); SCAN_LEN]; DIV],
            sync_ptr: 0,
            symb_ptr: 0,
            ph_corr,
            cor_mid: vec![vec![C::default(); SCAN_LEN]; DIV],
            cor_out: vec![vec![C::default(); SCAN_LEN]; DIV],
            pow_mid: vec![0.0; SCAN_LEN],
            pow_out: vec![0.0; SCAN_LEN],
            aver: vec![vec![C::default(); FIT_LEN]; DIV],
            fit_pos: (MARGIN * CSEP) as isize,
            symb_pipe: vec![C::default(); INTEG],
            freq_pipe: vec![0.0; INTEG],
            track: 0,
            aver_freq: 0.0,
            aver_symb: C::default(),
            locked: false,
            conf: 0.0,
            freq_ofs: 0.0,
            freq_dev: 0.0,
            symb_shift: 0.0,
            data_first: (first + WIN - MARGIN * CSEP) & MASK,
            ref_slice: vec![C::default(); DATA_LEN],
            data_pipe: vec![vec![C::default(); DATA_LEN]; INTEG / 2],
            data_ptr: 0,
            dpw_mid: vec![0.0; DATA_LEN],
            dpw_out: vec![0.0; DATA_LEN],
            decoder: Decoder::new(intlv, patt),
            output: vec![],
            tw,
        }
    }

    /// The windowed FFT of the 512 samples from `at` in the line, the frequency shifted by −`ofs` bins.
    fn spectrum(&self, at: usize, ofs: f64) -> Vec<C> {
        let step = C::expj(-2.0 * PI * ofs / WIN as f64);
        let mut ph = C::new(1.0, 0.0);
        let mut b: Vec<C> = (0..WIN)
            .map(|i| {
                let v = self.line.get(at + i).copied().unwrap_or_default() * ph;
                ph = ph * step;
                v.scale(shape(i))
            })
            .collect();
        fft(&mut b);
        b
    }

    fn process(&mut self, x: &[f32]) {
        let mut cin = vec![];
        self.split.run(x, &mut cin);
        let base = self.line.len() as isize;
        let n = cin.len() as isize;
        self.line.extend(cin);
        while self.sync_proc + (WIN as isize) < n {
            let at = (base + self.sync_proc).max(0) as usize;
            self.sync_process(at);
            if self.sync_ptr == self.symb_ptr {
                let s1 = self.sync_proc - PROC_DELAY as isize + (self.symb_shift as isize - (self.symb_ptr * STEP) as isize);
                let s2 = s1 + (SEPAR / 2) as isize;
                self.data_process((base + s1).max(0) as usize, (base + s2).max(0) as usize, s1 - self.data_proc);
                self.data_proc = s1;
            }
            self.sync_proc += STEP as isize;
        }
        self.sync_proc -= n;
        self.data_proc -= n;
        if self.line.len() > HIST {
            self.line.drain(..self.line.len() - HIST);
        }
    }

    /// DoCorrelSum: for each carrier position, the mean over the even carriers (`c1`) and odd ones (`c2`).
    fn correl_sum(c1: &[C], c2: &[C], aver: &mut [C], k: usize) {
        let (s, d) = (2 * CSEP, CARR * CSEP);
        let mut sx = C::default();
        for i in (0..d).step_by(s) {
            sx += c1[k + i] + c2[k + CSEP + i];
        }
        aver[k] = sx.scale(1.0 / CARR as f64);
        let mut i = 0;
        while i < FIT_LEN - s {
            sx = sx - c1[k + i] - c2[k + CSEP + i] + c1[k + i + d] + c2[k + CSEP + i + d];
            i += s;
            aver[k + i] = sx.scale(1.0 / CARR as f64);
        }
    }

    fn sync_process(&mut self, at: usize) {
        self.sync_ptr = (self.sync_ptr + 1) & (DIV - 1);
        let f = self.spectrum(at, 0.0);
        let w = lp2_coeff(INTEG as f64);
        let wp = lp2_coeff((INTEG * DIV) as f64);
        let sp = self.sync_ptr;
        for i in 0..SCAN_LEN {
            let z = f[(self.scan_first + i) & MASK];
            let p = z.norm();
            let d = if p > 0.0 { C::new((z.re * z.re - z.im * z.im) / p.sqrt(), 2.0 * z.re * z.im / p.sqrt()) } else { C::default() };
            lp2(p, &mut self.pow_mid[i], &mut self.pow_out[i], wp);
            let prev = self.sync_pipe[sp][i] * self.ph_corr[i];
            let cor = d * prev.conj();
            lp2c(cor, &mut self.cor_mid[sp][i], &mut self.cor_out[sp][i], w);
            self.sync_pipe[sp][i] = d;
        }
        if self.sync_ptr != self.symb_ptr ^ 2 {
            return;
        }
        let norm: Vec<Vec<C>> = (0..DIV)
            .map(|s| (0..SCAN_LEN).map(|i| if self.pow_out[i] > 0.0 { self.cor_out[s][i].scale(1.0 / self.pow_out[i]) } else { C::default() }).collect())
            .collect();
        for s in 0..DIV {
            let s2 = (s + DIV / 2) & (DIV - 1);
            for k in 0..2 * CSEP {
                Self::correl_sum(&norm[s], &norm[s2], &mut self.aver[s], k);
            }
        }
        let fit: Vec<C> = (0..FIT_LEN).map(|i| C::new(self.aver[0][i].abs() - self.aver[2][i].abs(), self.aver[1][i].abs() - self.aver[3][i].abs())).collect();
        let mut j = 2;
        for i in 3..FIT_LEN - 2 {
            if fit[i].norm() > fit[j].norm() {
                j = i;
            }
        }
        let pmax = fit[j].norm();
        let mut j = j as isize;
        let k = (j - self.fit_pos) / CSEP as isize;
        if k > 1 {
            j -= (k - 1) * CSEP as isize;
        } else if k < -1 {
            j -= (k + 1) * CSEP as isize;
        }
        let j = j.clamp(2, FIT_LEN as isize - 3);
        self.fit_pos = j;
        let j = j as usize;
        let sprod = |a: C, b: C| a.re * b.re + a.im * b.im;
        let (mut symb_time, mut freq_ofs);
        if pmax > 0.0 {
            let t = C::new(fit[j].re + 0.5 * (fit[j - 1].re + fit[j + 1].re), fit[j].im + 0.5 * (fit[j - 1].im + fit[j + 1].im));
            symb_time = t;
            let mut shift = t.arg() / (2.0 * PI) * DIV as f64;
            if shift < 0.0 {
                shift += DIV as f64;
            }
            let pi = sprod(t, fit[j]) + 0.7 * sprod(t, fit[j - 1]) + 0.7 * sprod(t, fit[j + 1]);
            let pq = 0.7 * sprod(t, fit[j + 1]) - 0.7 * sprod(t, fit[j - 1]) + 0.5 * sprod(t, fit[j + 2]) - 0.5 * sprod(t, fit[j - 2]);
            freq_ofs = j as f64 + pq.atan2(pi) / (2.0 * PI / 8.0);
            // refine with the phase of the correlation itself
            let i = ((freq_ofs + 0.5).floor() as isize).clamp(0, FIT_LEN as isize - 1) as usize;
            let s = (shift.floor() as usize) & (DIV - 1);
            let s2 = (s + 1) & (DIV - 1);
            let (w0, w1) = (s as f64 + 1.0 - shift, shift - s as f64);
            let a = 0.5 * WIN as f64 / SEPAR as f64;
            let c = self.aver[s][i].scale(w0) + self.aver[s2][i].scale(w1);
            let f0 = i as f64 + c.arg() / (2.0 * PI) * a - freq_ofs;
            let (fl, fu) = (f0 - a, f0 + a);
            freq_ofs += if fl.abs() < f0.abs() {
                if fu.abs() < fl.abs() {
                    fu
                } else {
                    fl
                }
            } else if fu.abs() < f0.abs() {
                fu
            } else {
                f0
            };
        } else {
            (symb_time, freq_ofs) = (C::default(), 0.0);
        }
        // pull the new estimate towards the average (locked) or the last one
        let (refs, refo, a2) = if self.locked {
            (self.aver_symb, self.aver_freq, 0.5 * WIN as f64 / SEPAR as f64)
        } else {
            (self.symb_pipe[self.track], self.freq_pipe[self.track], 2.0 * CSEP as f64)
        };
        if sprod(symb_time, refs) < 0.0 {
            symb_time = C::new(-symb_time.re, -symb_time.im);
            freq_ofs -= CSEP as f64;
        }
        let a = 2.0 * CSEP as f64;
        let base = if self.locked { self.aver_freq } else { 0.0 };
        freq_ofs -= ((freq_ofs - base) / a + 0.5).floor() * a;
        let f0 = freq_ofs - refo;
        let (fl, fu) = (f0 - a2, f0 + a2);
        freq_ofs += if fl.abs() < f0.abs() {
            if fu.abs() < fl.abs() {
                a2
            } else {
                -a2
            }
        } else if fu.abs() < f0.abs() {
            a2
        } else {
            0.0
        };
        self.track = (self.track + 1) % INTEG;
        self.symb_pipe[self.track] = symb_time;
        self.freq_pipe[self.track] = freq_ofs;
        self.aver_symb = sel_fit_c(&self.symb_pipe, 3.0, 4);
        let (af, dev) = sel_fit(&self.freq_pipe, 2.5, 4);
        self.aver_freq = af;
        self.freq_dev = dev;
        self.conf = self.aver_symb.abs();
        self.freq_ofs = af;
        if self.conf > 0.0 {
            let ph = self.aver_symb.arg() / (2.0 * PI);
            self.symb_shift = if ph < 0.0 { ph + 1.0 } else { ph } * SEPAR as f64;
            self.symb_ptr = ((ph * DIV as f64).floor() as isize).rem_euclid(DIV as isize) as usize;
        }
        if self.locked {
            if self.conf < HOLD || self.freq_dev > 0.25 {
                self.locked = false;
            }
        } else if self.conf > LOCK && self.freq_dev < 0.125 {
            self.locked = true;
        }
        self.conf *= 0.5;
    }

    fn data_process(&mut self, even: usize, odd: usize, time_dist: isize) {
        let f1 = self.spectrum(even, self.freq_ofs);
        let f2 = self.spectrum(odd, self.freq_ofs);
        let dw = lp2_coeff(INTEG as f64);
        let td = time_dist.rem_euclid(WIN as isize) as usize;
        let incr = (td * CSEP) & MASK;
        let mut p = (td * self.data_first) & MASK;
        let mut c = self.data_first;
        let mut vect = vec![C::default(); DATA_LEN];
        for i in 0..DATA_LEN {
            let z = if i & 1 == 0 { f1[c] } else { f2[c] };
            vect[i] = z * (self.ref_slice[i] * self.tw[p]).conj();
            lp2(z.norm(), &mut self.dpw_mid[i], &mut self.dpw_out[i], dw);
            self.ref_slice[i] = z;
            c = (c + CSEP) & MASK;
            p = (p + incr) & MASK;
        }
        let rot = C::expj(-(time_dist as f64) * 2.0 * PI * self.freq_ofs / WIN as f64);
        let row = &mut self.data_pipe[self.data_ptr];
        for (v, r) in vect.iter_mut().zip(row.iter_mut()) {
            let now = *v * rot;
            *v = *r;
            *r = now;
        }
        self.data_ptr = (self.data_ptr + 1) % self.data_pipe.len();
        let phase: Vec<f64> = (0..DATA_LEN).map(|i| if self.dpw_out[i] > 0.0 { (vect[i].re / self.dpw_out[i]).clamp(-1.0, 1.0) } else { 0.0 }).collect();
        self.decoder.process(&phase);
        self.output.push(self.decoder.output);
    }

    /// TotalFreqOffset (Hz).
    fn offset_hz(&self) -> f64 {
        (self.freq_ofs + (CSEP as i32 * self.decoder.carr_ofs) as f64) * (FS / self.dec as f64) / WIN as f64
    }
}

pub struct Mt63 {
    bw: u32,
    long: bool,
    rx: Option<(Resampler, Rx)>,
    a: Vec<f32>,
    escape: bool,
    out: Vec<(String, Value)>,
}

impl Default for Mt63 {
    fn default() -> Self {
        Mt63 { bw: 1000, long: true, rx: None, a: vec![], escape: false, out: vec![] }
    }
}

impl Node for Mt63 {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if !(meta.rate >= 4000.0) {
            return;
        }
        if self.rx.as_ref().is_none_or(|r| r.0.rate != meta.rate) {
            self.rx = Some((Resampler::new(meta.rate, FS, 3600.0), Rx::new(self.bw, self.long)));
        }
        let (rs, rx) = self.rx.as_mut().unwrap();
        self.a.clear();
        rs.run(x, &mut self.a);
        rx.process(&self.a);
        let mut text = String::new();
        // fldigi's squelch on the decoder's SNR: noise and a half-filled interleaver stay near 3
        if rx.decoder.snr < SQUELCH {
            rx.output.clear();
        }
        for c in std::mem::take(&mut rx.output) {
            // mt63::rx_process, 8-bit: controls below 8 dropped, 127 escapes the next character
            if c == 127 {
                self.escape = true;
                continue;
            }
            let c = if std::mem::take(&mut self.escape) { c as u32 + 128 } else if c < 8 { continue } else { c as u32 };
            match char::from_u32(c) {
                Some('\r') | None => {}
                Some(ch) if ch == '\n' || !ch.is_control() => text.push(ch),
                _ => {}
            }
        }
        if !text.is_empty() {
            let name = format!("MT63-{}{}", self.bw, if self.long { "L" } else { "S" });
            self.out.push(("out".into(), json!({ "text": text, "hz": (CENTRE + rx.offset_hz()).round(), "mode": name, "final": true, "snr": (rx.decoder.snr * 10.0).round() / 10.0 })));
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        let s = v.as_str().map(str::to_string).or(v.as_u64().map(|n| n.to_string())).unwrap_or_default();
        match id {
            "bw" => self.bw = s.parse().ok().filter(|b| [500, 1000, 2000].contains(b)).unwrap_or(1000),
            "interleave" => self.long = s != "short",
            _ => return,
        }
        self.rx = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    /// MT63encoder: a character → the 64 bits for the carriers (1 = no phase flip), through the interleaver.
    struct Encoder {
        patt: Vec<usize>,
        pipe: Vec<u8>,
        ptr: usize,
    }

    impl Encoder {
        fn new(intlv: usize, pattern: &[usize; 64]) -> Self {
            let mut p = 0;
            let patt = pattern
                .iter()
                .map(|&s| {
                    let v = p * CARR;
                    p = (p + s) % intlv;
                    v
                })
                .collect();
            let mut rng = Rng(77);
            // PreFill: random bits
            Encoder { patt, pipe: (0..intlv * CARR).map(|_| (rng.next() < 0.5) as u8).collect(), ptr: 0 }
        }
        fn process(&mut self, code: u8) -> [u8; CARR] {
            let code = (code & 127) as usize;
            let mut w = [0.0; CARR];
            if code < CARR {
                w[code] = 1.0;
            } else {
                w[code - CARR] = -1.0;
            }
            walsh_inv(&mut w);
            for i in 0..CARR {
                self.pipe[self.ptr + i] = (w[i] < 0.0) as u8;
            }
            let size = self.pipe.len();
            let mut out = [0u8; CARR];
            for (i, o) in out.iter_mut().enumerate() {
                let k = (self.ptr + self.patt[i]) % size;
                *o = self.pipe[k + i];
            }
            self.ptr = (self.ptr + CARR) % size;
            out
        }
    }

    /// MT63tx: SendChar per character (the IFFT of the carrier phases, the overlapping symbol window with the odd
    /// carriers half a symbol later), the frequency offset `off` Hz drifting `drift` Hz/s applied to the complex
    /// signal, then dspQuadrComb up to 8 kHz with the same band-pass shapes; white noise of RMS `noise`.
    fn modulate(text: &[u8], bw: u32, long: bool, off: f64, drift: f64, noise: f32) -> Vec<f32> {
        let (first, len, dec) = mode(bw, CENTRE);
        let (intlv, patt) = if long { (64, &LONG_PATT) } else { (32, &SHORT_PATT) };
        let mut enc = Encoder::new(intlv, patt);
        let tw = twiddles();
        let mut vect: Vec<usize> = vec![0; CARR];
        let (mut p, mut step) = (0, 0);
        for v in vect.iter_mut() {
            *v = p;
            step += 1;
            p = (p + step) & MASK;
        }
        let corr: Vec<usize> = (0..CARR).map(|i| (SEPAR * first + i * SEPAR * CSEP) & MASK).collect();
        // as mt63::tx_process: the interleave length of nulls before the text and after it
        let mut chars = vec![0u8; intlv];
        chars.extend_from_slice(text);
        chars.extend(vec![0u8; intlv]);
        let ampl = 4.0 / CARR as f64;
        let mut buff = vec![C::default(); WIN];
        let mut base: Vec<C> = vec![];
        for &ch in &chars {
            let bits = enc.process(ch);
            for i in 0..CARR {
                vect[i] = (vect[i] + corr[i] + if bits[i] == 1 { 0 } else { WIN / 2 }) & MASK;
            }
            for half in 0..2 {
                let mut x = vec![C::default(); WIN];
                for i in (half..CARR).step_by(2) {
                    x[(first + i * CSEP) & MASK] = tw[vect[i]].scale(ampl).conj();
                }
                fft(&mut x);
                // dspCmpxOverlapWindow, slide 100
                let mut o = vec![C::default(); SEPAR / 2];
                for i in 0..WIN {
                    let v = x[i].conj().scale(shape(i));
                    if i < SEPAR / 2 {
                        o[i] = buff[i] + v;
                    } else {
                        buff[i - SEPAR / 2] = if i < WIN - SEPAR / 2 { buff[i] + v } else { v };
                    }
                }
                base.extend(o);
            }
        }
        let fd = FS / dec as f64;
        let mut ph = 0.0f64;
        for (n, z) in base.iter_mut().enumerate() {
            ph += 2.0 * PI * (off + drift * n as f64 / fd) / fd;
            *z = *z * C::expj(ph);
        }
        let (lo, hi) = band(bw);
        let (si, sq) = band_shapes(lo, hi, len);
        let mut tap = vec![0.0; len];
        let (mut tp, mut out, mut rng) = (0, vec![], Rng(5));
        for z in &base {
            for r in 0..len {
                tap[(tp + r) % len] += z.re * si[r] + z.im * sq[r];
            }
            for _ in 0..dec {
                out.push(tap[tp]);
                tap[tp] = 0.0;
                tp = (tp + 1) % len;
            }
        }
        let peak = out.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let mut audio = vec![0f32; 4000];
        audio.extend(out.iter().map(|v| (0.5 * v / peak) as f32));
        audio.extend(vec![0f32; 40 * SEPAR * dec]);
        audio.iter().map(|v| v + noise * rng.gauss()).collect()
    }

    fn run(audio: &[f32], rate: f64, bw: u32, long: bool) -> String {
        let mut n = Mt63::default();
        n.param("bw", &json!(bw.to_string()));
        n.param("interleave", &json!(if long { "long" } else { "short" }));
        let mut text = String::new();
        for b in audio.chunks(2000) {
            n.push("in", b, Meta { rate, center: 0.0 });
            for (_, r) in n.take() {
                text.push_str(r["text"].as_str().unwrap());
            }
        }
        text
    }

    #[test]
    fn walsh_code_round_trip() {
        for code in 0..128u8 {
            let mut w = [0.0; CARR];
            if (code as usize) < CARR {
                w[code as usize] = 1.0;
            } else {
                w[code as usize - CARR] = -1.0;
            }
            walsh_inv(&mut w);
            // the receiver sees +1 for no flip, i.e. for a bit of 1 (w < 0)
            let mut soft: Vec<f64> = w.iter().map(|v| if *v < 0.0 { 1.0 } else { -1.0 }).collect();
            walsh(&mut soft);
            let (mut minp, mut maxp) = (0, 0);
            for i in 1..CARR {
                if soft[i] < soft[minp] {
                    minp = i;
                }
                if soft[i] > soft[maxp] {
                    maxp = i;
                }
            }
            let got = if soft[maxp].abs() > soft[minp].abs() { maxp + CARR } else { minp };
            assert_eq!(got, code as usize);
        }
    }

    #[test]
    fn mt63_text_every_mode() {
        let msg = b"CQ CQ de EA4XYZ: MT63 test, 73! ";
        // noise RMS against a 0.5 peak signal: about −3 dB SNR in 3 kHz at 500 and 1000, −1 dB at 2000
        for (bw, long, off, drift, noise) in [(1000, true, 20.0, 0.05, 0.3), (1000, false, -9.0, -0.05, 0.3), (500, true, 6.0, 0.02, 0.3), (2000, false, -40.0, 0.1, 0.2), (2000, true, 0.0, 0.0, 0.2), (500, false, -3.0, 0.0, 0.3)] {
            let audio = modulate(msg, bw, long, off, drift, noise);
            let text = run(&audio, FS, bw, long);
            assert!(text.contains("CQ CQ de EA4XYZ: MT63 test, 73!"), "MT63-{bw} long {long}: {text:?}");
        }
    }

    #[test]
    fn mt63_at_48k() {
        let audio = modulate(b"HELLO MT63 AT 48K ", 1000, true, 12.0, 0.0, 0.2);
        let up: Vec<f32> = (0..audio.len() * 6).map(|i| audio[i / 6]).collect();
        let text = run(&up, 48000.0, 1000, true);
        assert!(text.contains("HELLO MT63 AT 48K"), "{text:?}");
    }

    #[test]
    fn noise_prints_nothing() {
        let mut rng = Rng(8);
        let noise: Vec<f32> = (0..8000 * 40).map(|_| 0.3 * rng.gauss()).collect();
        for bw in [500, 1000, 2000] {
            let text = run(&noise, FS, bw, true);
            assert!(text.len() < 4, "{bw}: {text:?}");
        }
    }
}
