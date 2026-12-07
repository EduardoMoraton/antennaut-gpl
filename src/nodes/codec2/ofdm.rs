//! codec2's OFDM modem, receive side: ofdm.c (sync search, burst acquisition, demodulation, sync state machines, packet
//! disassembly), ofdm_mode.c (the 700D, 700E and datac0/1/3/4/13/14 configurations), freedv_700.c
//! (freedv_comp_short_rx_ofdm: the packet buffer, UW, LDPC and CRC), filter.c (the quisk complex band-pass) and the
//! filtP200S400 prototype of filter_coef.h. Copyright (C) 2017-2023 David Rowe and Steve Sampson; filter.c (C) 2018
//! James C. Ahlstrom. LGPL-2.1, used here under GPL-3.0-or-later.
use super::ldpc::{deinterleave, symbols_to_llrs, Code, Ldpc};
use super::ldpc_codes::*;
use super::{crc16, fft, ifft, pack, C};

/// FFT size of the coarse burst search: covers 2 frames of samples plus a frame of lags (spf ≤ 920).
const CORR_N: usize = 2048;

const FS: f64 = 8000.0;
const TAU: f64 = 2.0 * std::f64::consts::PI;
const ROT45: f64 = std::f64::consts::PI / 4.0;

#[derive(Clone, Copy, PartialEq, Debug)]
enum Sm {
    Voice1,
    Voice2,
    Data,
}

/// One OFDM configuration (ofdm_mode.c ofdm_init_mode).
pub struct Mode {
    pub name: &'static str,
    nc: usize,
    ns: usize,
    np: usize,
    ts: f64,
    tcp: f64,
    txtbits: usize,
    nuwbits: usize,
    bad_uw_errors: usize,
    ftwindowwidth: usize,
    timing_mx_thresh: f64,
    edge_pilots: bool,
    sm: Sm,
    pub code: &'static Code,
    /// the UW pattern and whether ofdm_init_mode also copies it to the end of the UW
    uw: &'static [u8],
    uw_tail: bool,
    foff_limiter: bool,
    rx_bpf: bool,
}

const UW16: [u8; 16] = [1, 1, 0, 0, 1, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0];
const UW24: [u8; 24] = [1, 1, 0, 0, 1, 0, 1, 0, 1, 1, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0];

const fn mode(name: &'static str, code: &'static Code) -> Mode {
    // 700D, the defaults
    Mode { name, nc: 17, ns: 8, np: 1, ts: 0.018, tcp: 0.002, txtbits: 4, nuwbits: 10, bad_uw_errors: 3, ftwindowwidth: 32, timing_mx_thresh: 0.30, edge_pilots: true, sm: Sm::Voice1, code, uw: &[], uw_tail: false, foff_limiter: false, rx_bpf: false }
}
const fn data(name: &'static str, code: &'static Code, nc: usize, np: usize, nuwbits: usize, bad: usize, thresh: f64, uw: &'static [u8], uw_tail: bool) -> Mode {
    Mode { nc, ns: 5, np, ts: 0.016, tcp: 0.006, txtbits: 0, nuwbits, bad_uw_errors: bad, ftwindowwidth: 80, timing_mx_thresh: thresh, edge_pilots: false, sm: Sm::Data, uw, uw_tail, ..mode(name, code) }
}

pub static M700D: Mode = mode("700D", &HRA_112_112);
pub static M700E: Mode = Mode { ts: 0.014, tcp: 0.006, nc: 21, ns: 4, edge_pilots: false, nuwbits: 12, bad_uw_errors: 3, txtbits: 2, sm: Sm::Voice2, ftwindowwidth: 80, foff_limiter: true, ..mode("700E", &HRA_56_56) };
pub static DATAC0: Mode = data("datac0", &H_128_256_5, 9, 4, 32, 9, 0.08, &UW16, false);
pub static DATAC1: Mode = data("datac1", &H_4096_8192_3D, 27, 38, 16, 6, 0.10, &UW16, false);
pub static DATAC3: Mode = data("datac3", &H_1024_2048_4F, 9, 29, 40, 10, 0.10, &UW24, true);
pub static DATAC4: Mode = Mode { rx_bpf: true, ..data("datac4", &H_1024_2048_4F, 4, 47, 32, 12, 0.5, &UW24, true) };
pub static DATAC13: Mode = Mode { rx_bpf: true, ..data("datac13", &H_256_512_4, 3, 18, 48, 18, 0.45, &UW24, true) };
pub static DATAC14: Mode = Mode { rx_bpf: true, ts: 0.018, tcp: 0.005, ..data("datac14", &HRA_56_56, 4, 4, 32, 12, 0.45, &UW24, true) };

/// ofdm.c pilotvalues.
const PILOTS: [i8; 64] = [
    -1, -1, 1, 1, -1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, -1, 1, 1, 1, 1, 1, -1, -1, -1, -1, -1, -1, 1, -1, 1, -1, 1, -1, -1, 1, -1, 1, 1, 1, 1, -1, 1, -1, 1,
];

/// filter_coef.h filtP200S400, first half (the 100 taps are symmetric).
const FILT_P200S400: [f64; 50] = [
    0.0004961403001099, 0.0004878954300076, 0.0004773254753068, 0.0004613755012320, 0.0004356367390736, 0.0003945564225800, 0.0003317489139155, 0.0002403980632049, 0.0001137356780462, -0.0000544235817172,
    -0.0002691144005802, -0.0005336465184803, -0.0008490522002088, -0.0012135843244779, -0.0016222933008125, -0.0020667090843560, -0.0025346513768318, -0.0030101867721908, -0.0034737462756490, -0.0039024104893224,
    -0.0042703630503403, -0.0045495058923843, -0.0047102228630850, -0.0047222714599590, -0.0045557762351127, -0.0041822920363898, -0.0035759009450005, -0.0027143037436366, -0.0015798651637566, -0.0001605721201941,
    0.0015491343107337, 0.0035476892962647, 0.0058259285585604, 0.0083668321698320, 0.0111455063209044, 0.0141294135724972, 0.0172788535145399, 0.0205476868890766, 0.0238842874108655, 0.0272326970839423,
    0.0305339530892875, 0.0337275476120884, 0.0367529765550393, 0.0395513291682391, 0.0420668683822783, 0.0442485511620683, 0.0460514395405405, 0.0474379561100668, 0.0483789425435863, 0.0488544860205982,
];

/// quisk_cfFilter with quisk_cfTune'd complex taps, filtering in place (quisk_ccfFilter).
struct Bpf {
    taps: Vec<C>,
    hist: Vec<C>,
    at: usize,
}

impl Bpf {
    fn new(freq: f64) -> Bpf {
        let n = 2 * FILT_P200S400.len();
        let d = (n as f64 - 1.0) / 2.0;
        let taps = (0..n).map(|i| C::expj(TAU * freq * (i as f64 - d)) * FILT_P200S400[i.min(n - 1 - i)]).collect();
        Bpf { taps, hist: vec![C::default(); n], at: 0 }
    }
    fn run(&mut self, x: &mut [C]) {
        let n = self.taps.len();
        for v in x.iter_mut() {
            self.hist[self.at] = *v;
            let mut acc = C::default();
            let mut p = self.at;
            for t in &self.taps {
                acc += self.hist[p] * *t;
                p = if p == 0 { n - 1 } else { p - 1 };
            }
            *v = acc;
            self.at = (self.at + 1) % n;
        }
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum State {
    Search,
    Trial,
    Synced,
}

/// qpsk_mod: Gray-coded, index (bits[1] << 1) | bits[0].
fn qpsk(i: usize) -> C {
    [C::new(1.0, 0.0), C::new(0.0, 1.0), C::new(0.0, -1.0), C::new(-1.0, 0.0)][i & 3]
}
/// qpsk_demod: (bits[0], bits[1]).
fn qpsk_demod(s: C) -> (u8, u8) {
    let r = s * C::expj(ROT45);
    ((r.re <= 0.0) as u8, (r.im <= 0.0) as u8)
}

/// ofdm_rand_seed.
fn rand_seed(n: usize, mut seed: u64) -> Vec<u16> {
    (0..n)
        .map(|_| {
            seed = (1103515245 * seed + 12345) % 32768;
            seed as u16
        })
        .collect()
}

/// ofdm_esno_est_calc.
fn esno_est(rx: &[C]) -> f64 {
    let n = rx.len().max(1) as f64;
    let sig_var: f64 = rx.iter().map(|s| s.norm() / n).sum();
    let sig_rms = sig_var.sqrt();
    let (mut sx, mut sxx, mut k) = (0.0f64, 0.0f64, 0usize);
    for s in rx {
        if s.abs() > sig_rms {
            let v = if s.re.abs() > s.im.abs() { s.im } else { s.re };
            sx += v;
            sxx += v * v;
            k += 1;
        }
    }
    let kf = k as f64;
    let noise_var = 2.0 * if k > 1 { (kf * sxx - sx * sx) / (kf * (kf - 1.0)) } else { sig_var };
    10.0 * ((1e-12 + sig_var) / (1e-12 + noise_var)).log10()
}

pub struct Ofdm {
    pub mode: &'static Mode,
    m: usize,
    ncp: usize,
    nc: usize,
    ns: usize,
    np: usize,
    rs: f64,
    sps: usize,
    pub spf: usize,
    bitsperframe: usize,
    bitsperpacket: usize,
    rows: usize,
    nrxbufhistory: usize,
    nrxbufmin: usize,
    nrxbuf: usize,
    rxbufst: usize,
    pilots: Vec<C>,
    pilot_samples: Vec<C>,
    timing_norm: f64,
    /// cis((nlower + c) · doc · n) at n·(nc+2) + c: the carriers for dft/idft
    tab: Vec<C>,
    rxbuf: Vec<C>,
    rx_sym: Vec<Vec<C>>,
    rx_np: Vec<C>,
    rx_amp: Vec<f64>,
    tx_uw: Vec<u8>,
    uw_ind_sym: Vec<usize>,
    nuwframes: usize,
    pub state: State,
    timing_valid: bool,
    timing_mx: f64,
    timing_est: i32,
    sample_point: i32,
    nin: usize,
    pub foff_est_hz: f64,
    mean_amp: f64,
    low_bw: bool,
    frame_count: usize,
    sync_counter: usize,
    modem_frame: usize,
    packet_count: usize,
    /// FreeDATA's freedv_set_frames_per_burst(1): "burst" data mode, one packet per burst, postamble detector on
    burst: bool,
    preamble: Vec<C>,
    postamble: Vec<C>,
    /// conj(FFT) of the pre/postamble shifted to each coarse frequency (-50..50 Hz by 5), for the coarse burst search
    pre_spec: Vec<Vec<C>>,
    post_spec: Vec<Vec<C>>,
    bpf: Option<Bpf>,
}

impl Ofdm {
    pub fn new(mode: &'static Mode, burst: bool) -> Ofdm {
        let (nc, ns, np, bps) = (mode.nc, mode.ns, mode.np, 2);
        // codec2 works these out in float: f32 keeps M and Ncp as it has them (8000/(1/0.018) is 144 only just)
        let rs32 = 1.0f32 / mode.ts as f32;
        let m = (8000f32 / rs32) as usize;
        let ncp = (mode.tcp as f32 * 8000f32) as usize;
        let rs = rs32 as f64;
        let bitsperframe = (ns - 1) * nc * bps;
        let sps = m + ncp;
        let spf = ns * sps;
        let datamode = mode.sm == Sm::Data;
        let nrxbufhistory = if datamode { (np + 2) * spf } else { 0 };
        let nrxbufmin = 3 * spf + 3 * sps;
        let doc = TAU / (FS / rs);
        let nlower = (1500.0 / rs - nc as f64 / 2.0).round() - 1.0;
        let mut tab = Vec::with_capacity(m * (nc + 2));
        for n in 0..m {
            for c in 0..nc + 2 {
                tab.push(C::expj((nlower + c as f64) * doc * n as f64));
            }
        }
        let mut pilots: Vec<C> = (0..nc + 2).map(|i| C::new(PILOTS[i] as f64, 0.0)).collect();
        if !mode.edge_pilots {
            pilots[0] = C::default();
            pilots[nc + 1] = C::default();
        }
        let mut tx_uw = vec![0u8; mode.nuwbits];
        tx_uw[..mode.uw.len().min(mode.nuwbits)].copy_from_slice(&mode.uw[..mode.uw.len().min(mode.nuwbits)]);
        if mode.uw_tail {
            let l = mode.uw.len();
            tx_uw[mode.nuwbits - l..].copy_from_slice(mode.uw);
        }
        // UW symbol placement (integer divisions as in ofdm_create)
        let nuwsyms = mode.nuwbits / bps;
        let mut uw_step = nc + 1;
        if nuwsyms * uw_step / bps >= np * (ns - 1) * nc {
            uw_step = nc - 1;
        }
        let uw_ind_sym: Vec<usize> = (0..nuwsyms).map(|i| (i + 1) * uw_step / bps).collect();
        let nuwframes = (uw_ind_sym[nuwsyms - 1] + 1).div_ceil(bitsperframe / bps);
        let mut o = Ofdm {
            mode,
            m,
            ncp,
            nc,
            ns,
            np,
            rs,
            sps,
            spf,
            bitsperframe,
            bitsperpacket: np * bitsperframe,
            rows: ns - 1,
            nrxbufhistory,
            nrxbufmin,
            nrxbuf: nrxbufhistory + nrxbufmin,
            rxbufst: nrxbufhistory,
            pilots: pilots.clone(),
            pilot_samples: vec![],
            timing_norm: 0.0,
            tab,
            rxbuf: vec![C::default(); nrxbufhistory + nrxbufmin],
            rx_sym: vec![vec![C::default(); nc + 2]; ns + 3],
            rx_np: vec![C::default(); (ns - 1) * nc],
            rx_amp: vec![0.0; (ns - 1) * nc],
            tx_uw,
            uw_ind_sym,
            nuwframes,
            state: State::Search,
            timing_valid: false,
            timing_mx: 0.0,
            timing_est: 0,
            sample_point: 0,
            nin: spf,
            foff_est_hz: 0.0,
            mean_amp: 0.0,
            low_bw: false,
            frame_count: 0,
            sync_counter: 0,
            modem_frame: 0,
            packet_count: 0,
            burst: burst && datamode,
            preamble: vec![],
            postamble: vec![],
            pre_spec: vec![],
            post_spec: vec![],
            bpf: None,
        };
        // pilot waveform without its cyclic prefix (zeros instead), and the timing normaliser
        let p = o.idft(&pilots);
        o.pilot_samples = [vec![C::default(); ncp], p].concat();
        o.timing_norm = sps as f64 * o.pilot_samples.iter().map(|c| c.norm()).sum::<f64>();
        if datamode {
            o.preamble = o.preamble_wave(2);
            o.postamble = o.preamble_wave(3);
            if o.burst {
                o.pre_spec = o.spectra(&o.preamble);
                o.post_spec = o.spectra(&o.postamble);
            }
        }
        if mode.rx_bpf {
            // find_carrier_centre: the filter sits on the mean carrier frequency
            let centre = (0..nc + 2).map(|c| (nlower + c as f64) * doc).sum::<f64>() * (FS / TAU) / (nc + 2) as f64;
            o.bpf = Some(Bpf::new(centre / FS));
        }
        o
    }

    pub fn nin(&self) -> usize {
        self.nin
    }
    pub fn data_mode(&self) -> bool {
        self.mode.sm == Sm::Data
    }

    fn idft(&self, v: &[C]) -> Vec<C> {
        let w = self.nc + 2;
        let inv = 1.0 / self.m as f64;
        (0..self.m).map(|n| v.iter().enumerate().fold(C::default(), |a, (c, x)| a + *x * self.tab[n * w + c]) * inv).collect()
    }
    fn dft(&self, x: &[C], out: &mut [C]) {
        let w = self.nc + 2;
        for (c, o) in out.iter_mut().enumerate() {
            *o = x.iter().enumerate().fold(C::default(), |a, (n, s)| a + *s * self.tab[n * w + c].conj());
        }
    }

    /// ofdm_txframe without the clipper and filter: `np` modem frames of pilots and data symbols, with cyclic prefix.
    fn txframe(&self, syms: &[C], np: usize) -> Vec<C> {
        let mut out = Vec::with_capacity(np * self.spf);
        let mut s = 0;
        for r in 0..np * self.ns {
            let row: Vec<C> = if r % self.ns == 0 {
                self.pilots.clone()
            } else {
                let mut v = vec![C::default(); self.nc + 2];
                for x in v.iter_mut().take(self.nc + 1).skip(1) {
                    *x = syms.get(s).copied().unwrap_or_default();
                    s += 1;
                }
                v
            };
            let t = self.idft(&row);
            out.extend_from_slice(&t[self.m - self.ncp..]);
            out.extend_from_slice(&t);
        }
        out
    }

    /// ofdm_generate_preamble: one modem frame of ofdm_rand_seed bits, unscaled.
    fn preamble_wave(&self, seed: u64) -> Vec<C> {
        let r = rand_seed(self.bitsperframe, seed);
        let syms: Vec<C> = r.chunks(2).map(|b| qpsk((((b[0] > 16384) as usize) << 1) | (b[1] > 16384) as usize)).collect();
        self.txframe(&syms, 1)
    }

    /// The pilot correlation's carrier, shifted by -40/0/+40 Hz (ofdm_wval).
    fn wvec_pilot(&self, fcoarse: i32) -> Vec<C> {
        (0..self.sps)
            .map(|j| {
                let p = self.pilot_samples[j];
                let w = C::expj(-TAU * 40.0 / FS * j as f64);
                match fcoarse {
                    -40 => (w * p).conj(),
                    40 => w * p.conj(),
                    _ => p.conj(),
                }
            })
            .collect()
    }

    /// est_timing: (timing_est, timing_mx, timing_valid) over `rx` (at least spf + sps samples).
    fn est_timing(&self, rx: &[C], fcoarse: i32, step: usize) -> (usize, f64, bool) {
        let (spf, sps) = (self.spf, self.sps);
        let ncorr = rx.len().saturating_sub(spf + sps);
        let acc: f64 = rx.iter().map(|c| c.norm()).sum();
        let av = 1.0 / (2.0 * (self.timing_norm * acc / rx.len().max(1) as f64).sqrt() + 1e-12);
        let wv = self.wvec_pilot(fcoarse);
        let dot = |a: &[C]| a.iter().zip(&wv).fold(C::default(), |s, (x, y)| s + *x * *y);
        let (mut est, mut mx) = (0, 0.0f64);
        for i in (0..ncorr).step_by(step) {
            let c = (dot(&rx[i..i + sps]).abs() + dot(&rx[i + spf..i + spf + sps]).abs()) * av;
            if c > mx {
                (mx, est) = (c, i);
            }
        }
        let valid = rx.get(est).is_some_and(|c| c.abs() > 0.0) && mx > self.mode.timing_mx_thresh;
        (est, mx, valid)
    }

    /// est_freq_offset_pilot_corr: the -20..19 Hz offset whose pilot correlation peaks.
    fn est_freq_offset(&self, rx: &[C], t: usize, fcoarse: i32) -> f64 {
        let wv = self.wvec_pilot(fcoarse);
        let (mut best, mut fbest) = (0.0f64, 0.0f64);
        for f in -20..20 {
            let delta = C::expj(-TAU * f as f64 / FS);
            let (mut w, mut st, mut en) = (C::new(1.0, 0.0), C::default(), C::default());
            for (i, v) in wv.iter().enumerate() {
                let cs = *v * w;
                st += rx[t + i] * cs;
                en += rx[t + i + self.spf] * cs;
                w *= delta;
            }
            let a = st.abs() + en.abs();
            if a > best {
                (best, fbest) = (a, f as f64);
            }
        }
        fbest
    }

    /// est_timing_and_freq: joint search for a known sequence (burst acquisition).
    fn est_timing_and_freq(&self, rx: &[C], known: &[C], tstep: usize, fmin: f64, fmax: f64, fstep: f64) -> (usize, f64, f64) {
        let np = known.len();
        let ncorr = (rx.len() + 1).saturating_sub(np);
        let (mut max, mut t_est, mut f_est) = (0.0f64, 0usize, 0.0f64);
        let mut af = fmin;
        while af <= fmax {
            let w = TAU * af / FS;
            let mvec: Vec<C> = known.iter().enumerate().map(|(i, k)| (*k * C::expj(w * i as f64)).conj()).collect();
            for t in (0..ncorr).step_by(tstep) {
                let c = rx[t..t + np].iter().zip(&mvec).fold(C::default(), |s, (x, y)| s + *x * *y).abs();
                if c > max {
                    (max, t_est, f_est) = (c, t, af);
                }
            }
            af += fstep;
        }
        let mag1: f64 = known.iter().map(|k| k.norm()).sum();
        let mag2: f64 = rx[t_est..(t_est + np).min(rx.len())].iter().map(|k| k.norm()).sum();
        (t_est, f_est, max * max / (mag1 * mag2 + 1e-12))
    }

    /// The coarse grid's known sequences, conj(FFT) at each frequency step.
    fn spectra(&self, known: &[C]) -> Vec<Vec<C>> {
        let mut out = vec![];
        let mut af = -50.0f64;
        while af <= 50.0 {
            let w = TAU * af / FS;
            let mut b = vec![C::default(); CORR_N];
            for (i, k) in known.iter().enumerate() {
                b[i] = *k * C::expj(w * i as f64);
            }
            fft(&mut b);
            out.push(b.iter().map(|v| v.conj()).collect());
            af += 5.0;
        }
        out
    }

    /// burst_acquisition_detector: the coarse grid (time step 4, -50..50 Hz by 5), then refined by 1 sample and 1 Hz;
    /// ct_est from rx[n]. The coarse correlations go through an FFT (same sums as est_timing_and_freq's).
    fn burst_detect(&self, n: usize, known: &[C], spec: &[Vec<C>]) -> (i64, f64, f64) {
        let spf = self.spf;
        let mut x = vec![C::default(); CORR_N];
        x[..2 * spf].copy_from_slice(&self.rxbuf[n..n + 2 * spf]);
        fft(&mut x);
        let (mut max, mut ct, mut f) = (0.0f64, 0usize, 0.0f64);
        for (fi, s) in spec.iter().enumerate() {
            let mut c: Vec<C> = x.iter().zip(s).map(|(a, b)| *a * *b).collect();
            ifft(&mut c);
            for t in (0..=spf).step_by(4) {
                let a = c[t].abs() / CORR_N as f64;
                if a > max {
                    (max, ct, f) = (a, t, -50.0 + 5.0 * fi as f64);
                }
            }
        }
        let fine_st = n + ct - 2;
        let (ct2, f2, mx) = self.est_timing_and_freq(&self.rxbuf[fine_st..fine_st + spf + 4], known, 1, f - 3.0, f + 3.0, 1.0);
        (ct2 as i64 + fine_st as i64 - n as i64, f2, mx)
    }

    fn shift_in(&mut self, x: &[C]) {
        let (n, nin) = (self.nrxbuf, self.nin.min(self.nrxbuf));
        self.rxbuf.copy_within(nin.., 0);
        for (d, s) in self.rxbuf[n - nin..].iter_mut().zip(x.iter().chain(std::iter::repeat(&C::default()))) {
            *d = *s;
        }
        if let Some(b) = self.bpf.as_mut() {
            b.run(&mut self.rxbuf[n - nin..]);
        }
    }

    /// ofdm_sync_search_burst.
    fn search_burst(&mut self) {
        let st = self.rxbufst + self.m + self.ncp + self.spf;
        let pre = self.burst_detect(st, &self.preamble, &self.pre_spec);
        let post = self.burst_detect(st, &self.postamble, &self.post_spec);
        let is_post = post.2 > pre.2;
        let (ct, f, mx) = if is_post { post } else { pre };
        self.timing_valid = mx > self.mode.timing_mx_thresh;
        if self.timing_valid {
            if is_post {
                // back up to the packet's first modem frame
                self.nin = 0;
                self.rxbufst = (self.rxbufst as i64 + ct - (self.np * self.spf) as i64).max(0) as usize;
            } else {
                self.nin = (self.spf as i64 + ct - 1).max(0) as usize;
            }
        } else {
            self.nin = self.spf;
        }
        self.foff_est_hz = f;
        self.timing_mx = mx;
    }

    /// ofdm_sync_search_stream.
    fn search_stream(&mut self) {
        let st = self.rxbufst + self.spf + self.sps;
        let en = st + 2 * self.spf + self.sps;
        let (mut ct, mut mx, mut fc, mut valid) = (0, 0.0f64, 0, false);
        for af in [-40, 0, 40] {
            let (c, m, v) = self.est_timing(&self.rxbuf[st..en], af, 2);
            if m > mx {
                (ct, mx, fc, valid) = (c, m, af, v);
            }
        }
        let coarse = self.est_freq_offset(&self.rxbuf[st..], ct, fc) + fc as f64;
        self.timing_valid = valid;
        if valid {
            self.nin = ct;
            self.sample_point = 0;
            self.timing_est = 0;
            self.foff_est_hz = coarse;
        } else {
            self.nin = self.spf;
        }
        self.timing_mx = mx;
    }

    /// ofdm_demod_core: one modem frame of data symbols (rx_np) and their amplitudes (rx_amp).
    fn demod(&mut self) {
        let (sps, spf, m, nc, ns) = (self.sps, self.spf, self.m, self.nc, self.ns);
        let woff = TAU * self.foff_est_hz / FS;
        let base = self.rxbufst as i64;
        let ftw = self.mode.ftwindowwidth as i64;
        let ok = |st: i64, len: usize, n: usize| st >= 0 && st as usize + len <= n;
        // timing: re-estimated at the start of every frame
        let st = base + (sps + spf) as i64 - ftw / 2 + self.timing_est as i64;
        let len = spf - 1 + sps + ftw as usize;
        if !ok(st, len, self.nrxbuf) {
            self.state = State::Search;
            return;
        }
        let st = st as usize;
        let work: Vec<C> = (st..st + len).map(|i| self.rxbuf[i] * C::expj(-woff * i as f64)).collect();
        let (ft, mx, valid) = self.est_timing(&work, 0, 1);
        (self.timing_mx, self.timing_valid) = (mx, valid);
        self.timing_est += ft as i32 - (ftw as i32 + 1) / 2 + 1;
        self.sample_point = self.sample_point.max(self.timing_est + 4).min(self.timing_est + self.ncp as i32 - 4);
        // down-convert the previous pilot, this frame (pilot, data, next pilot) and the future pilot
        let rows: Vec<i64> = std::iter::once(sps as i64).chain((0..ns + 1).map(|r| (sps + spf + r * sps) as i64)).chain(std::iter::once((sps + 3 * spf) as i64)).collect();
        for (r, off) in rows.into_iter().enumerate() {
            let st = base + off + 1 + self.sample_point as i64;
            if !ok(st, m, self.nrxbuf) {
                self.state = State::Search;
                return;
            }
            let st = st as usize;
            let work: Vec<C> = (st..st + m).map(|j| self.rxbuf[j] * C::expj(-woff * j as f64)).collect();
            let mut out = vec![C::default(); nc + 2];
            self.dft(&work, &mut out);
            self.rx_sym[r] = out;
        }
        // frequency error from this and the next pilot
        let sum = |v: &[C]| v.iter().fold(C::default(), |a, b| a + *b);
        let fe = sum(&self.rx_sym[1]).conj() * sum(&self.rx_sym[ns + 1]) + C::new(1e-6, 0.0);
        let mut fhz = fe.arg() * self.rs / (TAU * ns as f64);
        if self.mode.foff_limiter {
            fhz = fhz.clamp(-1.0, 1.0);
        }
        self.foff_est_hz += 0.1 * fhz;
        // pilot phase (and amplitude) per carrier
        let mut ph = vec![0f64; nc + 2];
        let mut amp = vec![0f64; nc + 2];
        for i in 1..nc + 1 {
            let rect = if self.low_bw {
                let mut a = C::default();
                for r in [1, ns + 1, 0, ns + 2] {
                    for j in i - 1..i + 2 {
                        a += self.rx_sym[r][j] * self.pilots[j].conj();
                    }
                }
                a * (1.0 / 12.0)
            } else {
                (self.rx_sym[1][i] * self.pilots[i].conj() + self.rx_sym[ns + 1][i] * self.pilots[i].conj()) * 0.5
            };
            ph[i] = rect.arg();
            amp[i] = rect.abs();
        }
        let mut sum_amp = 0.0;
        for rr in 0..self.rows {
            for i in 1..nc + 1 {
                let c = self.rx_sym[rr + 2][i] * C::expj(-ph[i]);
                self.rx_np[rr * nc + i - 1] = c;
                self.rx_amp[rr * nc + i - 1] = amp[i];
                sum_amp += amp[i];
            }
        }
        self.mean_amp = 0.9 * self.mean_amp + 0.1 * sum_amp / (self.rows * nc) as f64;
        // sample clock offset: slip a quarter symbol when timing drifts
        self.nin = spf;
        let (thresh, tshift) = ((sps / 8) as i32, (sps / 4) as i32);
        if self.timing_est > thresh {
            self.nin = spf + tshift as usize;
            self.timing_est -= tshift;
            self.sample_point -= tshift;
        } else if self.timing_est < -thresh {
            self.nin = spf - tshift as usize;
            self.timing_est += tshift;
            self.sample_point += tshift;
        }
        // use samples already in rxbuf when there are enough (burst mode after a postamble)
        let next = self.rxbufst + self.nin;
        if next + self.nrxbufmin <= self.nrxbuf {
            self.rxbufst = next;
            self.nin = 0;
        }
    }

    fn reset_rxbuf(&mut self) {
        self.rxbufst = self.nrxbufhistory;
        self.rxbuf.iter_mut().for_each(|c| *c = C::default());
    }

    /// ofdm_sync_state_machine (voice1, voice2, data streaming/burst).
    fn state_machine(&mut self, rx_uw: &[u8]) {
        let mut next = self.state;
        let uw_errors = self.tx_uw.iter().zip(rx_uw).filter(|(a, b)| a != b).count();
        match self.mode.sm {
            Sm::Voice1 | Sm::Voice2 => {
                if self.state == State::Search && self.timing_valid {
                    self.frame_count = 0;
                    self.sync_counter = 0;
                    next = State::Trial;
                }
                if self.state != State::Search {
                    self.frame_count += 1;
                    if self.mode.sm == Sm::Voice1 {
                        if self.state == State::Trial {
                            if uw_errors > 2 {
                                self.sync_counter += 1;
                                self.frame_count = 0;
                            }
                            if self.sync_counter == 2 {
                                next = State::Search;
                                self.low_bw = false;
                            }
                            if self.frame_count == 4 {
                                next = State::Synced;
                                self.low_bw = true;
                            }
                        } else {
                            self.sync_counter = if uw_errors > 2 { self.sync_counter + 1 } else { 0 };
                            if self.sync_counter > 6 {
                                next = State::Search;
                                self.low_bw = false;
                            }
                        }
                    } else if self.state == State::Trial {
                        next = if uw_errors <= self.mode.bad_uw_errors { State::Synced } else { State::Search };
                    } else {
                        self.sync_counter = if uw_errors > self.mode.bad_uw_errors { self.sync_counter + 1 } else { 0 };
                        if self.sync_counter == 6 {
                            next = State::Search;
                        }
                    }
                }
            }
            Sm::Data if !self.burst => {
                if self.state == State::Search && self.timing_valid {
                    self.sync_counter = 0;
                    next = State::Trial;
                }
                if self.state == State::Trial {
                    if uw_errors < self.mode.bad_uw_errors {
                        next = State::Synced;
                        self.packet_count = 0;
                        self.modem_frame = self.nuwframes;
                    } else {
                        self.sync_counter += 1;
                        if self.sync_counter > self.np {
                            next = State::Search;
                        }
                    }
                }
                if self.state == State::Synced {
                    self.modem_frame += 1;
                    if self.modem_frame >= self.np {
                        self.modem_frame = 0;
                        self.packet_count += 1;
                    }
                }
            }
            Sm::Data => {
                if self.state == State::Search && self.timing_valid {
                    self.sync_counter = 0;
                    next = State::Trial;
                }
                if self.state == State::Trial {
                    self.sync_counter += 1;
                    if self.sync_counter == self.nuwframes {
                        if uw_errors < self.mode.bad_uw_errors {
                            next = State::Synced;
                            self.packet_count = 0;
                            self.modem_frame = self.nuwframes;
                        } else {
                            next = State::Search;
                            self.reset_rxbuf();
                        }
                    }
                }
                if self.state == State::Synced {
                    self.modem_frame += 1;
                    if self.modem_frame >= self.np {
                        self.modem_frame = 0;
                        self.packet_count += 1;
                        // one packet per burst
                        next = State::Search;
                        self.reset_rxbuf();
                    }
                }
            }
        }
        self.state = next;
    }
}

/// A decoded packet: its data bits (the LDPC codeword's data part, with the CRC in data modes), whether every parity
/// check held (voice) or the CRC matched (data), the SNR estimate (dB in 3 kHz), the frequency offset and the text bits.
pub struct Packet {
    pub bits: Vec<u8>,
    pub ok: bool,
    pub snr_db: f64,
    pub foff_hz: f64,
    pub txt: Vec<u8>,
}

/// freedv_comp_short_rx_ofdm: the modem plus its packet buffer, UW, LDPC decoder and (data) CRC.
pub struct Rx {
    pub ofdm: Ofdm,
    ldpc: Ldpc,
    syms: Vec<C>,
    amps: Vec<f64>,
}

impl Rx {
    pub fn new(mode: &'static Mode, burst: bool) -> Rx {
        let ofdm = Ofdm::new(mode, burst);
        let payload = ofdm.bitsperpacket - mode.nuwbits - mode.txtbits;
        let ldpc = Ldpc::new(mode.code, payload - mode.code.m);
        let n = ofdm.bitsperpacket / 2;
        Rx { ofdm, ldpc, syms: vec![C::default(); n], amps: vec![0.0; n] }
    }
    pub fn data_bits(&self) -> usize {
        self.ldpc.data_bits
    }
    pub fn nin(&self) -> usize {
        self.ofdm.nin
    }
    pub fn sync(&self) -> bool {
        self.ofdm.state != State::Search
    }
    pub fn trial(&self) -> bool {
        self.ofdm.state == State::Trial
    }

    /// One call of the receiver with `nin()` samples (8 kHz, real or complex).
    pub fn step(&mut self, x: &[C]) -> Option<Packet> {
        let o = &mut self.ofdm;
        let mut rx_uw = vec![0u8; o.mode.nuwbits];
        let mut out = None;
        if o.state == State::Search {
            o.shift_in(x);
            if o.burst {
                o.search_burst();
            } else {
                o.search_stream();
            }
        }
        if o.state != State::Search {
            o.shift_in(x);
            o.demod();
            let nf = o.bitsperframe / 2;
            let n = self.syms.len();
            self.syms.copy_within(nf.., 0);
            self.amps.copy_within(nf.., 0);
            self.syms[n - nf..].copy_from_slice(&o.rx_np);
            self.amps[n - nf..].copy_from_slice(&o.rx_amp);
            // the UW, as its frames enter the packet buffer
            let st_uw = n - o.nuwframes * nf;
            let mut u = 0;
            for s in 0..nf * o.nuwframes {
                if u < o.uw_ind_sym.len() && s == o.uw_ind_sym[u] {
                    let (b0, b1) = qpsk_demod(self.syms[st_uw + s]);
                    rx_uw[2 * u] = b1;
                    rx_uw[2 * u + 1] = b0;
                    u += 1;
                }
            }
            if o.modem_frame == o.np - 1 {
                out = Some(self.packet());
            }
        }
        let o = &mut self.ofdm;
        o.state_machine(&rx_uw);
        out
    }

    fn packet(&self) -> Packet {
        let o = &self.ofdm;
        let ntxt = o.mode.txtbits / 2;
        let n = self.syms.len();
        let (mut ps, mut pa, mut u) = (vec![], vec![], 0);
        for s in 0..n - ntxt {
            if u < o.uw_ind_sym.len() && s == o.uw_ind_sym[u] {
                u += 1;
            } else {
                ps.push(self.syms[s]);
                pa.push(self.amps[s]);
            }
        }
        let mut txt = vec![];
        for s in &self.syms[n - ntxt..] {
            let (b0, b1) = qpsk_demod(*s);
            txt.extend([b1, b0]);
        }
        let llr = symbols_to_llrs(&deinterleave(&ps), &deinterleave(&pa), 3.0, o.mean_amp);
        let (bits, parity_ok) = self.ldpc.decode(&llr);
        let ok = if o.data_mode() {
            let b = pack(&bits);
            let l = b.len();
            l >= 2 && crc16(&b[..l - 2]) == u16::from_be_bytes([b[l - 2], b[l - 1]])
        } else {
            parity_ok
        };
        let esno = esno_est(&self.syms);
        let snr_db = esno + 10.0 * ((o.nc as f64 * o.rs) / 3000.0).log10() + 10.0 * ((o.ncp + o.m) as f64 / o.m as f64).log10();
        Packet { bits, ok, snr_db, foff_hz: o.foff_est_hz, txt }
    }
}

/// Test transmitter (freedv_comptx_ofdm / ofdm_ldpc_interleave_tx / freedv_rawdatapreamble/postambletx, without the
/// clipper and band-pass filter): one packet of complex 8 kHz samples, framed by pre- and postamble in data modes.
#[cfg(test)]
pub fn tx_packet(mode: &'static Mode, data: &[u8], txt: &[u8]) -> Vec<C> {
    let rx = Rx::new(mode, false);
    let o = &rx.ofdm;
    let cw = rx.ldpc.encode(data);
    let syms: Vec<C> = cw.chunks(2).map(|b| qpsk(((b[0] as usize) << 1) | b[1] as usize)).collect();
    let syms = super::ldpc::interleave(&syms);
    let n = o.bitsperpacket / 2;
    let (ntxt, mut u, mut p) = (mode.txtbits / 2, 0, 0);
    let mut pkt = vec![];
    for s in 0..n - ntxt {
        if u < o.uw_ind_sym.len() && s == o.uw_ind_sym[u] {
            pkt.push(qpsk(((o.tx_uw[2 * u] as usize) << 1) | o.tx_uw[2 * u + 1] as usize));
            u += 1;
        } else {
            pkt.push(syms[p]);
            p += 1;
        }
    }
    for t in 0..ntxt {
        pkt.push(qpsk(((txt[2 * t] as usize) << 1) | txt[2 * t + 1] as usize));
    }
    let body = o.txframe(&pkt, o.np);
    if o.data_mode() {
        [o.preamble.clone(), body, o.postamble.clone()].concat()
    } else {
        body
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::dsp::Rng;

    /// A channel: real part of the signal shifted by `foff` Hz, sample clock off by `ppm` (linear interpolation), a
    /// slow frequency drift of `drift` Hz/s, white noise at `snr_db` in 3 kHz, at unit-ish level; silence around.
    pub fn channel(tx: &[C], foff: f64, drift: f64, ppm: f64, snr_db: f64, seed: u64) -> Vec<f32> {
        let p: f64 = tx.iter().map(|c| c.re * c.re).sum::<f64>() / tx.len() as f64;
        let g = 0.3 / p.sqrt();
        let mut rng = Rng(seed);
        let noise = 0.3 * 10f64.powf(-snr_db / 20.0) * (4000.0 / 3000.0f64).sqrt();
        let pad = 4000;
        let n = tx.len() + 2 * pad;
        let step = 1.0 + ppm * 1e-6;
        let (mut ph, mut out, mut t) = (0.0f64, vec![], 0.0f64);
        while (t as usize) < n - 1 {
            let i = t as usize;
            let fr = t - i as f64;
            let at = |k: usize| if k >= pad && k - pad < tx.len() { tx[k - pad] } else { C::default() };
            let s = at(i) * (1.0 - fr) + at(i + 1) * fr;
            let f = foff + drift * t / 8000.0;
            ph += 2.0 * std::f64::consts::PI * f / 8000.0;
            out.push(((s * C::expj(ph)).re * g + noise * rng.gauss() as f64) as f32);
            t += step;
        }
        out
    }

    pub fn run(rx: &mut Rx, x: &[f32]) -> Vec<Packet> {
        let (mut out, mut at) = (vec![], 0);
        loop {
            let nin = rx.nin();
            if at + nin > x.len() {
                break;
            }
            let b: Vec<C> = x[at..at + nin].iter().map(|&v| C::new(v as f64, 0.0)).collect();
            at += nin;
            out.extend(rx.step(&b));
        }
        out
    }

    #[test]
    fn data_modes_decode_through_noise_offset_and_drift() {
        let mut rng = Rng(3);
        for (mode, snr) in [(&DATAC0, 4.0), (&DATAC1, 8.0), (&DATAC3, 3.0), (&DATAC4, 0.0), (&DATAC13, 0.0), (&DATAC14, 2.0)] {
            let rx0 = Rx::new(mode, true);
            let nb = rx0.data_bits();
            let mut sig = vec![];
            let mut sent = vec![];
            for _ in 0..2 {
                let mut bytes: Vec<u8> = (0..nb / 8 - 2).map(|_| (rng.next() * 256.0) as u8).collect();
                let c = crc16(&bytes);
                bytes.extend(c.to_be_bytes());
                let bits: Vec<u8> = bytes.iter().flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1)).collect();
                sig.extend(tx_packet(mode, &bits, &[]));
                sig.extend(vec![C::default(); 3000]);
                sent.push(bits);
            }
            let x = channel(&sig, 17.0, 0.2, 80.0, snr, 9);
            let mut rx = Rx::new(mode, true);
            let got: Vec<Packet> = run(&mut rx, &x).into_iter().filter(|p| p.ok).collect();
            assert_eq!(got.len(), 2, "{}", mode.name);
            for (g, s) in got.iter().zip(&sent) {
                assert_eq!(&g.bits, s, "{}", mode.name);
            }
        }
    }

    #[test]
    fn voice_modes_sync_and_decode_their_codewords() {
        let mut rng = Rng(4);
        for (mode, snr) in [(&M700D, 2.0), (&M700E, 6.0)] {
            let nb = Rx::new(mode, false).data_bits();
            let frames: Vec<Vec<u8>> = (0..40).map(|_| (0..nb).map(|_| (rng.next() > 0.5) as u8).collect()).collect();
            let txt = vec![1u8, 0, 1, 1];
            let sig: Vec<C> = frames.iter().flat_map(|f| tx_packet(mode, f, &txt)).collect();
            let x = channel(&sig, -23.0, 0.3, -120.0, snr, 21);
            let mut rx = Rx::new(mode, false);
            let got = run(&mut rx, &x);
            let hits = got.iter().filter(|p| frames.iter().any(|f| *f == p.bits)).count();
            assert!(hits >= 30, "{}: {hits} of {} frames", mode.name, got.len());
            // the text bits have no FEC: most, not all, come through
            let ok: Vec<&Packet> = got.iter().filter(|p| p.ok).collect();
            assert!(ok.iter().filter(|p| p.txt[..] == txt[..mode.txtbits]).count() * 4 >= ok.len() * 3, "{}", mode.name);
        }
    }
}
