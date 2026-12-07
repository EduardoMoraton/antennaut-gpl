//! The FDMDV demodulator and FreeDV 1600 framing: 16 DQPSK carriers at 50 baud plus a BPSK pilot, 75 Hz apart around
//! 1500 Hz; 20 ms modem frames of 32 bits, paired into one 64-bit frame (52 Codec 2 1300 bits, Golay (23,12) parity
//! over the 12 most sensitive bits, a spare bit). From codec2: fdmdv.c (fdmdv_create, fdmdv_set_fsep,
//! generate_pilot_fdm, generate_pilot_lut, lpf_peak_pick, rx_est_freq_offset, fdmdv_freq_shift, rxdec_filter,
//! down_convert_and_rx_filter, rx_est_timing, qpsk_to_bits, snr_update, freq_state, fdmdv_demod; the test modulator
//! follows bits_to_dqpsk_symbols, tx_filter, fdm_upconvert), fdmdv_internal.h, freedv_1600.c
//! (freedv_comprx_fdmdv_1600, freedv_comptx_fdmdv_1600); the Golay decoder (golay23.c) is horus.rs's. Copyright (C)
//! 2012-2016 David Rowe. LGPL-2.1, used here under GPL-3.0-or-later.
use super::fdmdv_coeff::{GT_ALPHA5_ROOT, HANNING, PILOT_COEFF, RXDEC_COEFF};
use super::{fft, C};
use crate::nodes::horus::golay_decode;

const FS: f64 = 8000.0;
const PI: f64 = 3.141592654;
const NC: usize = 16;
const M: usize = 160;
const P: usize = 4;
const Q: usize = M / 4;
const NT: usize = 5;
const NFILTER: usize = 960;
const NRXDEC: usize = 31;
const NPILOTCOEFF: usize = 30;
const NPILOTBASEBAND: usize = NPILOTCOEFF + M + M / P;
const NPILOTLPF: usize = 4 * M;
const MPILOTFFT: usize = 256;
const NSYNC_MEM: usize = 6;
const NRX_FDM_MEM: usize = NFILTER + M + M / P;
const NRXDECMEM: usize = NRXDEC + M + M / P;
const FSEP: f64 = 75.0;
const FCENTRE: f64 = 1500.0;
const TRACK_COEFF: f64 = 0.5;
const SNR_COEFF: f64 = 0.9;
const SYNC_UW: [i32; NSYNC_MEM] = [1, -1, 1, -1, 1, -1];
const PI_ON_4: C = C { re: 0.70710678118654752439, im: 0.70710678118654752439 };

/// Bits per 20 ms modem frame.
pub const BITS: usize = 2 * NC;

fn carriers() -> ([C; NC + 1], [f64; NC + 1]) {
    let mut freq = [C::new(1.0, 0.0); NC + 1];
    let mut pol = [0f64; NC + 1];
    for c in 0..NC {
        let k = if c < NC / 2 { c as f64 - (NC / 2) as f64 } else { c as f64 - (NC / 2) as f64 + 1.0 };
        pol[c] = 2.0 * PI * k * FSEP / FS;
        freq[c] = C::expj(pol[c]);
    }
    (freq, pol)
}

/// generate_pilot_fdm: one frame of the filtered +1 -1 pilot at baseband (the pilot's carrier is 0 Hz).
fn pilot_frame(bit: &mut bool, symbol: &mut f64, mem: &mut [f64; NFILTER]) -> [f64; M] {
    if *bit {
        *symbol = -*symbol;
    }
    *bit = !*bit;
    mem[NFILTER - 1] = (2f64.sqrt() / 2.0) * *symbol;
    let mut out = [0f64; M];
    for (i, o) in out.iter_mut().enumerate() {
        let mut acc = 0.0;
        let (mut j, mut k) = (M - 1, M - i - 1);
        while j < NFILTER {
            acc += M as f64 * mem[j] * GT_ALPHA5_ROOT[k] as f64;
            j += M;
            k += M;
        }
        *o = 2f64.sqrt() * 2.0 * acc;
    }
    mem.copy_within(M.., 0);
    mem[NFILTER - M..].fill(0.0);
    out
}

pub struct Fdmdv {
    freq: [C; NC + 1],
    freq_pol: [f64; NC + 1],
    phase_rx: [C; NC + 1],
    pilot_lut: Vec<f64>,
    lut_i: usize,
    prev_lut_i: usize,
    pilot_bb: [Vec<C>; 2],
    pilot_lpf: [Vec<C>; 2],
    fbb_phase_rx: C,
    foff: f64,
    foff_phase: C,
    rxdec_mem: Vec<C>,
    rx_fdm_mem: Vec<C>,
    timing_mem: Vec<[C; NT * P]>,
    prev_rx: [C; NC + 1],
    sig_est: [f64; NC + 1],
    noise_est: [f64; NC + 1],
    pub sync: bool,
    fest_state: u8,
    timer: u32,
    sync_mem: [i32; NSYNC_MEM],
    pub nin: usize,
}

impl Default for Fdmdv {
    fn default() -> Self {
        Self::new()
    }
}

impl Fdmdv {
    pub fn new() -> Fdmdv {
        let (freq, freq_pol) = carriers();
        // generate_pilot_lut: frames 4..8 of the pilot once the filter is full, conjugated (real here)
        let (mut bit, mut sym, mut mem) = (false, 2f64.sqrt(), [0f64; NFILTER]);
        let mut pilot_lut = vec![];
        for f in 0..8 {
            let p = pilot_frame(&mut bit, &mut sym, &mut mem);
            if f >= 4 {
                pilot_lut.extend_from_slice(&p);
            }
        }
        Fdmdv {
            freq,
            freq_pol,
            phase_rx: [C::new(1.0, 0.0); NC + 1],
            pilot_lut,
            lut_i: 0,
            prev_lut_i: 3 * M,
            pilot_bb: [vec![C::default(); NPILOTBASEBAND], vec![C::default(); NPILOTBASEBAND]],
            pilot_lpf: [vec![C::default(); NPILOTLPF], vec![C::default(); NPILOTLPF]],
            fbb_phase_rx: C::new(1.0, 0.0),
            foff: 0.0,
            foff_phase: C::new(1.0, 0.0),
            rxdec_mem: vec![C::default(); NRXDECMEM],
            rx_fdm_mem: vec![C::default(); NRX_FDM_MEM],
            timing_mem: vec![[C::default(); NT * P]; NC + 1],
            prev_rx: [C::new(1.0, 0.0); NC + 1],
            sig_est: [0.0; NC + 1],
            noise_est: [0.0; NC + 1],
            sync: false,
            fest_state: 0,
            timer: 0,
            sync_mem: [0; NSYNC_MEM],
            nin: M,
        }
    }

    /// fdmdv_freq_shift.
    fn freq_shift(x: &[C], foff: f64, phase: &mut C) -> Vec<C> {
        let r = C::expj(2.0 * PI * foff / FS);
        let out = x
            .iter()
            .map(|&v| {
                *phase *= r;
                v * *phase
            })
            .collect();
        *phase = *phase * (1.0 / phase.abs().max(1e-30));
        out
    }

    /// lpf_peak_pick: low-pass the pilot product, then the peak of its decimated, windowed spectrum.
    fn lpf_peak_pick(bb: &[C], lpf: &mut [C], nin: usize, do_fft: bool) -> (f64, f64) {
        lpf.copy_within(nin.., 0);
        for (i, j) in (NPILOTLPF - nin..NPILOTLPF).zip(NPILOTBASEBAND - nin..) {
            let mut acc = C::default();
            for k in 0..NPILOTCOEFF {
                acc += bb[j + 1 + k - NPILOTCOEFF] * PILOT_COEFF[k] as f64;
            }
            lpf[i] = acc;
        }
        if !do_fft {
            return (0.0, 0.0);
        }
        let mpilot = (FS / (2.0 * 200.0)) as usize;
        let mut s = vec![C::default(); MPILOTFFT];
        for (j, i) in (0..NPILOTLPF).step_by(mpilot).enumerate() {
            s[j] = lpf[i] * HANNING[i] as f64;
        }
        fft(&mut s);
        let (mut imax, mut ix) = (0.0, 0);
        for (i, v) in s.iter().enumerate() {
            if v.norm() > imax {
                imax = v.norm();
                ix = i;
            }
        }
        let r = 2.0 * 200.0 / MPILOTFFT as f64;
        let foff = if ix >= MPILOTFFT / 2 { (ix as f64 - MPILOTFFT as f64) * r } else { ix as f64 * r };
        (foff, imax)
    }

    /// rx_est_freq_offset: the pilot product at two time shifts of the local pilot, the stronger peak wins.
    fn est_freq_offset(&mut self, x: &[C], do_fft: bool) -> f64 {
        let nin = x.len();
        for b in self.pilot_bb.iter_mut() {
            b.copy_within(nin.., 0);
        }
        for (i, &v) in x.iter().enumerate() {
            let j = NPILOTBASEBAND - nin + i;
            self.pilot_bb[0][j] = v * self.pilot_lut[self.lut_i];
            self.pilot_bb[1][j] = v * self.pilot_lut[self.prev_lut_i];
            self.lut_i = (self.lut_i + 1) % (4 * M);
            self.prev_lut_i = (self.prev_lut_i + 1) % (4 * M);
        }
        let (f1, m1) = Self::lpf_peak_pick(&self.pilot_bb[0], &mut self.pilot_lpf[0], nin, do_fft);
        let (f2, m2) = Self::lpf_peak_pick(&self.pilot_bb[1], &mut self.pilot_lpf[1], nin, do_fft);
        if m1 > m2 {
            f1
        } else {
            f2
        }
    }

    /// rxdec_filter (±1 kHz) then down_convert_and_rx_filter at rate Q: P (±1) filtered samples per carrier.
    fn filter(&mut self, x: &[C]) -> Vec<Vec<C>> {
        let nin = x.len();
        self.rxdec_mem.copy_within(nin.., 0);
        self.rxdec_mem[NRXDECMEM - nin..].copy_from_slice(x);
        let st = NRXDECMEM - nin - NRXDEC + 1;
        let filt: Vec<C> = (0..nin)
            .map(|i| {
                let mut acc = C::default();
                for (k, &c) in RXDEC_COEFF.iter().enumerate() {
                    acc += self.rxdec_mem[st + i + k] * c as f64;
                }
                acc
            })
            .collect();
        self.rx_fdm_mem.copy_within(nin.., 0);
        self.rx_fdm_mem[NRX_FDM_MEM - nin..].copy_from_slice(&filt);
        let dec = M / Q;
        let st = NRX_FDM_MEM - nin - NFILTER;
        let mut bb = vec![C::default(); NRX_FDM_MEM];
        let mut out = vec![];
        for c in 0..NC + 1 {
            self.phase_rx[c] *= C::expj(-self.freq_pol[c] * NFILTER as f64);
            let mut f = self.freq[c];
            for _ in 0..dec - 1 {
                f *= self.freq[c];
            }
            for i in (st..NRX_FDM_MEM).step_by(dec) {
                self.phase_rx[c] *= f;
                bb[i] = self.rx_fdm_mem[i] * self.phase_rx[c].conj();
            }
            let mut ks = vec![];
            for i in (0..nin).step_by(M / P) {
                let mut acc = C::default();
                for m in (0..NFILTER).step_by(dec) {
                    acc += bb[st + i + m] * GT_ALPHA5_ROOT[m] as f64;
                }
                ks.push(acc * dec as f64);
            }
            out.push(ks);
            self.phase_rx[c] = self.phase_rx[c] * (1.0 / self.phase_rx[c].abs().max(1e-30));
        }
        out
    }

    /// rx_est_timing: symbol timing from the envelope's symbol-rate component; symbols interpolated there.
    fn est_timing(&mut self, filt: &[Vec<C>], nin: usize) -> ([C; NC + 1], f64) {
        let k = filt[0].len();
        let mut env = [0f64; NT * P];
        for (c, mem) in self.timing_mem.iter_mut().enumerate() {
            mem.copy_within(k.., 0);
            mem[NT * P - k..].copy_from_slice(&filt[c]);
            for (e, v) in env.iter_mut().zip(mem.iter()) {
                *e += v.abs();
            }
        }
        let (mut x, mut ph, f) = (C::default(), C::new(1.0, 0.0), C::expj(2.0 * PI / P as f64));
        for e in env {
            x += ph * e;
            ph *= f;
        }
        let mut norm = x.im.atan2(x.re) / (2.0 * PI);
        if !norm.is_finite() {
            norm = 0.0;
        }
        let mut t = norm * P as f64 + (P / 4) as f64;
        if t > P as f64 {
            t -= P as f64;
        }
        if t < -(P as f64) {
            t += P as f64;
        }
        t += (NT / 2 * P) as f64;
        let lo = (t.floor() as usize).clamp(1, NT * P);
        let hi = (t.ceil() as usize).clamp(1, NT * P);
        let fract = t - t.floor();
        let syms = std::array::from_fn(|c| self.timing_mem[c][lo - 1] * (1.0 - fract) + self.timing_mem[c][hi - 1] * fract);
        let _ = nin;
        (syms, norm * M as f64)
    }

    /// One modem frame of `self.nin` samples (complex, 8 kHz) → 32 bits and the reliable sync bit; updates `nin`.
    pub fn demod(&mut self, x: &[C]) -> ([u8; BITS], bool) {
        let nin = x.len().min(M + M / P);
        let x = &x[..nin];
        let bb = Self::freq_shift(x, -FCENTRE, &mut self.fbb_phase_rx);
        let coarse = self.est_freq_offset(&bb, !self.sync);
        if !self.sync {
            self.foff = coarse;
        }
        let fc = Self::freq_shift(&bb, -self.foff, &mut self.foff_phase);
        let filt = self.filter(&fc);
        let (syms, timing) = self.est_timing(&filt, nin);
        self.nin = M;
        if timing > (M / P) as f64 {
            self.nin += M / P;
        }
        if timing < -((M / P) as f64) {
            self.nin -= M / P;
        }
        // qpsk_to_bits
        let mut pd = [C::default(); NC + 1];
        let mut bits = [0u8; BITS];
        for c in 0..NC {
            let norm = 1.0 / (self.prev_rx[c].abs() + 1e-6);
            pd[c] = syms[c] * (self.prev_rx[c].conj() * norm) * PI_ON_4;
            let d = pd[c];
            let (msb, lsb) = match (d.re >= 0.0, d.im >= 0.0) {
                (true, true) => (0, 0),
                (false, true) => (0, 1),
                (false, false) => (1, 1),
                (true, false) => (1, 0),
            };
            bits[2 * c] = msb;
            bits[2 * c + 1] = lsb;
        }
        let norm = 1.0 / (self.prev_rx[NC].abs() + 1e-6);
        pd[NC] = syms[NC] * (self.prev_rx[NC].conj() * norm);
        let sync_bit = pd[NC].re < 0.0;
        let ferr = if sync_bit { pd[NC].im * norm } else { -pd[NC].im * norm };
        pd[NC] *= PI_ON_4;
        self.prev_rx = syms;
        // snr_update (kept for parity with the source; the API's squelch is off by default)
        for c in 0..NC + 1 {
            self.sig_est[c] = SNR_COEFF * self.sig_est[c] + (1.0 - SNR_COEFF) * pd[c].abs();
            let refl = C::new(pd[c].re.abs(), pd[c].im.abs());
            let n = (PI_ON_4 * self.sig_est[c] - refl).abs();
            self.noise_est[c] = SNR_COEFF * self.noise_est[c] + (1.0 - SNR_COEFF) * n;
        }
        // freq_state
        self.sync_mem.copy_within(1.., 0);
        self.sync_mem[NSYNC_MEM - 1] = 1 - 2 * sync_bit as i32;
        let corr: i32 = self.sync_mem.iter().zip(SYNC_UW).map(|(a, b)| a * b).sum();
        let uw = corr.abs() == NSYNC_MEM as i32;
        let reliable = corr == NSYNC_MEM as i32;
        self.fest_state = match self.fest_state {
            0 if uw => {
                self.timer = 0;
                1
            }
            1 if uw => {
                self.timer += 1;
                if self.timer == 25 {
                    2
                } else {
                    1
                }
            }
            1 => 0,
            2 if !uw => {
                self.timer = 0;
                3
            }
            3 if uw => 2,
            3 => {
                self.timer += 1;
                if self.timer >= 50 {
                    0
                } else {
                    3
                }
            }
            s => s,
        };
        self.sync = self.fest_state != 0;
        self.foff -= TRACK_COEFF * ferr;
        if !self.foff.is_finite() {
            self.foff = 0.0;
        }
        (bits, reliable)
    }
}

/// golay23_encode: the 12 data bits in bits 22..11, parity below.
#[cfg(test)]
pub fn golay23_encode(d: u32) -> u32 {
    let c = (d & 0xfff) << 11;
    c | crate::nodes::horus::golay_syndrome(c)
}

/// FreeDV 1600 receive: pairs of modem frames → 52 Codec 2 1300 bits, plus the text bit.
pub struct Rx1600 {
    pub modem: Fdmdv,
    even: bool,
    first: [u8; BITS],
}

impl Default for Rx1600 {
    fn default() -> Self {
        Rx1600 { modem: Fdmdv::new(), even: false, first: [0; BITS] }
    }
}

impl Rx1600 {
    pub fn nin(&self) -> usize {
        self.modem.nin
    }

    /// freedv_comprx_fdmdv_1600: one modem frame in; a codec frame (52 bits, spare bit rebuilt) and the text bit out
    /// every second frame while in sync.
    pub fn step(&mut self, x: &[C]) -> Option<(Vec<u8>, u8)> {
        let (bits, reliable) = self.modem.demod(x);
        if reliable {
            self.even = true;
        }
        if !self.modem.sync {
            return None;
        }
        let mut out = None;
        if !self.even {
            self.first = bits;
        } else {
            let f: Vec<u8> = self.first.iter().chain(bits.iter()).copied().collect();
            let mut cw = 0u32;
            for &b in f[..8].iter().chain(&f[11..15]).chain(&f[52..63]) {
                cw = (cw << 1) | (b & 1) as u32;
            }
            let cw = golay_decode(cw);
            let mut p = f[..52].to_vec();
            for i in 0..8 {
                p[i] = ((cw >> (22 - i)) & 1) as u8;
            }
            for (i, j) in (8..12).zip(11..15) {
                p[j] = ((cw >> (22 - i)) & 1) as u8;
            }
            let txt = p[2];
            super::speech::rebuild_spare_bit_1300(&mut p);
            out = Some((p, txt));
        }
        self.even = !self.even;
        out
    }
}

/// A FreeDV 1600 transmitter for tests: fdmdv_mod over freedv_comptx_fdmdv_1600's framing.
#[cfg(test)]
pub struct Tx1600 {
    freq: [C; NC + 1],
    phase_tx: [C; NC + 1],
    prev: [C; NC + 1],
    mem: Vec<[C; 6]>,
    pilot_bit: bool,
    fbb: C,
}

#[cfg(test)]
impl Default for Tx1600 {
    fn default() -> Self {
        let mut prev = [C::new(1.0, 0.0); NC + 1];
        prev[NC] = C::new(2.0, 0.0);
        Tx1600 {
            freq: carriers().0,
            phase_tx: std::array::from_fn(|c| C::expj(2.0 * PI * c as f64 / (NC + 1) as f64)),
            prev,
            mem: vec![[C::default(); 6]; NC + 1],
            pilot_bit: false,
            fbb: C::new(1.0, 0.0),
        }
    }
}

#[cfg(test)]
impl Tx1600 {
    fn modem_frame(&mut self, bits: &[u8]) -> Vec<C> {
        let j = C::new(0.0, 1.0);
        let mut sym = [C::default(); NC + 1];
        for c in 0..NC {
            sym[c] = match (bits[2 * c], bits[2 * c + 1]) {
                (0, 0) => self.prev[c],
                (0, 1) => j * self.prev[c],
                (1, 0) => C::new(0.0, -1.0) * self.prev[c],
                _ => self.prev[c] * -1.0,
            };
        }
        sym[NC] = if self.pilot_bit { self.prev[NC] * -1.0 } else { self.prev[NC] };
        self.pilot_bit = !self.pilot_bit;
        self.prev = sym;
        let mut out = vec![C::default(); M];
        let fbb_rect = C::expj(2.0 * PI * FCENTRE / FS);
        for c in 0..NC + 1 {
            self.mem[c][5] = sym[c] * (2f64.sqrt() / 2.0);
            for (i, o) in out.iter_mut().enumerate() {
                let mut acc = C::default();
                for (jj, k) in (0..6).zip((M - i - 1..).step_by(M)) {
                    acc += self.mem[c][jj] * (M as f64 * GT_ALPHA5_ROOT[k] as f64);
                }
                self.phase_tx[c] *= self.freq[c];
                *o += acc * self.phase_tx[c];
            }
            self.mem[c].copy_within(1.., 0);
            self.mem[c][5] = C::default();
            self.phase_tx[c] = self.phase_tx[c] * (1.0 / self.phase_tx[c].abs());
        }
        for o in out.iter_mut() {
            self.fbb *= fbb_rect;
            *o = *o * self.fbb * 2.0;
        }
        self.fbb = self.fbb * (1.0 / self.fbb.abs());
        out
    }

    /// One 40 ms frame from 52 codec bits.
    pub fn frame(&mut self, codec: &[u8]) -> Vec<C> {
        let mut d = 0u32;
        for &b in codec[..8].iter().chain(&codec[11..15]) {
            d = (d << 1) | b as u32;
        }
        let cw = golay23_encode(d);
        let mut f = codec[..52].to_vec();
        f.extend((0..11).map(|j| ((cw >> (10 - j)) & 1) as u8));
        f.push(0);
        let mut out = self.modem_frame(&f[..BITS]);
        out.extend(self.modem_frame(&f[BITS..]));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::codec2::ofdm::tests::channel;

    #[test]
    fn golay_corrects_three_errors() {
        for d in [0u32, 1, 0x5a5, 0xfff, 0x800] {
            let c = golay23_encode(d);
            for e in [0u32, 1 << 3, (1 << 22) | (1 << 7), (1 << 0) | (1 << 11) | (1 << 20)] {
                assert_eq!(golay_decode(c ^ e) >> 11, d);
            }
        }
    }

    /// Codec frames through the 1600 modem with noise, offset, drift and clock error come back (the spare bit is
    /// rebuilt from its neighbours, as codec2 does).
    #[test]
    fn freedv_1600_round_trip() {
        let mut rng = crate::dsp::Rng(9);
        let frames: Vec<Vec<u8>> = (0..60).map(|_| (0..52).map(|_| (rng.next() > 0.5) as u8).collect()).collect();
        let mut tx = Tx1600::default();
        let sig: Vec<C> = frames.iter().flat_map(|f| tx.frame(f)).collect();
        let x = channel(&sig, 27.0, 0.2, 100.0, 8.0, 5);
        let mut rx = Rx1600::default();
        let (mut at, mut got) = (0, vec![]);
        while at + rx.nin() <= x.len() {
            let n = rx.nin();
            let b: Vec<C> = x[at..at + n].iter().map(|&v| C::new(v as f64, 0.0)).collect();
            at += n;
            got.extend(rx.step(&b));
        }
        let key = |f: &[u8]| {
            let mut f = f.to_vec();
            crate::nodes::codec2::speech::rebuild_spare_bit_1300(&mut f);
            f
        };
        let want: Vec<Vec<u8>> = frames.iter().map(|f| key(f)).collect();
        let hits = got.iter().filter(|(p, _)| want.contains(p)).count();
        assert!(hits >= 45, "{hits} of {}", got.len());
    }
}
