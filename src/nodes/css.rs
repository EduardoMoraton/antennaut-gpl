//! The chirp (CSS) receiver dec.chirpchat and dec.elrs share, after SDRangel's ChirpChat demodulator
//! (https://github.com/f4exb/sdrangel, plugins/channelrx/demodchirpchat/chirpchatdemodsink.cpp, Copyright (C) 2019-2020
//! Edouard Griffiths, F4EXB), GNU General Public License v3 or any later version.
//!
//! As there: the channel resampled to one sample per chip, the preamble found as consecutive de-chirped FFT peaks in the
//! same bin, the SFD (down-chirps; 2.25 of them for LoRa, 2 otherwise) as the point where the down-chirp peak takes over,
//! LoRa's two sync-word chirps read as nibbles (bin / 8), payload symbols as the FFT bin of each de-chirped chirp with
//! DE ("distance enhancement") bins collated per symbol, and the end of a message by its power dropping (SDRangel's EOM
//! squelch, 6 by default). Changed here: the carrier offset and the timing are solved from the preamble and SFD bins
//! together (SDRangel takes the preamble bin as all timing) and the offset is tracked through the payload, so long
//! messages survive drift.
use crate::dsp::{fft, C};

/// What the payload's coding tells the receiver: how many bins make one symbol value (and from which bin offset) at
/// symbol `i`, and how many symbols the message has once the first ones are known.
pub trait Framing {
    fn geom(&self, i: usize) -> (usize, usize);
    fn total(&self, syms: &[u16]) -> Option<usize>;
}

/// A received message.
#[derive(Debug, Clone)]
pub struct Packet {
    pub syms: Vec<u16>,
    /// LoRa's sync word (two nibbles from the sync chirps)
    pub sync: Option<u8>,
    /// carrier offset, in bins
    pub cfo: f64,
    pub snr: f32,
    /// conjugated (inverted ramps / inverted IQ)
    pub inv: bool,
}

enum State {
    Detect,
    Sfd { u: f64, inv: bool, count: usize },
    Payload { at: i64, f: f64, inv: bool, sync: Option<u8>, syms: Vec<u16>, pmax: f32, snr: f64 },
}

pub struct Css<F: Framing> {
    pub framing: F,
    n: usize,
    up: Vec<C>,
    sfd_quarters: usize,
    sync_word: bool,
    pre_max: usize,
    /// None: both polarities are searched
    pub inv: Option<bool>,
    pub max_syms: usize,
    pub eom: Option<f32>,
    /// samples per chip of the input (set before the first push): windows then start on a 1/os-chip grid, which keeps
    /// a fractional timing error from splitting a symbol's peak at its wrap
    pub os: usize,
    x: Vec<C>,
    base: i64,
    pos: i64,
    st: State,
    hist: [Vec<(f64, bool)>; 2],
    buf: Vec<C>,
    pub out: Vec<Packet>,
}

/// x mod n into [-n/2, n/2)
fn wrap(x: f64, n: f64) -> f64 {
    (x + n / 2.0).rem_euclid(n) - n / 2.0
}

impl<F: Framing> Css<F> {
    /// `sf`: spread factor; `lora`: LoRa's sync word chirps and 2.25-chirp SFD; `preamble`: chirps in the preamble.
    pub fn new(sf: u32, lora: bool, preamble: usize, framing: F) -> Self {
        let n = 1usize << sf.clamp(5, 12);
        let up = (0..n).map(|t| C::expj(2.0 * std::f64::consts::PI * ((t * t) as f64 / (2.0 * n as f64) - t as f64 / 2.0))).collect();
        Css {
            framing,
            n,
            up,
            sfd_quarters: if lora { 9 } else { 8 },
            sync_word: lora,
            pre_max: preamble + 4,
            inv: Some(false),
            max_syms: 255,
            eom: Some(6.0),
            os: 1,
            x: vec![],
            base: 0,
            pos: 0,
            st: State::Detect,
            hist: [vec![], vec![]],
            buf: vec![C::default(); n],
            out: vec![],
        }
    }

    pub fn n(&self) -> usize {
        self.n
    }

    /// Spectrum of the chirp at `at` (absolute sample), conjugated if `inv`, shifted by `f` bins, de-chirped: `down`
    /// de-chirps a down-chirp.
    fn spectrum(&mut self, at: i64, f: f64, inv: bool, down: bool) -> Vec<C> {
        let i0 = (at - self.base) as usize;
        let os = self.os;
        let rot = C::expj(-2.0 * std::f64::consts::PI * f / self.n as f64);
        let mut r = C::new(1.0, 0.0);
        for t in 0..self.n {
            let z = self.x[i0 + t * os];
            let z = if inv { z.conj() } else { z };
            let c = if down { self.up[t] } else { self.up[t].conj() };
            self.buf[t] = z * r * c;
            r = r * rot;
        }
        let mut b = self.buf.clone();
        fft(&mut b);
        b
    }

    /// Bin `k` plus the tone's fraction of a bin (Jacobsen's estimator on the complex bins, unbiased for a
    /// rectangular window: the fraction is what the offset and timing estimates hang on).
    fn fine(&self, x: &[C], k: usize) -> f64 {
        let n = self.n;
        let (a, b, c) = (x[(k + n - 1) % n], x[k], x[(k + 1) % n]);
        let (num, den) = (a - c, b.scale(2.0) - a - c);
        let frac = if den.norm() > 1e-20 { (num * den.conj()).re / den.norm() } else { 0.0 };
        k as f64 + frac.clamp(-0.5, 0.5)
    }

    /// The peak: (bin with its fraction, its power, the mean power).
    fn peak(&self, x: &[C]) -> (f64, f32, f32) {
        let (k, pk) = x.iter().enumerate().fold((0, 0.0), |a, (i, z)| if z.norm() > a.1 { (i, z.norm()) } else { a });
        let mean = x.iter().map(|z| z.norm()).sum::<f64>() / self.n as f64;
        (self.fine(x, k), pk as f32, mean as f32)
    }

    /// `chips` chips from `at` are in
    fn have(&self, at: i64, chips: usize) -> bool {
        at >= self.base && (at - self.base) as usize + chips * self.os <= self.x.len()
    }

    pub fn push(&mut self, y: &[C]) {
        self.x.extend_from_slice(y);
        // n: a chirp in samples; nf: in chips (bins)
        let os = self.os.max(1) as i64;
        let n = self.n as i64 * os;
        let nf = self.n as f64;
        loop {
            match std::mem::replace(&mut self.st, State::Detect) {
                State::Detect => {
                    if !self.have(self.pos, self.n) {
                        break;
                    }
                    let pols: &[bool] = match self.inv {
                        Some(false) => &[false],
                        Some(true) => &[true],
                        None => &[false, true],
                    };
                    let mut found = None;
                    for &inv in pols {
                        let p = self.spectrum(self.pos, 0.0, inv, false);
                        let (k, pk, mean) = self.peak(&p);
                        let h = &mut self.hist[inv as usize];
                        h.push((k, pk > 6.0 * mean));
                        if h.len() > 4 {
                            h.remove(0);
                        }
                        if h.len() == 4 && h.iter().all(|v| v.1 && wrap(v.0 - h[0].0, nf).abs() <= 1.0) {
                            let u = h[0].0 + h.iter().map(|v| wrap(v.0 - h[0].0, nf)).sum::<f64>() / 4.0;
                            found = Some((u, inv));
                        }
                    }
                    self.pos += n;
                    if let Some((u, inv)) = found {
                        self.hist = [vec![], vec![]];
                        self.st = State::Sfd { u, inv, count: 0 };
                    }
                }
                State::Sfd { u, inv, count } => {
                    if !self.have(self.pos, self.n) {
                        self.st = State::Sfd { u, inv, count };
                        break;
                    }
                    let pu = self.spectrum(self.pos, 0.0, inv, false);
                    let pd = self.spectrum(self.pos, 0.0, inv, true);
                    let ((_, eu, _), (d, ed, _)) = (self.peak(&pu), self.peak(&pd));
                    if ed > 2.0 * eu {
                        // the share of this window the SFD fills; a partial window biases the down-chirp's peak, so the
                        // bin comes from the next window (wholly inside the SFD) unless this one is nearly full
                        let a = ed.sqrt() / (ed.sqrt() + eu.sqrt());
                        let d = if a < 0.9 {
                            if !self.have(self.pos + n, self.n) {
                                self.st = State::Sfd { u, inv, count };
                                break;
                            }
                            let pd = self.spectrum(self.pos + n, 0.0, inv, true);
                            self.peak(&pd).0
                        } else {
                            d
                        };
                        // u = f - τ, d = f + τ (bins); f within ±N/4
                        let mut f = wrap((u + d) / 2.0, nf);
                        if f.abs() > nf / 4.0 {
                            f -= f.signum() * nf / 2.0;
                        }
                        let tau = (d - f).rem_euclid(nf);
                        let s_est = self.pos as f64 + n as f64 * (1.0 - a as f64);
                        let ti = (tau * os as f64).round();
                        let m = ((s_est - self.pos as f64 - ti) / n as f64).round();
                        let s = self.pos + ti as i64 + m as i64 * n;
                        let f = f - (tau - ti / os as f64);
                        let sync = if self.sync_word && self.have(s - 2 * n, 2 * self.n) {
                            let p1 = self.spectrum(s - 2 * n, f, inv, false);
                            let p2 = self.spectrum(s - n, f, inv, false);
                            let (b1, b2) = (self.peak(&p1).0, self.peak(&p2).0);
                            let nib = |b: f64| ((b.rem_euclid(nf) / 8.0).round() as i64).rem_euclid(16) as u8;
                            Some(nib(b1) << 4 | nib(b2))
                        } else {
                            None
                        };
                        let at = s + (self.sfd_quarters as i64 * n) / 4;
                        self.pos += n;
                        self.st = State::Payload { at, f, inv, sync, syms: vec![], pmax: 0.0, snr: 0.0 };
                    } else if count + 1 > self.pre_max {
                        self.pos += n;
                    } else {
                        self.pos += n;
                        self.st = State::Sfd { u, inv, count: count + 1 };
                    }
                }
                State::Payload { at, mut f, inv, sync, mut syms, mut pmax, mut snr } => {
                    if !self.have(at, self.n) {
                        self.st = State::Payload { at, f, inv, sync, syms, pmax, snr };
                        break;
                    }
                    let x = self.spectrum(at, f, inv, false);
                    let p: Vec<f32> = x.iter().map(|z| z.norm() as f32).collect();
                    let (w, off) = self.framing.geom(syms.len());
                    let w = w.clamp(1, self.n);
                    let nb = self.n / w;
                    let (mut v, mut e) = (0, -1.0f32);
                    for s in 0..nb {
                        let c = s * w + off + self.n - w / 2;
                        let es: f32 = (0..w).map(|j| p[(c + j) % self.n]).sum();
                        if es > e {
                            (v, e) = (s, es);
                        }
                    }
                    let total: f32 = p.iter().sum();
                    let done_eom = !syms.is_empty() && self.eom.is_some_and(|k| e * k < pmax);
                    if !done_eom {
                        pmax = pmax.max(e);
                        snr += 10.0 * ((e / w as f32) / ((total - e).max(1e-20) / (self.n - w).max(1) as f32)).max(1e-3).log10() as f64;
                        // drift: the peak's distance from the symbol's centre bin pulls the offset
                        let c = v * w + off;
                        let half = w / 2;
                        let (mut kb, mut pb) = (c % self.n, -1.0);
                        for j in 0..=2 * half {
                            let k = (c + self.n + j - half) % self.n;
                            if p[k] > pb {
                                (kb, pb) = (k, p[k]);
                            }
                        }
                        let delta = wrap(self.fine(&x, kb) - c as f64, nf).clamp(-(w as f64).max(1.0) / 2.0, (w as f64).max(1.0) / 2.0);
                        f += 0.2 * delta;
                        syms.push(v as u16);
                    }
                    let want = self.framing.total(&syms).unwrap_or(self.max_syms).min(self.max_syms);
                    if done_eom || syms.len() >= want {
                        let k = syms.len().max(1) as f64;
                        self.out.push(Packet { syms, sync, cfo: f, snr: (snr / k) as f32, inv });
                        self.pos = at + if done_eom { 0 } else { n };
                    } else {
                        self.st = State::Payload { at: at + n, f, inv, sync, syms, pmax, snr };
                    }
                }
            }
        }
        // keep what the next windows (and a look back over a preamble) may still need
        let oldest = match &self.st {
            State::Payload { at, .. } => *at,
            _ => self.pos,
        } - (self.pre_max as i64 + 4) * n;
        let drop = oldest - self.base;
        if drop > 1 << 16 {
            self.x.drain(..drop as usize);
            self.base += drop;
        }
    }
}

/// Test transmitter: chirp symbols → complex baseband at `rate` (≥ the bandwidth `bw`), with a carrier offset `cfo` Hz
/// drifting by `drift` Hz/s, a timing offset (leading silence) and noise. `pre` preamble chirps, LoRa's sync word
/// `sync` (two nibble chirps), `sfd_quarters` quarter down-chirps, then the symbols (bin values).
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub fn chirp_iq(sf: u32, bw: f64, rate: f64, pre: usize, sync: Option<u8>, sfd_quarters: usize, syms: &[u16], cfo: f64, drift: f64, lead: f64, noise: f32, inv: bool) -> Vec<f32> {
    use std::f64::consts::PI;
    let n = 1usize << sf;
    let nf = n as f64;
    let sps = rate / bw;
    // segments (start chip, length, ramp start k, direction); a ramp's phase in cycles is G((x + k) mod n) − G(k), exact
    // across its wrap, so sample instants need not fall on chip boundaries
    let g = |y: f64| y * y / (2.0 * nf) - y / 2.0;
    let mut segs: Vec<(f64, f64, f64, f64)> = vec![];
    let mut at = 0.0;
    let mut chirp = |k: usize, dir: f64, len: usize| {
        segs.push((at, len as f64, k as f64, dir));
        at += len as f64;
    };
    for _ in 0..pre {
        chirp(0, 1.0, n);
    }
    if let Some(s) = sync {
        chirp((s >> 4) as usize * 8, 1.0, n);
        chirp((s & 15) as usize * 8, 1.0, n);
    }
    chirp(0, -1.0, sfd_quarters * n / 4);
    for &s in syms {
        chirp(s as usize, 1.0, n);
    }
    let end = at;
    let lead_n = (lead * rate) as usize;
    let total = lead_n + (end * sps) as usize + (4.0 * nf * sps) as usize;
    let (mut out, mut rng) = (Vec::with_capacity(2 * total), crate::dsp::Rng(99));
    let (mut si, mut base) = (0usize, 0.0f64);
    // inverted IQ flips the ramps, not the carrier offset
    let sign = if inv { -1.0 } else { 1.0 };
    for i in 0..total {
        let t = i as f64 / rate;
        let c = (i as f64 - lead_n as f64) / sps;
        let on = c >= 0.0 && c < end;
        let (re, im) = if on {
            while c >= segs[si].0 + segs[si].1 {
                let (_, len, k, dir) = segs[si];
                base += dir * (g((len + k) % nf) - g(k));
                si += 1;
            }
            let (s0, _, k, dir) = segs[si];
            let cyc = base + dir * (g((c - s0 + k) % nf) - g(k));
            let ph = 2.0 * PI * (sign * cyc + cfo * t + drift * t * t / 2.0);
            (ph.cos() as f32, ph.sin() as f32)
        } else {
            (0.0, 0.0)
        };
        out.push(re + noise * rng.gauss());
        out.push(im + noise * rng.gauss());
    }
    out
}
