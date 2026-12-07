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
use crate::dsp::{Fft, C};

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
    fft: Fft,
    up: Vec<C>,
    sfd_quarters: usize,
    sync_word: bool,
    pre_max: usize,
    /// None: both polarities are searched
    pub inv: Option<bool>,
    pub max_syms: usize,
    pub eom: Option<f32>,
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
        let up = (0..n).map(|t| C::cis(2.0 * std::f64::consts::PI * ((t * t) as f64 / (2.0 * n as f64) - t as f64 / 2.0))).collect();
        Css {
            framing,
            n,
            fft: Fft::new(n),
            up,
            sfd_quarters: if lora { 9 } else { 8 },
            sync_word: lora,
            pre_max: preamble + 4,
            inv: Some(false),
            max_syms: 255,
            eom: Some(6.0),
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

    /// Power spectrum of the chirp at `at` (absolute sample), conjugated if `inv`, shifted by `f` bins, de-chirped:
    /// `down` de-chirps a down-chirp.
    fn spectrum(&mut self, at: i64, f: f64, inv: bool, down: bool) -> Vec<f32> {
        let i0 = (at - self.base) as usize;
        let rot = C::cis(-2.0 * std::f64::consts::PI * f / self.n as f64);
        let mut r = C::new(1.0, 0.0);
        for t in 0..self.n {
            let z = self.x[i0 + t];
            let z = if inv { z.conj() } else { z };
            let c = if down { self.up[t] } else { self.up[t].conj() };
            self.buf[t] = z * r * c;
            r = r * rot;
        }
        let mut b = std::mem::take(&mut self.buf);
        self.fft.run(&mut b);
        let p = b.iter().map(|z| z.norm()).collect();
        self.buf = b;
        p
    }

    /// The peak: (bin with a parabolic fraction, its power, the mean power).
    fn peak(&self, p: &[f32]) -> (f64, f32, f32) {
        let n = self.n;
        let (k, &pk) = p.iter().enumerate().fold((0, &0.0), |a, b| if b.1 > a.1 { b } else { a });
        let mean = p.iter().sum::<f32>() / n as f32;
        let (a, b, c) = (p[(k + n - 1) % n].sqrt(), pk.sqrt(), p[(k + 1) % n].sqrt());
        let d = a - 2.0 * b + c;
        let frac = if d.abs() > 1e-12 { (0.5 * (a - c) / d).clamp(-0.5, 0.5) } else { 0.0 };
        (k as f64 + frac as f64, pk, mean)
    }

    fn have(&self, at: i64, len: usize) -> bool {
        at >= self.base && (at - self.base) as usize + len <= self.x.len()
    }

    pub fn push(&mut self, y: &[C]) {
        self.x.extend_from_slice(y);
        let n = self.n as i64;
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
                        // u = f - τ, d = f + τ (bins); f within ±N/4
                        let mut f = wrap((u + d) / 2.0, nf);
                        if f.abs() > nf / 4.0 {
                            f -= f.signum() * nf / 2.0;
                        }
                        let tau = (d - f).rem_euclid(nf);
                        let a = ed.sqrt() / (ed.sqrt() + eu.sqrt());
                        let s_est = self.pos as f64 + nf * (1.0 - a as f64);
                        let m = ((s_est - self.pos as f64 - tau) / nf).round();
                        let ti = tau.floor();
                        let s = self.pos + ti as i64 + m as i64 * n;
                        let f = f - (tau - ti);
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
                    let p = self.spectrum(at, f, inv, false);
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
                        let (a, b, cc) = (p[(kb + self.n - 1) % self.n].sqrt(), pb.sqrt(), p[(kb + 1) % self.n].sqrt());
                        let dd = a - 2.0 * b + cc;
                        let frac = if dd.abs() > 1e-12 { (0.5 * (a - cc) / dd).clamp(-0.5, 0.5) } else { 0.0 };
                        let delta = wrap(kb as f64 + frac as f64 - c as f64, nf).clamp(-(w as f64).max(1.0) / 2.0, (w as f64).max(1.0) / 2.0);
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
    let n = 1usize << sf;
    let sps = rate / bw;
    // instantaneous frequency (in units of bw) of each chip, then integrated at the output rate
    // per chip: (position in the ramp, direction); frequency at chip position p is dir·((p mod n)/n − ½) bandwidths
    let mut chips: Vec<(f64, f64)> = vec![];
    let chirp = |k: usize, dir: f64, len: usize, chips: &mut Vec<(f64, f64)>| {
        for t in 0..len {
            chips.push(((t + k) as f64, dir));
        }
    };
    for _ in 0..pre {
        chirp(0, 1.0, n, &mut chips);
    }
    if let Some(s) = sync {
        chirp((s >> 4) as usize * 8, 1.0, n, &mut chips);
        chirp((s & 15) as usize * 8, 1.0, n, &mut chips);
    }
    chirp(0, -1.0, sfd_quarters * n / 4, &mut chips);
    for &s in syms {
        chirp(s as usize, 1.0, n, &mut chips);
    }
    let lead_n = (lead * rate) as usize;
    let total = lead_n + (chips.len() as f64 * sps) as usize + (4.0 * n as f64 * sps) as usize;
    let (mut ph, mut out, mut rng) = (0.0f64, Vec::with_capacity(2 * total), crate::dsp::Rng(99));
    for i in 0..total {
        let t = i as f64 / rate;
        // the frequency at the middle of the sample integrates the linear ramp exactly
        let c = (i as f64 - lead_n as f64 + 0.5) / sps;
        let on = c >= 0.0 && (c as usize) < chips.len();
        let fr = if on {
            let (p, dir) = chips[c as usize];
            // inverted IQ flips the ramps, not the carrier offset
            dir * ((p + c.fract()).rem_euclid(n as f64) / n as f64 - 0.5) * bw * if inv { -1.0 } else { 1.0 }
        } else {
            0.0
        };
        ph += 2.0 * std::f64::consts::PI * (fr + cfo + drift * t) / rate;
        let (re, im) = if on { (ph.cos() as f32, ph.sin() as f32) } else { (0.0, 0.0) };
        out.push(re + noise * rng.gauss());
        out.push(im + noise * rng.gauss());
    }
    out
}
