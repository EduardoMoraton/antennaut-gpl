//! dec.throb: Throb and ThrobX (G3PPT's tone-pair modes) at 1, 2 and 4 baud.
//!
//! Ported from fldigi (https://github.com/w1hkj/fldigi): src/throb/throb.cxx, src/include/throb.h. Copyright (C)
//! 2006-2010 Dave Freese, W1HKJ; ThrobX additions by Joe Veldhuis, KD8ATU; adapted from gMFSK, Copyright (C)
//! 2001-2003 Tomi Manninen, OH2BNS. This program is free software: you can redistribute it and/or modify it under the
//! terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the
//! License, or (at your option) any later version.
//!
//! As fldigi's receiver: audio at 8 kHz mixed down by the carrier, low-passed and decimated by 32, each symbol
//! correlated with the pulse-shaped tones, the two strongest (one, for Throb, when it is twice the next) looked up in the
//! pair table, the symbol clock from the peak of the filtered envelope and the AFC from the phase step of the strongest
//! tone. Changes: a two-stage FIR low-pass in place of the Hilbert filter and fftfilt; and since there is no click on
//! a waterfall here, the carrier is found by matching the tone comb (and empty guards beside it) against the averaged
//! spectrum between 300 and 3000 Hz, whenever no signal is held or when a much better fit turns up (a carrier whole
//! tone spacings off still gives strong tones). fldigi prints a shifted Throb '-' as '='; so does this.
use super::afsk::Resampler;
use crate::dsp::{fft, lowpass, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::f64::consts::PI;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Throb::default()) };

const MANIFEST: &str = r#"{"kind": "dec.throb", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "Throb / ThrobX",
  "help": "Throb and ThrobX text (tone pairs) from USB audio; finds the signal between 300 and 3000 Hz", "icon": "audio-lines", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "text"}],
  "params": [{"id": "mode", "type": "enum", "name": "Speed", "unit": "Bd", "default": "2", "options": [{"id": "1", "name": "1"}, {"id": "2", "name": "2"}, {"id": "4", "name": "4"}]},
    {"id": "x", "type": "bool", "name": "ThrobX", "default": false}],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["throb", "throbx", "g3ppt"]}"#;

const FS: f64 = 8000.0;
const DOWN: usize = 32;
/// Mean tone-pair over other-tones magnitude (fldigi's metric) above which characters print and the AFC runs.
const SQUELCH: f64 = 3.0;

const NAR: [f64; 9] = [-32.0, -24.0, -16.0, -8.0, 0.0, 8.0, 16.0, 24.0, 32.0];
const WID: [f64; 9] = [-64.0, -48.0, -32.0, -16.0, 0.0, 16.0, 32.0, 48.0, 64.0];
const XNAR: [f64; 11] = [-39.0625, -31.25, -23.4375, -15.625, -7.8125, 0.0, 7.8125, 15.625, 23.4375, 31.25, 39.0625];
const XWID: [f64; 11] = [-78.125, -62.5, -46.875, -31.25, -15.625, 0.0, 15.625, 31.25, 46.875, 62.5, 78.125];

#[rustfmt::skip]
pub const PAIRS: [(u8, u8); 45] = [
    (5, 5), (4, 5), (1, 2), (1, 3), (1, 4), (4, 6), (1, 5), (1, 6), (1, 7), (3, 7), (1, 8), (2, 3), (2, 4), (2, 8), (2, 5),
    (5, 6), (2, 6), (2, 9), (3, 4), (3, 5), (1, 9), (3, 6), (8, 9), (3, 8), (3, 3), (2, 2), (1, 1), (3, 9), (4, 7), (4, 8),
    (4, 9), (5, 7), (5, 8), (5, 9), (6, 7), (6, 8), (6, 9), (7, 8), (7, 9), (8, 8), (7, 7), (6, 6), (4, 4), (9, 9), (2, 7),
];
/// ThrobCharSet ('\0': idle and shift).
pub const CHARS: &[u8; 45] = b"\0ABCD\0FGHIJKLMNOPQRSTUVWXYZ1234567890,.'/)(E ";
#[rustfmt::skip]
pub const XPAIRS: [(u8, u8); 55] = [
    (6, 11), (1, 6), (2, 6), (2, 5), (2, 7), (2, 8), (5, 6), (2, 9), (2, 10), (4, 8), (4, 6), (2, 11), (3, 4), (3, 5),
    (3, 6), (6, 9), (6, 10), (3, 7), (3, 8), (3, 9), (6, 8), (6, 7), (3, 10), (3, 11), (4, 5), (4, 7), (4, 9), (4, 10),
    (1, 2), (1, 3), (1, 4), (1, 5), (1, 7), (1, 8), (1, 9), (1, 10), (2, 3), (2, 4), (4, 11), (5, 7), (5, 8), (5, 9),
    (5, 10), (5, 11), (7, 8), (7, 9), (7, 10), (7, 11), (8, 9), (8, 10), (8, 11), (9, 10), (9, 11), (10, 11), (1, 11),
];
/// ThrobXCharSet (idle and space first, they alternate on the air).
pub const XCHARS: &[u8; 55] = b"\0 ABCDEFGHIJKLMNOPQRSTUVWXYZ1234567890,.'/)(#\"+-;:?!@=\n";

/// The mode's symbol length (samples at 8 kHz), pulse (true: semi), tone offsets and low-pass width.
pub fn mode(baud: u32, x: bool) -> (usize, bool, &'static [f64], f64) {
    match (baud, x) {
        (1, false) => (8192, true, &NAR, 36.0),
        (2, false) => (4096, true, &NAR, 36.0),
        (1, true) => (8192, true, &XNAR, 47.0),
        (2, true) => (4096, true, &XNAR, 47.0),
        (_, false) => (2048, false, &WID, 72.0),
        (_, true) => (2048, false, &XWID, 94.0),
    }
}

/// mk_semi_pulse / mk_full_pulse.
pub fn pulse(len: usize, semi: bool) -> Vec<f64> {
    (0..len)
        .map(|i| {
            if !semi {
                return 0.5 * (1.0 - (2.0 * PI * i as f64 / len as f64).cos());
            }
            let e = len as f64 / 5.0;
            if i < len / 5 {
                0.5 * (1.0 - (PI * i as f64 / e).cos())
            } else if i < len * 4 / 5 {
                1.0
            } else {
                0.5 * (1.0 + (PI * (i - len * 4 / 5) as f64 / e).cos())
            }
        })
        .collect()
}

/// A complex FIR low-pass that keeps one output in `dec`.
struct Decim {
    taps: Vec<f32>,
    hist: Vec<C>,
    at: usize,
    dec: usize,
    n: usize,
}

impl Decim {
    fn new(fc: f64, len: usize, dec: usize) -> Self {
        Decim { taps: lowpass(fc, len), hist: vec![C::default(); len], at: 0, dec, n: 0 }
    }
    fn push(&mut self, z: C) -> Option<C> {
        self.hist[self.at] = z;
        self.at = (self.at + 1) % self.hist.len();
        self.n += 1;
        if self.n < self.dec {
            return None;
        }
        self.n = 0;
        let l = self.hist.len();
        Some(self.taps.iter().enumerate().fold(C::default(), |s, (k, &t)| s + self.hist[(self.at + k) % l].scale(t as f64)))
    }
}

/// cmac: Σ a[i]·b[(ptr + i) mod len].
fn cmac(a: &[C], b: &[C], ptr: usize) -> C {
    let n = b.len();
    a.iter().enumerate().fold(C::default(), |s, (i, &v)| s + v * b[(ptr + i) % n])
}

const ACQ: usize = 4096;
const LO_HZ: f64 = 300.0;
const HI_HZ: f64 = 3000.0;

struct Rx {
    rs: Resampler,
    a: Vec<f32>,
    x: bool,
    freqs: &'static [f64],
    carrier: f64,
    phase: f64,
    st1: Decim,
    st2: Decim,
    n: usize,
    rxtone: Vec<Vec<C>>,
    sync_taps: Vec<f64>,
    sync_hist: Vec<f64>,
    symbol: Vec<C>,
    syncbuf: Vec<f64>,
    symptr: usize,
    rxcntr: f64,
    waitsync: bool,
    sn: Vec<f64>,
    metric: f64,
    shift: bool,
    lastchar: u8,
    /// Symbols since the metric was last above the squelch.
    quiet: u32,
    raw: Vec<f32>,
    spec: Vec<f64>,
    text: String,
}

impl Rx {
    fn new(rate: f64, baud: u32, x: bool) -> Self {
        let (symlen, semi, freqs, bw) = mode(baud, x);
        let txp = pulse(symlen, semi);
        let n = symlen / DOWN;
        // mk_rxtone: the pulse-shaped tone, down-sampled by 32
        let rxtone = freqs
            .iter()
            .map(|f| (0..n).map(|k| C::expj(-2.0 * PI * f * (k * DOWN) as f64 / FS).scale(txp[k * DOWN])).collect())
            .collect();
        Rx {
            rs: Resampler::new(rate, FS, 3500.0),
            a: vec![],
            x,
            freqs,
            carrier: 1500.0,
            phase: 0.0,
            st1: Decim::new(150.0 / FS, 127, 8),
            st2: Decim::new((bw + 15.0) / 1000.0, 127, 4),
            n,
            rxtone,
            sync_taps: pulse(n, semi),
            sync_hist: vec![0.0; n],
            symbol: vec![C::default(); n],
            syncbuf: vec![0.0; n],
            symptr: 0,
            rxcntr: n as f64,
            waitsync: true,
            sn: vec![],
            metric: 0.0,
            shift: false,
            lastchar: 0,
            quiet: u32::MAX,
            raw: vec![],
            spec: vec![0.0; ACQ / 2],
            text: String::new(),
        }
    }

    fn spacing(&self) -> f64 {
        self.freqs[1] - self.freqs[0]
    }

    /// Averages the spectrum and, with no signal held, tunes to where the tone comb fits best.
    fn acquire(&mut self) {
        let mut z: Vec<C> = self.raw[..ACQ].iter().enumerate().map(|(i, &v)| C::new(v as f64 * (1.0 - (2.0 * PI * i as f64 / ACQ as f64).cos()), 0.0)).collect();
        fft(&mut z);
        for (s, v) in self.spec.iter_mut().zip(&z) {
            *s = 0.8 * *s + 0.2 * v.norm();
        }
        let bin = FS / ACQ as f64;
        let at = |f: f64| {
            let p = (f / bin).max(0.0);
            let i = p.floor() as usize;
            let w = p - i as f64;
            self.spec.get(i).copied().unwrap_or(0.0) * (1.0 - w) + self.spec.get(i + 1).copied().unwrap_or(0.0) * w
        };
        let sp = self.spacing();
        let (lo, hi, mid) = (self.freqs[0], self.freqs[self.freqs.len() - 1], self.freqs.len() / 2);
        // the centre tone counts twice (the idle symbols sit on it) and the guards beside the outer tones count against
        let score = |c: f64| {
            let comb: f64 = self.freqs.iter().enumerate().map(|(k, f)| at(c + f) * if k == mid { 2.0 } else { 1.0 }).sum();
            comb / (self.freqs.len() + 1) as f64 - at(c + lo - sp) - at(c + hi + sp)
        };
        let mut best = (0.0, f64::MIN);
        let mut c = LO_HZ - lo;
        while c < HI_HZ - hi {
            let s = score(c);
            if s > best.1 {
                best = (c, s);
            }
            c += 0.25;
        }
        let mut band: Vec<f64> = self.spec[(LO_HZ / bin) as usize..(HI_HZ / bin) as usize].to_vec();
        band.sort_by(|a, b| a.total_cmp(b));
        let floor = band[band.len() / 2];
        let far = (best.0 - self.carrier).abs();
        // a carrier off by whole tone spacings still gives strong tones (and a high metric): a much better fit elsewhere
        // retunes even while a signal is held
        if best.1 > 4.0 * floor && ((self.quiet >= 4 && far > sp / 4.0) || (far > sp / 2.0 && best.1 > 1.5 * score(self.carrier))) {
            self.carrier = best.0;
        }
    }

    fn sync(&mut self, z: C) {
        self.sync_hist.rotate_left(1);
        *self.sync_hist.last_mut().unwrap() = z.abs();
        let f: f64 = self.sync_hist.iter().zip(&self.sync_taps).map(|(a, b)| a * b).sum();
        self.syncbuf[self.symptr] = f;
        if !self.waitsync || self.rxcntr > (self.n / 2) as f64 {
            return;
        }
        let n = self.n;
        let mut maxpos = 0;
        let mut maxval = 0.0;
        for i in 0..n {
            let v = self.syncbuf[(i + self.symptr + 1) % n];
            if v > maxval {
                (maxpos, maxval) = (i, v);
            }
        }
        // integer division, as fldigi
        self.rxcntr += ((maxpos as i64 - (n / 2) as i64) / (self.freqs.len() as i64 - 1)) as f64;
        self.waitsync = false;
    }

    fn rx(&mut self, z: C) {
        self.symbol[self.symptr] = z;
        if self.rxcntr > 0.0 {
            return;
        }
        let word: Vec<C> = self.rxtone.iter().map(|t| cmac(t, &self.symbol, self.symptr + 1)).collect();
        let (t1, t2, maxtone) = self.findtones(&word);
        self.decode(t1, t2);
        if self.metric >= SQUELCH {
            self.quiet = 0;
            let z1 = word[maxtone];
            let z2 = cmac(&self.rxtone[maxtone], &self.symbol, self.symptr + 2);
            let f = (z1.conj() * z2).arg() / (2.0 * DOWN as f64 * PI / FS) - self.freqs[maxtone];
            self.carrier = (self.carrier + f / (self.freqs.len() - 1) as f64).clamp(LO_HZ, HI_HZ);
        } else {
            self.quiet = self.quiet.saturating_add(1);
        }
        self.rxcntr = self.n as f64;
        self.waitsync = true;
    }

    fn findtones(&mut self, word: &[C]) -> (usize, usize, usize) {
        let mag: Vec<f64> = word.iter().map(|w| w.abs()).collect();
        let (mut t1, mut max1) = (0, 0.0);
        for (i, &m) in mag.iter().enumerate() {
            if m > max1 {
                (t1, max1) = (i, m);
            }
        }
        let (mut t2, mut max2) = (0, 0.0);
        for (i, &m) in mag.iter().enumerate() {
            if i != t1 && m > max2 {
                (t2, max2) = (i, m);
            }
        }
        let maxtone = t1;
        if !self.x && max1 > max2 * 2.0 {
            t2 = t1;
        }
        if t1 > t2 {
            std::mem::swap(&mut t1, &mut t2);
        }
        let k = mag.len() as f64;
        let (mut sig, mut noise) = (0.0, 0.0);
        for (i, &m) in mag.iter().enumerate() {
            if i == t1 || i == t2 {
                sig += m / 2.0;
            } else {
                noise += m / (k - 2.0);
            }
        }
        // snfilter: a moving average over 16 symbols
        self.sn.push(sig / (noise + 1e-6));
        if self.sn.len() > 16 {
            self.sn.remove(0);
        }
        self.metric = self.sn.iter().sum::<f64>() / 16.0;
        (t1, t2, maxtone)
    }

    fn show(&mut self, c: u8) {
        if self.metric > SQUELCH && c != 0 {
            self.text.push(c as char);
        }
    }

    fn decode(&mut self, t1: usize, t2: usize) {
        let (a, b) = (t1 as u8 + 1, t2 as u8 + 1);
        if !self.x {
            if self.shift {
                match (t1, t2) {
                    (0, 8) => self.show(b'?'),
                    (1, 7) => self.show(b'@'),
                    (2, 6) => self.show(b'='),
                    (4, 4) => self.show(b'\n'),
                    _ => {}
                }
                self.shift = false;
            } else if (t1, t2) == (3, 5) {
                self.shift = true;
            } else if let Some(i) = PAIRS.iter().position(|p| *p == (a, b)) {
                self.show(CHARS[i]);
            }
            return;
        }
        // ThrobX: no shift; idle and space alternate (flip_syms keeps them the first two entries), a space prints
        // once after a character
        if let Some(i) = XPAIRS.iter().position(|p| *p == (a, b)) {
            if i < 2 {
                if self.lastchar != 0 && self.lastchar != b' ' {
                    self.show(b' ');
                    self.lastchar = b' ';
                } else {
                    self.lastchar = 0;
                }
            } else {
                self.show(XCHARS[i]);
                self.lastchar = XCHARS[i];
            }
        }
    }

    fn run(&mut self, x: &[f32]) {
        self.a.clear();
        self.rs.run(x, &mut self.a);
        let a = std::mem::take(&mut self.a);
        for &v in &a {
            self.raw.push(v);
            if self.raw.len() >= ACQ {
                self.acquire();
                self.raw.clear();
            }
            let z = C::new(v as f64, 0.0) * C::expj(self.phase);
            self.phase = (self.phase - 2.0 * PI * self.carrier / FS).rem_euclid(2.0 * PI);
            let Some(z) = self.st1.push(z).and_then(|z| self.st2.push(z)) else { continue };
            self.rxcntr -= 1.0;
            self.sync(z);
            self.rx(z);
            self.symptr = (self.symptr + 1) % self.n;
        }
        self.a = a;
    }
}

pub struct Throb {
    baud: u32,
    x: bool,
    rx: Option<Rx>,
    out: Vec<(String, Value)>,
}

impl Default for Throb {
    fn default() -> Self {
        Throb { baud: 2, x: false, rx: None, out: vec![] }
    }
}

impl Node for Throb {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if !(meta.rate >= 4000.0) {
            return;
        }
        if self.rx.as_ref().is_none_or(|r| r.rs.rate != meta.rate) {
            self.rx = Some(Rx::new(meta.rate, self.baud, self.x));
        }
        let r = self.rx.as_mut().unwrap();
        r.run(x);
        if !r.text.is_empty() {
            let name = format!("{} {}", if self.x { "ThrobX" } else { "Throb" }, self.baud);
            let snr = (10.0 * r.metric.max(1e-3).log10() - 3.0).clamp(0.0, 100.0);
            let text = std::mem::take(&mut r.text);
            self.out.push(("out".into(), json!({ "text": text, "hz": r.carrier.round(), "mode": name, "final": true, "snr": snr.round() })));
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        match id {
            "mode" => self.baud = v.as_str().and_then(|s| s.parse().ok()).or(v.as_u64().map(|b| b as u32)).filter(|b| [1, 2, 4].contains(b)).unwrap_or(2),
            "x" => self.x = v.as_bool().unwrap_or(false),
            _ => return,
        }
        self.rx = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    /// fldigi's tx_process: 4 idle symbols, the text (Throb shifts for ? @ - and newline; ThrobX flips idle and space
    /// after each), an idle at the end. Carrier `f0` drifting `drift` Hz/s, white noise of RMS `noise`.
    fn modulate(text: &str, baud: u32, x: bool, f0: f64, drift: f64, noise: f32) -> Vec<f32> {
        let (symlen, semi, freqs, _) = mode(baud, x);
        let p = pulse(symlen, semi);
        let (mut idle, mut space) = if x { (0usize, 1usize) } else { (0, 44) };
        let mut syms = vec![];
        let flip = |idle: &mut usize, space: &mut usize| {
            if x {
                std::mem::swap(idle, space);
            }
        };
        for _ in 0..4 {
            syms.push(idle);
            flip(&mut idle, &mut space);
        }
        for c in text.bytes().map(|c| c.to_ascii_uppercase()) {
            if !x {
                if let Some(s) = match c {
                    b'?' => Some(20),
                    b'@' => Some(13),
                    b'-' => Some(9),
                    b'\n' => Some(0),
                    _ => None,
                } {
                    syms.extend([5, s]);
                    continue;
                }
            }
            let set: &[u8] = if x { XCHARS } else { CHARS };
            match set.iter().rposition(|&s| s == c).filter(|_| c != b' ' && c != 0) {
                Some(s) => syms.push(s),
                None => {
                    syms.push(space);
                    flip(&mut idle, &mut space);
                }
            }
        }
        syms.push(idle);
        let mut rng = Rng(3);
        let mut out = vec![0f32; 3000];
        for (k, &s) in syms.iter().enumerate() {
            let (a, b) = if x { XPAIRS[s] } else { PAIRS[s] };
            let f = f0 + drift * (k * symlen) as f64 / FS;
            let (w1, w2) = (2.0 * PI * (f + freqs[a as usize - 1]) / FS, 2.0 * PI * (f + freqs[b as usize - 1]) / FS);
            out.extend((0..symlen).map(|i| (p[i] * ((w1 * i as f64).sin() + (w2 * i as f64).sin()) / 2.0) as f32));
        }
        out.extend(vec![0f32; 8000]);
        out.iter().map(|v| 0.5 * v + noise * rng.gauss()).collect()
    }

    /// Upsampled the way a sound card at `rate` would give it (linear interpolation is enough for these tones).
    fn at_rate(x: &[f32], rate: f64) -> Vec<f32> {
        let n = (x.len() as f64 * rate / FS) as usize;
        (0..n)
            .map(|i| {
                let t = i as f64 * FS / rate;
                let k = t as usize;
                let w = (t - k as f64) as f32;
                x[k] * (1.0 - w) + x.get(k + 1).copied().unwrap_or(0.0) * w
            })
            .collect()
    }

    fn run(audio: &[f32], rate: f64, baud: u32, x: bool) -> (String, f64) {
        let mut n = Throb::default();
        n.param("mode", &json!(baud.to_string()));
        n.param("x", &json!(x));
        let (mut text, mut hz) = (String::new(), 0.0);
        for b in audio.chunks(4096) {
            n.push("in", b, Meta { rate, center: 0.0 });
            for (_, r) in n.take() {
                text.push_str(r["text"].as_str().unwrap());
                hz = r["hz"].as_f64().unwrap();
            }
        }
        (text, hz)
    }

    #[test]
    fn throb_text_with_offset_drift_and_noise() {
        let msg = "CQ CQ DE EA4XYZ EA4XYZ PSE K";
        for (baud, f0, drift) in [(4u32, 1234.0, 0.05), (2, 1617.5, -0.03), (1, 905.0, 0.02)] {
            let audio = modulate(&format!("{msg} {msg}"), baud, false, f0, drift, 0.15);
            let (text, hz) = run(&at_rate(&audio, 48000.0), 48000.0, baud, false);
            assert!(text.contains(msg), "Throb {baud}: {text:?}");
            assert!((hz - f0).abs() < 4.0, "Throb {baud}: {hz}");
        }
    }

    #[test]
    fn throb_shifted_characters() {
        let (text, _) = run(&modulate("QRL? @ HOME\nOK OK OK", 4, false, 1500.0, 0.0, 0.05), FS, 4, false);
        assert!(text.contains("QRL? @ HOME\nOK"), "{text:?}");
    }

    #[test]
    fn throbx_text() {
        let msg = "HELLO WORLD #1 + \"TEST\" = OK; 73!";
        for (baud, f0) in [(2u32, 1400.0), (4, 2050.0)] {
            let audio = modulate(&format!("{msg} {msg}"), baud, true, f0, 0.04, 0.12);
            let (text, _) = run(&at_rate(&audio, 12000.0), 12000.0, baud, true);
            assert!(text.contains(msg), "ThrobX {baud}: {text:?}");
        }
    }

    #[test]
    fn noise_prints_nothing() {
        let mut rng = Rng(11);
        let noise: Vec<f32> = (0..8000 * 60).map(|_| 0.3 * rng.gauss()).collect();
        for baud in [1, 2, 4] {
            let (text, _) = run(&noise, FS, baud, false);
            assert!(text.len() < 3, "{baud}: {text:?}");
        }
    }
}
