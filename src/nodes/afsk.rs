//! What the signalling decoders share, ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk):
//! dsp/afsk/AFSK1200Decoder.java, AFSKSampleBuffer.java and AFSKTimingErrorDetector.java (the 1200 baud 1200/1800 Hz
//! correlation demodulator), bits/MessageFramer.java and SyncPatternMatcher.java (sync search and message assembly).
//!
//! Copyright (C) 2014-2022 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//! under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of
//! the License, or (at your option) any later version.
//!
//! SDRTrunk is fed 8 kHz audio; here any rate is low-passed and resampled (linear interpolation) to what it expects.
use crate::dsp::lowpass;

/// Audio at any rate → `out_rate`, after a low-pass at `fc` Hz.
pub struct Resampler {
    taps: Vec<f32>,
    hist: Vec<f32>,
    at: usize,
    step: f64,
    t: f64,
    prev: f32,
    pub rate: f64,
}

impl Resampler {
    pub fn new(in_rate: f64, out_rate: f64, fc: f64) -> Self {
        let taps = lowpass((fc / in_rate).min(0.45), 63);
        Resampler { hist: vec![0.0; taps.len()], taps, at: 0, step: in_rate / out_rate, t: 1.0, prev: 0.0, rate: in_rate }
    }

    pub fn run(&mut self, x: &[f32], out: &mut Vec<f32>) {
        let l = self.taps.len();
        for &v in x {
            self.hist[self.at] = v;
            self.at = (self.at + 1) % l;
            let y: f32 = self.taps.iter().enumerate().map(|(k, t)| t * self.hist[(self.at + k) % l]).sum();
            // outputs fall at fractional positions t ∈ (0, 1] after the previous filtered sample
            while self.t <= 1.0 {
                out.push(self.prev + (y - self.prev) * self.t as f32);
                self.t += self.step;
            }
            self.t -= 1.0;
            self.prev = y;
        }
    }
}

const SPS: usize = 6; // 7200 Hz / 1200 baud
const CORR: usize = SPS + 2;
const AVG: usize = SPS + 1;
pub const AFSK_RATE: f64 = 7200.0;

struct Correlator {
    reference: Vec<f32>,
    window: [f32; CORR],
    avg: [f32; AVG],
    avg_at: usize,
    sum: f32,
}

impl Correlator {
    fn new(freq: f64) -> Self {
        let reference = (0..CORR).map(|n| (2.0 * std::f64::consts::PI * freq * n as f64 / AFSK_RATE).cos() as f32).collect();
        Correlator { reference, window: [0.0; CORR], avg: [0.0; AVG], avg_at: 0, sum: 0.0 }
    }
    /// |correlation| of the last CORR samples with the reference, averaged over AVG samples.
    fn next(&mut self, x: f32) -> f32 {
        self.window.copy_within(1.., 0);
        self.window[CORR - 1] = x;
        let c = self.window.iter().zip(&self.reference).map(|(a, b)| a * b).sum::<f32>().abs();
        self.sum += c - self.avg[self.avg_at];
        self.avg[self.avg_at] = c;
        self.avg_at = (self.avg_at + 1) % AVG;
        self.sum / AVG as f32
    }
}

/// SDRTrunk's AFSK1200Decoder: 7200 Hz audio → symbols, true = 1200 Hz (mark) unless `inverted`.
pub struct Afsk1200 {
    mark: Correlator,
    space: Correlator,
    delay: [bool; 4 * SPS],
    at: usize,
    sampling: f32,
    ted: [bool; SPS],
    inverted: bool,
}

impl Afsk1200 {
    pub fn new(inverted: bool) -> Self {
        Afsk1200 { mark: Correlator::new(1200.0), space: Correlator::new(1800.0), delay: [false; 4 * SPS], at: 0, sampling: SPS as f32, ted: [false; SPS], inverted }
    }

    /// The timing error (AFSKTimingErrorDetector): where the one zero crossing of the last symbol period fell.
    fn error(&self) -> f32 {
        let (mut n, mut at) = (0, 0);
        for x in 0..SPS - 1 {
            if self.ted[x] ^ self.ted[x + 1] {
                at = x + 1;
                n += 1;
                if n > 1 {
                    return 0.0;
                }
            }
        }
        if n == 1 {
            if at as f32 > (SPS - 1) as f32 / 2.0 {
                return -((SPS - at) as f32);
            }
            return (at + 1) as f32;
        }
        0.0
    }

    pub fn run(&mut self, x: &[f32], out: &mut Vec<bool>) {
        for &v in x {
            let d = self.mark.next(v) > self.space.next(v);
            // AFSKSampleBuffer.receive
            self.sampling -= 1.0;
            self.delay[self.at] = d;
            self.delay[self.at + 2 * SPS] = d;
            self.at = (self.at + 1) % (2 * SPS);
            self.ted.copy_within(1.., 0);
            self.ted[SPS - 1] = d;
            if self.sampling < 1.0 {
                let ones = self.delay[self.at..self.at + SPS].iter().filter(|b| **b).count();
                out.push((ones > SPS / 2) != self.inverted);
                self.sampling += SPS as f32 + self.error() / 3.0;
            }
        }
    }
}

/// SDRTrunk's MessageFramer: a sync found (with up to `errs` bit errors) starts a message of `len` bits, the sync
/// included (as the pattern, not as received). With `both`, the inverted sync starts one too and its bits are inverted.
pub struct SyncFramer {
    sync: Vec<u8>,
    len: usize,
    errs: u32,
    both: bool,
    hist: Vec<u8>,
    active: Vec<(Vec<u8>, u8)>,
}

/// '0'/'1' string → bits.
pub fn bits(s: &str) -> Vec<u8> {
    s.bytes().filter(|b| *b == b'0' || *b == b'1').map(|b| b - b'0').collect()
}

impl SyncFramer {
    pub fn new(sync: &str, len: usize, errs: u32, both: bool) -> Self {
        let sync = bits(sync);
        SyncFramer { hist: vec![2; sync.len()], sync, len, errs, both, active: vec![] }
    }

    /// One bit; each message completed goes to `out` with its polarity flag (true: found by the inverted sync).
    pub fn bit(&mut self, b: bool, out: &mut Vec<(Vec<u8>, bool)>) {
        let b = b as u8;
        self.hist.copy_within(1.., 0);
        *self.hist.last_mut().unwrap() = b;
        let len = self.len;
        self.active.retain_mut(|(m, inv)| {
            m.push(b ^ *inv);
            if m.len() == len {
                out.push((std::mem::take(m), *inv == 1));
                return false;
            }
            true
        });
        let d = self.hist.iter().zip(&self.sync).filter(|(h, s)| h != s).count() as u32;
        if d <= self.errs {
            self.active.push((self.sync.clone(), 0));
        } else if self.both && self.hist.iter().zip(&self.sync).filter(|(h, s)| **h != 1 - **s).count() as u32 <= self.errs {
            self.active.push((self.sync.clone(), 1));
        }
    }
}

/// Bits [a, b) as an unsigned value, first bit most significant (BinaryMessage.getInt).
pub fn val(m: &[u8], a: usize, b: usize) -> u32 {
    m[a..b].iter().fold(0, |v, &x| v << 1 | x as u32)
}

/// BinaryMessage.getInt over a list of bit indices, the first most significant.
pub fn int(m: &[u8], idx: &[usize]) -> u32 {
    idx.iter().fold(0, |v, &i| v << 1 | m[i] as u32)
}

/// Test transmitter: bits → 1200 baud AFSK audio at `rate` (1 → `one` Hz, 0 → `zero` Hz), continuous phase, noise.
#[cfg(test)]
pub fn afsk(bits: &[u8], one: f64, zero: f64, rate: f64, noise: f32, seed: u64) -> Vec<f32> {
    let sps = rate / 1200.0;
    let n = (bits.len() as f64 * sps) as usize;
    let (mut ph, mut rng) = (0.0f64, crate::dsp::Rng(seed));
    (0..n)
        .map(|i| {
            let f = if bits[(i as f64 / sps) as usize] == 1 { one } else { zero };
            ph += 2.0 * std::f64::consts::PI * f / rate;
            0.5 * ph.sin() as f32 + noise * rng.gauss()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn afsk_bits_round_trip() {
        let mut r = crate::dsp::Rng(7);
        let tx: Vec<u8> = (0..400).map(|_| (r.next() > 0.5) as u8).collect();
        for rate in [8000.0, 48000.0, 44100.0] {
            let audio = afsk(&tx, 1200.0, 1800.0, rate, 0.05, 1);
            let (mut rs, mut a, mut x, mut b) = (Resampler::new(rate, AFSK_RATE, 3000.0), Afsk1200::new(false), vec![], vec![]);
            rs.run(&audio, &mut x);
            a.run(&x, &mut b);
            let got: Vec<u8> = b.iter().map(|v| *v as u8).collect();
            // the demodulator's delay: find the transmitted bits in what came out
            let found = (0..20).any(|o| got.len() >= o + 380 && got[o..o + 380] == tx[2..382]);
            assert!(found, "rate {rate}");
        }
    }

    #[test]
    fn framer_finds_sync_with_errors_and_inverted() {
        let mut f = SyncFramer::new("1010110001", 14, 1, true);
        let mut out = vec![];
        for b in bits("0110 1010110011 0110 00 0101001110 1001 1111") {
            f.bit(b == 1, &mut out);
        }
        assert_eq!(out, vec![(bits("1010110001 0110"), false), (bits("1010110001 0110"), true)]);
    }
}
