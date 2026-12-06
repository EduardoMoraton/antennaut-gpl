//! What the trunking control-channel decoders (dec.edacs, dec.smartnet) share: IQ → FM (crate::dsp::FmFront) → a
//! continuous 2-FSK bit clock, and the repeat filter for messages a control channel sends over and over.
use crate::dsp::FmFront;
use crate::Meta;

/// Integrate-and-dump between symbol boundaries, the boundaries pulled to the zero crossings, the carrier offset (DC)
/// tracked over ~64 symbols. Positive frequency is a 1.
pub struct Slicer {
    step: f64,
    ph: f64,
    acc: f32,
    prev: f32,
    dc: f32,
    k: f32,
}

impl Slicer {
    pub fn new(sps: f64) -> Self {
        Slicer { step: 1.0 / sps, ph: 0.0, acc: 0.0, prev: 0.0, dc: 0.0, k: 1.0 / (64.0 * sps as f32) }
    }

    pub fn push(&mut self, x: &[f32], out: &mut Vec<u8>) {
        for &v in x {
            self.dc += self.k * (v - self.dc);
            let v = v - self.dc;
            if (v > 0.0) != (self.prev > 0.0) {
                let e = if self.ph < 0.5 { self.ph } else { self.ph - 1.0 };
                self.ph -= 0.2 * e;
            }
            self.prev = v;
            self.acc += v;
            self.ph += self.step;
            if self.ph >= 1.0 {
                self.ph -= 1.0;
                out.push((self.acc > 0.0) as u8);
                self.acc = 0.0;
            }
        }
    }
}

/// IQ blocks → bits at `baud`; the FM front is rebuilt when the rate changes. `t`: seconds of input so far.
pub struct Front {
    baud: f64,
    bw: f64,
    rate: f64,
    fm: Option<(FmFront, Slicer)>,
    f: Vec<f32>,
    pub bits: Vec<u8>,
    pub t: f64,
}

impl Front {
    pub fn new(baud: f64, bw: f64) -> Self {
        Front { baud, bw, rate: 0.0, fm: None, f: vec![], bits: vec![], t: 0.0 }
    }

    /// The bits of this block (in `self.bits`); none while the rate is too low for the baud.
    pub fn push(&mut self, x: &[f32], meta: Meta) {
        self.bits.clear();
        if meta.rate < 4.0 * self.baud {
            return;
        }
        if meta.rate != self.rate || self.fm.is_none() {
            self.rate = meta.rate;
            let fm = FmFront::new(meta.rate, (8.0 * self.baud).max(self.bw * 1.25), self.bw);
            let sl = Slicer::new(fm.rate / self.baud);
            self.fm = Some((fm, sl));
        }
        let (fm, sl) = self.fm.as_mut().unwrap();
        self.t += (x.len() / 2) as f64 / meta.rate;
        self.f.clear();
        fm.run(x, &mut self.f);
        sl.push(&self.f, &mut self.bits);
    }
}

/// Lets a message through once per `window` seconds (a control channel repeats its grants and system data).
pub struct Repeats {
    window: f64,
    seen: Vec<(String, f64)>,
}

impl Repeats {
    pub fn new(window: f64) -> Self {
        Repeats { window, seen: vec![] }
    }
    pub fn fresh(&mut self, key: String, t: f64) -> bool {
        let w = self.window;
        self.seen.retain(|(_, at)| t - at < w);
        if self.seen.iter().any(|(k, _)| *k == key) {
            return false;
        }
        self.seen.push((key, t));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::fsk_iq;

    #[test]
    fn the_bit_clock_follows_noisy_offset_fsk() {
        let mut r = crate::dsp::Rng(7);
        let bits: Vec<u8> = (0..4000).map(|_| (r.next() > 0.5) as u8).collect();
        let iq = fsk_iq(&bits, 9600.0, 96000.0 * 1.0001, 2400.0, 900.0, 0.2);
        let mut f = Front::new(9600.0, 15e3);
        let mut got = vec![];
        for b in iq.chunks(4096) {
            f.push(b, Meta { rate: 96000.0, center: 0.0 });
            got.extend_from_slice(&f.bits);
        }
        // past the settling, the sent bits come back in order, a handful of errors at most
        let want = &bits[1000..3000];
        let best = (0..got.len() - want.len()).map(|o| want.iter().zip(&got[o..]).filter(|(a, b)| a != b).count()).min().unwrap();
        assert!(best <= 4, "{best} errors");
    }
}
