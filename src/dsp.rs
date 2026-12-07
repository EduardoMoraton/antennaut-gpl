//! The receive chain the radiosonde decoders share, after rs1729's demod_mod.c (https://github.com/rs1729/RS,
//! demod/mod/demod_mod.c, author zilog80, GPL-3.0): IQ → IF low-pass → FM discriminator, then the frame header found by
//! correlation (rs1729's find_header) and the frame read one symbol period at a time from it (read_slbit/read_softbit,
//! integrate-and-dump over each symbol, polarity from the sign of the correlation).

/// IQ (interleaved f32) → FM at `rate` (= input rate / an integer factor), in units of the Nyquist frequency (±1).
pub struct FmFront {
    dec: usize,
    acc: (f32, f32),
    n: usize,
    taps: Vec<f32>,
    hist: Vec<(f32, f32)>,
    at: usize,
    prev: (f32, f32),
    pub rate: f64,
}

impl FmFront {
    /// `want`: the lowest working rate the decoder needs; `bw`: the IF low-pass bandwidth (Hz).
    pub fn new(rate: f64, want: f64, bw: f64) -> Self {
        let dec = ((rate / want.max(1.0)).floor() as usize).max(1);
        let r = rate / dec as f64;
        let taps = lowpass((bw / 2.0 / r).min(0.45), 31);
        FmFront { dec, acc: (0.0, 0.0), n: 0, hist: vec![(0.0, 0.0); taps.len()], taps, at: 0, prev: (1.0, 0.0), rate: r }
    }

    pub fn run(&mut self, iq: &[f32], out: &mut Vec<f32>) {
        for p in iq.chunks_exact(2) {
            // shortcut: a boxcar average before decimating lets a strong neighbour alias in; a polyphase filter if that bites.
            self.acc.0 += p[0];
            self.acc.1 += p[1];
            self.n += 1;
            if self.n < self.dec {
                continue;
            }
            let z = (self.acc.0 / self.n as f32, self.acc.1 / self.n as f32);
            (self.acc, self.n) = ((0.0, 0.0), 0);
            let l = self.taps.len();
            self.hist[self.at] = z;
            self.at = (self.at + 1) % l;
            let (mut i, mut q) = (0.0, 0.0);
            for (k, t) in self.taps.iter().enumerate() {
                let h = self.hist[(self.at + k) % l];
                i += t * h.0;
                q += t * h.1;
            }
            let p = self.prev;
            self.prev = (i, q);
            out.push((q * p.0 - i * p.1).atan2(i * p.0 + q * p.1) / std::f32::consts::PI);
        }
    }
}

/// A windowed-sinc (Hamming) low-pass: `fc` in cycles per sample, `n` taps (odd), unity gain at DC.
pub fn lowpass(fc: f64, n: usize) -> Vec<f32> {
    let m = (n - 1) as f64 / 2.0;
    let h: Vec<f64> = (0..n)
        .map(|k| {
            let t = k as f64 - m;
            let s = if t == 0.0 { 2.0 * fc } else { (2.0 * std::f64::consts::PI * fc * t).sin() / (std::f64::consts::PI * t) };
            s * (0.54 - 0.46 * (2.0 * std::f64::consts::PI * k as f64 / (n - 1) as f64).cos())
        })
        .collect();
    let g: f64 = h.iter().sum();
    h.iter().map(|v| (v / g) as f32).collect()
}

/// Finds a frame header by normalised correlation of its symbols (each integrated over one symbol period) and hands out
/// each frame as soft symbols from the header on: positive = '1' of the header string, DC (from the header) removed,
/// polarity fixed so the header reads as given, scaled to the FM units (±1).
pub struct Framer {
    sps: f64,
    hdr: Vec<f32>,
    len: usize,
    thres: f32,
    x: Vec<f32>,
    pre: Vec<f64>,
    scan: usize,
    pending: Option<(f64, f32, f64)>,
}

impl Framer {
    /// `sps`: samples per symbol; `header`: its symbols as '0'/'1' (rs1729's raw header); `len`: symbols per frame from
    /// the header's start; `thres`: the correlation needed (rs1729 uses 0.6–0.7).
    pub fn new(sps: f64, header: &str, len: usize, thres: f32) -> Self {
        assert!(header.len() <= 128, "headers up to 128 symbols");
        let h: Vec<f32> = header.bytes().map(|b| if b == b'1' { 1.0 } else { -1.0 }).collect();
        let m = h.iter().sum::<f32>() / h.len() as f32;
        let hdr: Vec<f32> = h.iter().map(|v| v - m).collect();
        Framer { sps, hdr, len, thres, x: vec![], pre: vec![0.0], scan: 0, pending: None }
    }

    /// The integral of the samples over [a, b) (fractional sample positions).
    fn int(&self, a: f64, b: f64) -> f64 {
        let s = |t: f64| {
            let i = t.floor() as usize;
            self.pre[i] + (t - i as f64) * self.x.get(i).copied().unwrap_or(0.0) as f64
        };
        s(b) - s(a)
    }

    /// The header's correlation at sample `i` and the mean sample value over it.
    fn corr(&self, i: usize) -> (f32, f64) {
        let (n, mut s) = (self.hdr.len(), [0f64; 128]);
        let s = &mut s[..n.min(128)];
        for (k, v) in s.iter_mut().enumerate() {
            *v = self.int(i as f64 + k as f64 * self.sps, i as f64 + (k + 1) as f64 * self.sps);
        }
        let m = s.iter().sum::<f64>() / s.len() as f64;
        let (mut c, mut e, mut hh) = (0.0, 0.0, 0.0);
        for (v, h) in s.iter().zip(&self.hdr) {
            c += (v - m) * *h as f64;
            e += (v - m) * (v - m);
            hh += (*h as f64) * (*h as f64);
        }
        ((c / (e * hh).sqrt().max(1e-12)) as f32, m / self.sps)
    }

    pub fn push(&mut self, x: &[f32], out: &mut Vec<Vec<f32>>) {
        for &v in x {
            self.x.push(v);
            let l = *self.pre.last().unwrap();
            self.pre.push(l + v as f64);
        }
        let span = |n: usize| (n as f64 * self.sps).ceil() as usize + 2;
        loop {
            if let Some((p, sign, dc)) = self.pending {
                if (p as usize) + span(self.len) > self.x.len() {
                    break;
                }
                let f = (0..self.len)
                    .map(|k| {
                        let a = p + k as f64 * self.sps;
                        ((self.int(a, a + self.sps) / self.sps - dc) as f32) * sign
                    })
                    .collect();
                out.push(f);
                self.pending = None;
                self.scan = ((p + (self.len as f64 - 1.0) * self.sps) as usize).max(p as usize + 1);
                continue;
            }
            let hs = span(self.hdr.len());
            // past the threshold the window may still be sliding into the header (a preamble, or a run of 1s with the
            // polarity flipped, correlates partly): the peak is looked for over a whole header on
            let w = (self.sps * self.hdr.len() as f64).ceil() as usize;
            if self.scan + hs + w > self.x.len() {
                break;
            }
            let (c, _) = self.corr(self.scan);
            if c.abs() < self.thres {
                self.scan += 1;
                continue;
            }
            let (mut best, mut bc, mut bdc) = (self.scan, c, 0.0);
            for i in self.scan..self.scan + w {
                let (c, dc) = self.corr(i);
                if c.abs() > bc.abs() || i == self.scan {
                    (best, bc, bdc) = (i, c, dc);
                }
            }
            self.pending = Some((best as f64, bc.signum(), bdc));
        }
        // drop what no frame can still need
        // a pending frame may start past scan: keep from the earlier of the two
        let keep = self.pending.map_or(self.scan, |p| (p.0 as usize).min(self.scan)).saturating_sub(4);
        if keep > 1 << 15 {
            self.x.drain(..keep);
            self.pre.drain(..keep);
            self.scan -= keep;
            if let Some(p) = self.pending.as_mut() {
                p.0 -= keep as f64;
            }
        }
    }
}

/// Manchester soft bits from soft symbol pairs: rs1729's symlen 2, "01" → 1 (the second half minus the first).
pub fn manchester(s: &[f32]) -> Vec<f32> {
    s.chunks_exact(2).map(|p| p[1] - p[0]).collect()
}

/// A complex number, for the decoders that work on spectra.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct C {
    pub re: f64,
    pub im: f64,
}

impl C {
    pub const fn new(re: f64, im: f64) -> Self {
        C { re, im }
    }
    pub fn expj(ph: f64) -> Self {
        C::new(ph.cos(), ph.sin())
    }
    pub fn conj(self) -> Self {
        C::new(self.re, -self.im)
    }
    /// |z|²
    pub fn norm(self) -> f64 {
        self.re * self.re + self.im * self.im
    }
    pub fn abs(self) -> f64 {
        self.norm().sqrt()
    }
    pub fn arg(self) -> f64 {
        self.im.atan2(self.re)
    }
    pub fn scale(self, k: f64) -> Self {
        C::new(self.re * k, self.im * k)
    }
}

impl std::ops::Add for C {
    type Output = C;
    fn add(self, b: C) -> C {
        C::new(self.re + b.re, self.im + b.im)
    }
}
impl std::ops::Sub for C {
    type Output = C;
    fn sub(self, b: C) -> C {
        C::new(self.re - b.re, self.im - b.im)
    }
}
impl std::ops::Mul for C {
    type Output = C;
    fn mul(self, b: C) -> C {
        C::new(self.re * b.re - self.im * b.im, self.re * b.im + self.im * b.re)
    }
}
impl std::ops::AddAssign for C {
    fn add_assign(&mut self, b: C) {
        *self = *self + b;
    }
}
impl std::ops::MulAssign for C {
    fn mul_assign(&mut self, b: C) {
        *self = *self * b;
    }
}
impl std::ops::Mul<f64> for C {
    type Output = C;
    fn mul(self, k: f64) -> C {
        self.scale(k)
    }
}

/// In-place forward DFT, X[k] = Σ x[n]·e^(−j2πkn/N); N must be a power of two.
pub fn fft(x: &mut [C]) {
    let n = x.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            x.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let tw: Vec<C> = (0..len / 2).map(|k| C::expj(-2.0 * std::f64::consts::PI * k as f64 / len as f64)).collect();
        for s in (0..n).step_by(len) {
            for (k, w) in tw.iter().enumerate() {
                let (a, b) = (x[s + k], x[s + k + len / 2] * *w);
                x[s + k] = a + b;
                x[s + k + len / 2] = a - b;
            }
        }
        len <<= 1;
    }
}

/// Test transmitter: chips ('0'/'1' as 0/1) → 2-FSK IQ at `rate`, deviation `dev` Hz, carrier `off` Hz from the centre,
/// a little pulse shaping (a moving average over half a chip) and Gaussian noise of RMS `noise` per component.
#[cfg(test)]
pub fn fsk_iq(chips: &[u8], chip_rate: f64, rate: f64, dev: f64, off: f64, noise: f32) -> Vec<f32> {
    let sps = rate / chip_rate;
    let n = (chips.len() as f64 * sps) as usize;
    let f: Vec<f64> = (0..n).map(|i| if chips[(i as f64 / sps) as usize] == 1 { dev } else { -dev }).collect();
    let w = ((sps / 2.0) as usize).max(1);
    let (mut ph, mut acc, mut out, mut rng) = (0.0f64, 0.0, Vec::with_capacity(2 * n), Rng(12345));
    for i in 0..n {
        acc += f[i] - if i >= w { f[i - w] } else { -dev };
        ph += 2.0 * std::f64::consts::PI * (acc / w as f64 + off) / rate;
        out.push(ph.cos() as f32 + noise * rng.gauss());
        out.push(ph.sin() as f32 + noise * rng.gauss());
    }
    out
}

#[cfg(test)]
pub struct Rng(pub u64);
#[cfg(test)]
impl Rng {
    pub fn next(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((self.0 >> 40) as f32 + 0.5) / (1u64 << 24) as f32
    }
    pub fn gauss(&mut self) -> f32 {
        let (a, b) = (self.next(), self.next());
        (-2.0 * a.ln()).sqrt() * (2.0 * std::f32::consts::PI * b).cos()
    }
}

/// '0'/'1' string → chips.
#[cfg(test)]
pub fn chips(s: &str) -> Vec<u8> {
    s.bytes().filter(|b| *b == b'0' || *b == b'1').map(|b| b - b'0').collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_finds_a_tone_in_its_bin() {
        let mut x: Vec<C> = (0..64).map(|n| C::expj(2.0 * std::f64::consts::PI * 5.0 * n as f64 / 64.0)).collect();
        fft(&mut x);
        assert!((x[5].re - 64.0).abs() < 1e-9 && x.iter().enumerate().all(|(k, v)| k == 5 || v.abs() < 1e-9));
    }

    #[test]
    fn frames_come_back_from_noisy_inverted_fsk() {
        let hdr = "10011010100110010101101001010101";
        let body: String = (0..200).map(|i| if (i * 7 + i / 3) % 5 < 2 { '1' } else { '0' }).collect();
        let frame = format!("{hdr}{body}");
        let mut c = chips(&"01".repeat(50));
        for _ in 0..3 {
            c.extend(chips(&frame));
        }
        c.extend(chips(&"01".repeat(50)));
        for inv in [false, true] {
            let cc: Vec<u8> = c.iter().map(|b| if inv { 1 - b } else { *b }).collect();
            let iq = fsk_iq(&cc, 2500.0, 96000.0, 2400.0, 700.0, 0.3);
            let mut fm = FmFront::new(96000.0, 20000.0, 12000.0);
            let mut f = vec![];
            fm.run(&iq, &mut f);
            let mut fr = Framer::new(fm.rate / 2500.0, hdr, frame.len(), 0.7);
            let mut out = vec![];
            for b in f.chunks(1000) {
                fr.push(b, &mut out);
            }
            assert_eq!(out.len(), 3, "inverted {inv}");
            for o in &out {
                let got: String = o.iter().map(|v| if *v > 0.0 { '1' } else { '0' }).collect();
                assert_eq!(got, frame);
            }
        }
    }
}

/// IQ at any rate → complex baseband at exactly `out` samples/s around `off` Hz: a mixer, a boxcar decimator to 2–4×
/// `out`, then a polyphase windowed-sinc low-pass at `bw`/2 evaluated at each output instant (32 taps, 64 phases; cubic
/// interpolation bent wideband chirps near the band edge). None when the input rate is below `out`.
pub struct Channel {
    rot: C,
    nco: C,
    n: u32,
    dec: usize,
    acc: C,
    k: usize,
    /// taps[phase][m] for the fraction phase/PHASES past sample i0, applied to samples i0 − 15 … i0 + 16
    taps: Vec<[f64; TAPS]>,
    hist: Vec<C>,
    ratio: f64,
    /// the next output instant, in samples from hist[0]
    t: f64,
}

const TAPS: usize = 32;
const PHASES: usize = 64;

impl Channel {
    pub fn new(rate: f64, off: f64, out: f64, bw: f64) -> Option<Self> {
        if !(rate >= out && out > 0.0) {
            return None;
        }
        let dec = ((rate / (2.0 * out)).floor() as usize).max(1);
        let r = rate / dec as f64;
        let fc = (0.6 * bw / r).min(0.45);
        let half = (TAPS / 2) as f64;
        let taps = (0..=PHASES)
            .map(|p| {
                let frac = p as f64 / PHASES as f64;
                let mut h = [0.0; TAPS];
                for (j, v) in h.iter_mut().enumerate() {
                    let tau = frac - (j as f64 - (half - 1.0));
                    let x = std::f64::consts::PI * 2.0 * fc * tau;
                    let sinc = if x.abs() < 1e-12 { 1.0 } else { x.sin() / x };
                    *v = sinc * (0.5 + 0.5 * (std::f64::consts::PI * tau / half).cos());
                }
                let g: f64 = h.iter().sum();
                h.map(|v| v / g)
            })
            .collect();
        Some(Channel { rot: C::expj(-2.0 * std::f64::consts::PI * off / rate), nco: C::new(1.0, 0.0), n: 0, dec, acc: C::default(), k: 0, taps, hist: vec![], ratio: r / out, t: half - 1.0 })
    }

    pub fn run(&mut self, iq: &[f32], out: &mut Vec<C>) {
        self.feed(iq);
        while let Some(y) = self.next() {
            out.push(y);
        }
    }

    /// Takes input; outputs then come one at a time from `next`.
    pub fn feed(&mut self, iq: &[f32]) {
        let back = TAPS / 2 - 1;
        let drop = (self.t as usize).saturating_sub(back).min(self.hist.len());
        self.hist.drain(..drop);
        self.t -= drop as f64;
        for p in iq.chunks_exact(2) {
            let z = C::new(p[0] as f64, p[1] as f64) * self.nco;
            self.nco = self.nco * self.rot;
            self.n += 1;
            if self.n & 1023 == 0 {
                self.nco = self.nco.scale(1.0 / self.nco.norm().sqrt());
            }
            self.acc += z;
            self.k += 1;
            if self.k == self.dec {
                self.hist.push(self.acc.scale(1.0 / self.k as f64));
                (self.acc, self.k) = (C::default(), 0);
            }
        }
    }

    /// The next output sample, once the input reaches it.
    pub fn next(&mut self) -> Option<C> {
        let back = TAPS / 2 - 1;
        if (self.t as usize) + TAPS / 2 >= self.hist.len() {
            return None;
        }
        let i0 = self.t as usize;
        let h = &self.taps[((self.t - i0 as f64) * PHASES as f64).round() as usize];
        let mut y = C::default();
        for (j, w) in h.iter().enumerate() {
            y += self.hist[i0 - back + j].scale(*w);
        }
        self.t += self.ratio;
        Some(y)
    }

    /// Moves the next output instant by `d` output samples (a timing loop's correction).
    pub fn skew(&mut self, d: f64) {
        self.t = (self.t + d * self.ratio).max((TAPS / 2 - 1) as f64);
    }
}
