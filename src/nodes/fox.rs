//! dec.sat.fox: AMSAT Fox-1 telemetry, the 200 bps Data Under Voice (DUV) and the 9600 bps high-speed frames.
//!
//! Ported from FoxTelem (https://github.com/ac2cz/FoxTelem), src/decoder/Code8b10b.java, SlowSpeedBitStream.java,
//! HighSpeedBitStream.java, src/telemetry/frames/SlowSpeedHeader.java and Header.java, author Chris E. Thompson,
//! G0KLA/AC2CZ, Copyright (C) 2015 amsat.org, GNU General Public License v3 or any later version.
//!
//! Ported: the 8b10b words (decoded whatever the running disparity, invalid words become erasures), the K28.5 sync word
//! (0x0FA / 0x305), the frame sizes (DUV: 96 words = 6 header + 58 payload + 32 parity, a shortened RS(255,223) code;
//! high speed: 5272 words = 4600 data bytes + 672 parity bytes spread round-robin over 21 codewords), the RS code's
//! parameters (field 0x187, first root 112, root spacing 11: CCSDS in conventional basis), the polarity flip and the
//! header (Fox id, resets, uptime, frame type, LSB-first bitfields). The RS decoder is rs.rs (FoxTelem's RsCodeWord.java
//! is under CC BY-NC-SA terms and is not used). Not ported: the payload layouts and their conversions (FoxTelem's
//! spacecraft CSV files), so the payload goes out as bytes; the extended header (Fox id 0) of later spacecraft.
use super::afsk::Resampler;
use super::bits::Slicer;
use super::rs::Rs;
use crate::dsp::FmFront;
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Fox::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.sat.fox",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: Satellites",
  "name": "AMSAT Fox (DUV and 9600)",
  "help": "AMSAT Fox-1 telemetry: the 200 bps data under the FM voice, or the 9600 bps high-speed frames",
  "icon": "satellite",
  "impl": "host",
  "inputs": [{"id": "in", "type": ["audio", "iq"]}],
  "outputs": [{"id": "out", "type": "telemetry"}],
  "params": [
    {"id": "mode", "type": "enum", "name": "Mode", "default": "duv200", "options": [{"id": "duv200", "name": "DUV 200 bps"}, {"id": "hs9600", "name": "High speed 9600 bps"}]}
  ],
  "requires": {"tx": "never"},
  "cost": "light",
  "aliases": ["fox", "amsat", "duv", "ao-91", "ao-92"]
}"#;

/// The 6b and 4b sub-blocks of D.x.y for running disparity −1, first bit the most significant (y = 7: the primary
/// code; the alternate is 0111).
pub const C6: [u8; 32] = [
    0b100111, 0b011101, 0b101101, 0b110001, 0b110101, 0b101001, 0b011001, 0b111000, 0b111001, 0b100101, 0b010101, 0b110100, 0b001101, 0b101100, 0b011100, 0b010111, 0b011011, 0b100011, 0b010011, 0b110010, 0b001011, 0b101010, 0b011010, 0b111010, 0b110011, 0b100110, 0b010110, 0b110110, 0b001110, 0b101110, 0b011110, 0b101011,
];
pub const C4: [u8; 8] = [0b1011, 0b1001, 0b0101, 0b1100, 0b1101, 0b1010, 0b0110, 0b1110];
/// K28.5 at running disparity −1 (FoxTelem's NOT_FRAME) and +1 (FRAME)
const SYNC: [u16; 2] = [0x0FA, 0x305];

/// 10b word → byte, for either running disparity; None: not a data word.
pub struct Dec8b10b {
    t6: [i8; 64],
    t4: [i8; 16],
}

impl Dec8b10b {
    pub fn new() -> Self {
        let (mut t6, mut t4) = ([-1i8; 64], [-1i8; 16]);
        for (x, &c) in C6.iter().enumerate() {
            t6[c as usize] = x as i8;
            if c.count_ones() != 3 || x == 7 {
                t6[(!c & 63) as usize] = x as i8;
            }
        }
        for (y, &c) in C4.iter().enumerate() {
            t4[c as usize] = y as i8;
            if c.count_ones() != 2 || y == 3 {
                t4[(!c & 15) as usize] = y as i8;
            }
        }
        (t4[0b0111], t4[0b1000]) = (7, 7);
        Dec8b10b { t6, t4 }
    }

    pub fn get(&self, w: u16) -> Option<u8> {
        let (x, y) = (self.t6[(w >> 4 & 63) as usize], self.t4[(w & 15) as usize]);
        (x >= 0 && y >= 0).then_some((y as u8) << 5 | x as u8)
    }
}

/// Frames: `len` 10b words after each sync word. Every sync opens a candidate (frames may overlap a false sync) and a
/// candidate is dropped when, in both polarities, more words are invalid than the code can erase.
struct Words {
    len: usize,
    budget: usize,
    sr: u16,
    cands: Vec<Cand>,
}

struct Cand {
    w: Vec<u16>,
    acc: u16,
    n: u8,
    bad: [usize; 2],
}

impl Words {
    fn push(&mut self, bits: &[u8], d: &Dec8b10b, out: &mut Vec<Vec<u16>>) {
        for &b in bits {
            let b = b as u16 & 1;
            for c in self.cands.iter_mut() {
                c.acc = (c.acc << 1 | b) & 0x3FF;
                c.n += 1;
                if c.n == 10 {
                    c.n = 0;
                    c.w.push(c.acc);
                    c.bad[0] += d.get(c.acc).is_none() as usize;
                    c.bad[1] += d.get(!c.acc & 0x3FF).is_none() as usize;
                }
            }
            let budget = self.budget;
            self.cands.retain(|c| c.bad[0].min(c.bad[1]) <= budget);
            while let Some(i) = self.cands.iter().position(|c| c.w.len() >= self.len) {
                out.push(self.cands.remove(i).w);
            }
            self.sr = (self.sr << 1 | b) & 0x3FF;
            if SYNC.contains(&self.sr) {
                if self.cands.len() >= 24 {
                    self.cands.remove(0);
                }
                self.cands.push(Cand { w: Vec::with_capacity(self.len), acc: 0, n: 0, bad: [0, 0] });
            }
        }
    }
}

const DUV_WORDS: usize = 96;
const HS_WORDS: usize = 5272;
const HS_DATA: usize = 4600;
const HS_CW: usize = 21;

/// Audio (FM-demodulated) → bits: DUV low-passed to 200 Hz in two steps (the voice is above 300 Hz) and sliced at 8
/// samples per bit; high speed sliced straight from the audio.
struct Audio {
    steps: Vec<Resampler>,
    sl: Slicer,
    a: Vec<f32>,
    b: Vec<f32>,
}

impl Audio {
    fn new(rate: f64, hs: bool) -> Option<Self> {
        if hs {
            return (rate >= 38400.0).then(|| Audio { steps: vec![], sl: Slicer::new(rate / 9600.0), a: vec![], b: vec![] });
        }
        (rate >= 1600.0).then(|| Audio { steps: vec![Resampler::new(rate, 4800.0, 1500.0), Resampler::new(4800.0, 1600.0, 200.0)], sl: Slicer::new(8.0), a: vec![], b: vec![] })
    }

    fn run(&mut self, x: &[f32], bits: &mut Vec<u8>) {
        self.a.clear();
        self.a.extend_from_slice(x);
        for r in self.steps.iter_mut() {
            self.b.clear();
            r.run(&self.a, &mut self.b);
            std::mem::swap(&mut self.a, &mut self.b);
        }
        self.sl.push(&self.a, bits);
    }
}

/// One way of reading the input: as audio, or as IQ through an FM discriminator.
struct Chain {
    fm: Option<FmFront>,
    audio: Audio,
    words: Words,
    f: Vec<f32>,
    bits: Vec<u8>,
}

impl Chain {
    fn new(rate: f64, hs: bool, iq: bool) -> Option<Self> {
        let words = Words { len: if hs { HS_WORDS } else { DUV_WORDS }, budget: if hs { HS_CW * 16 } else { 16 }, sr: 0, cands: vec![] };
        let fm = iq.then(|| if hs { FmFront::new(rate, 48000.0, 25000.0) } else { FmFront::new(rate, 24000.0, 16000.0) });
        let audio = Audio::new(fm.as_ref().map_or(rate, |f| f.rate), hs)?;
        Some(Chain { fm, audio, words, f: vec![], bits: vec![] })
    }

    fn run(&mut self, x: &[f32], d: &Dec8b10b, frames: &mut Vec<Vec<u16>>) {
        self.bits.clear();
        if let Some(fm) = self.fm.as_mut() {
            self.f.clear();
            fm.run(x, &mut self.f);
            self.audio.run(&self.f, &mut self.bits);
        } else {
            self.audio.run(x, &mut self.bits);
        }
        self.words.push(&self.bits, d, frames);
    }
}

pub struct Fox {
    hs: bool,
    rate: f64,
    chains: Vec<Chain>,
    lock: Option<usize>,
    d: Dec8b10b,
    rs: Rs,
    frames: Vec<Vec<u16>>,
    out: Vec<(String, Value)>,
}

impl Default for Fox {
    fn default() -> Self {
        Fox { hs: false, rate: 0.0, chains: vec![], lock: None, d: Dec8b10b::new(), rs: Rs::new(0x187, 112, 11, 32), frames: vec![], out: vec![] }
    }
}

const SATS: [&str; 6] = ["Fox (extended id)", "Fox-1A (AO-85)", "Fox-1B (AO-91)", "Fox-1Cliff (AO-95)", "Fox-1D (AO-92)", "Fox-1E (AO-109)"];
const TYPES: [&str; 6] = ["debug", "realtime", "max", "min", "experiment", "camera"];

impl Fox {
    /// Words → corrected data bytes and the bytes corrected, trying both polarities.
    fn decode(&self, w: &[u16]) -> Option<(Vec<u8>, usize)> {
        'pol: for inv in [false, true] {
            let mut bytes = Vec::with_capacity(w.len());
            let mut er = vec![];
            for (i, &x) in w.iter().enumerate() {
                let x = if inv { !x & 0x3FF } else { x };
                bytes.push(self.d.get(x).unwrap_or_else(|| {
                    er.push(i);
                    0
                }));
            }
            if !self.hs {
                if er.len() > 16 {
                    continue;
                }
                let Some(n) = self.rs.decode(&mut bytes, &er) else {
                    continue;
                };
                bytes.truncate(DUV_WORDS - 32);
                return Some((bytes, n));
            }
            // high speed: data byte i and parity byte j in codeword i mod 21 (j mod 21)
            let mut fixed = 0;
            let mut data = bytes[..HS_DATA].to_vec();
            for k in 0..HS_CW {
                let pos: Vec<usize> = (k..HS_DATA).step_by(HS_CW).chain((HS_DATA + k..HS_WORDS).step_by(HS_CW)).collect();
                let mut cw: Vec<u8> = pos.iter().map(|&p| bytes[p]).collect();
                let e: Vec<usize> = pos.iter().enumerate().filter(|(_, p)| er.binary_search(p).is_ok()).map(|(i, _)| i).collect();
                if e.len() > 16 {
                    continue 'pol;
                }
                let Some(n) = self.rs.decode(&mut cw, &e) else {
                    continue 'pol;
                };
                fixed += n;
                for (i, &p) in pos.iter().enumerate().take_while(|(_, p)| **p < HS_DATA) {
                    data[p] = cw[i];
                }
            }
            return Some((data, fixed));
        }
        None
    }

    fn record(&mut self, data: &[u8], fixed: usize) {
        let mut h = [0u8; 8];
        h[..6].copy_from_slice(&data[..6]);
        let v = u64::from_le_bytes(h);
        let (id, resets, uptime, ty) = ((v & 7) as usize, (v >> 3) & 0xFFFF, (v >> 19) & 0x1FF_FFFF, ((v >> 44) & 15) as usize);
        let ty_name = TYPES.get(ty).map_or(format!("type {ty}"), |s| s.to_string());
        let val = |x: u64, u: &str| json!({ "value": x, "unit": u });
        let r = json!({
            "id": SATS.get(id).copied().unwrap_or("Fox"),
            "values": { "fox_id": val(id as u64, ""), "resets": val(resets, ""), "uptime": val(uptime, "s"), "type": val(ty as u64, ""), "rs_fixed": val(fixed as u64, "B") },
            "mode": if self.hs { "hs9600" } else { "duv200" },
            "frame": if self.hs { "high speed".to_string() } else { ty_name },
            "bytes": data[6..].iter().map(|b| format!("{b:02x}")).collect::<String>(),
            "crc_ok": true,
        });
        self.out.push(("out".into(), r));
    }
}

impl Node for Fox {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.chains.is_empty() {
            self.rate = meta.rate;
            self.lock = None;
            // the host does not say whether the input is audio or IQ: both readings run until one gives a frame
            let audio = (meta.rate <= 192000.0).then(|| Chain::new(meta.rate, self.hs, false)).flatten();
            self.chains = audio.into_iter().chain(Chain::new(meta.rate, self.hs, true)).collect();
        }
        let mut frames = std::mem::take(&mut self.frames);
        for i in 0..self.chains.len() {
            if self.lock.is_some_and(|l| l != i) {
                continue;
            }
            frames.clear();
            self.chains[i].run(x, &self.d, &mut frames);
            for w in &frames {
                if let Some((data, fixed)) = self.decode(w) {
                    self.lock = Some(i);
                    self.record(&data, fixed);
                }
            }
        }
        self.frames = frames;
    }

    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }

    fn param(&mut self, id: &str, v: &Value) {
        if id == "mode" {
            self.hs = v.as_str() == Some("hs9600");
            self.chains.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    /// 8b10b with the running disparity (`rd` true: +1).
    fn enc(b: u8, rd: &mut bool) -> u16 {
        let (x, y) = ((b & 31) as usize, (b >> 5) as usize);
        let mut c6 = C6[x];
        let unb6 = c6.count_ones() != 3;
        if *rd && (unb6 || x == 7) {
            c6 = !c6 & 63;
        }
        *rd ^= unb6;
        let a7 = y == 7 && ((!*rd && matches!(x, 17 | 18 | 20)) || (*rd && matches!(x, 11 | 13 | 14)));
        let mut c4 = if a7 { 0b0111 } else { C4[y] };
        let unb4 = c4.count_ones() != 2;
        if *rd && (unb4 || y == 3) {
            c4 = !c4 & 15;
        }
        *rd ^= unb4;
        (c6 as u16) << 4 | c4 as u16
    }

    fn push_word(bits: &mut Vec<u8>, w: u16) {
        bits.extend((0..10).rev().map(|i| (w >> i & 1) as u8));
    }

    fn header(id: u64, resets: u64, uptime: u64, ty: u64) -> Vec<u8> {
        (id | resets << 3 | uptime << 19 | ty << 44).to_le_bytes()[..6].to_vec()
    }

    /// Frames as FoxTelem expects them: sync, then the 8b10b words; `bad` words get a bit flipped.
    fn frame_bits(data: &[u8], parity: &[u8], rd: &mut bool, bad: &[usize], bits: &mut Vec<u8>) {
        push_word(bits, SYNC[*rd as usize]);
        *rd = !*rd;
        for (i, &b) in data.iter().chain(parity).enumerate() {
            let w = enc(b, rd);
            push_word(bits, if bad.contains(&i) { w ^ 0x020 } else { w });
        }
    }

    fn duv_frame(ty: u64, seed: u8) -> Vec<u8> {
        let mut d = header(4, 54, 43_000 + seed as u64, ty);
        d.extend((0..58).map(|i| (i as u8).wrapping_mul(29).wrapping_add(seed)));
        d
    }

    /// Bits → audio at `rate`: `level` NRZ (smoothed), voice-like tones, noise.
    fn duv_audio(bits: &[u8], rate: f64, level: f32, noise: f32) -> Vec<f32> {
        let sps = rate / 200.0;
        let n = (bits.len() as f64 * sps) as usize;
        let (mut y, mut rng) = (0.0f32, Rng(7));
        (0..n)
            .map(|i| {
                let t = i as f64 / rate;
                let target = if bits[(i as f64 / sps) as usize] == 1 { level } else { -level };
                y += (target - y) * 0.02;
                y + 0.5 * (2.0 * std::f64::consts::PI * 740.0 * t).sin() as f32 + 0.3 * (2.0 * std::f64::consts::PI * 1930.0 * t).sin() as f32 + noise * rng.gauss()
            })
            .collect()
    }

    /// Audio → FM IQ: `dev` Hz per unit, carrier `off` Hz drifting `drift` Hz/s.
    fn fm(a: &[f32], rate: f64, dev: f64, off: f64, drift: f64, noise: f32) -> Vec<f32> {
        let (mut ph, mut rng, mut out) = (0.0f64, Rng(3), Vec::with_capacity(2 * a.len()));
        for (i, &v) in a.iter().enumerate() {
            ph += 2.0 * std::f64::consts::PI * (v as f64 * dev + off + drift * i as f64 / rate) / rate;
            out.push(ph.cos() as f32 + noise * rng.gauss());
            out.push(ph.sin() as f32 + noise * rng.gauss());
        }
        out
    }

    fn run(n: &mut Fox, x: &[f32], rate: f64) -> Vec<Value> {
        for b in x.chunks(4096) {
            n.push("in", b, Meta { rate, center: 435.25e6 });
        }
        n.take().into_iter().map(|r| r.1).collect()
    }

    fn duv_bits(invert: bool) -> Vec<u8> {
        let rs = Rs::new(0x187, 112, 11, 32);
        let (mut bits, mut rd) = (vec![], false);
        // idle before the first sync, D.21.5 (1010101010), 2 s: the slicer's DC tracking settles on the Doppler offset
        for _ in 0..40 {
            push_word(&mut bits, 0b1010101010);
        }
        for (k, ty) in [1u64, 2].into_iter().enumerate() {
            let d = duv_frame(ty, k as u8);
            frame_bits(&d, &rs.parity(&d), &mut rd, &[3, 40, 77], &mut bits);
        }
        push_word(&mut bits, SYNC[rd as usize]);
        if invert {
            bits.iter_mut().for_each(|b| *b ^= 1);
        }
        bits
    }

    #[test]
    fn duv_from_audio_and_from_iq() {
        let a = duv_audio(&duv_bits(false), 48000.0, 0.25, 0.3);
        let r = run(&mut Fox::default(), &a, 48000.0);
        assert_eq!(r.len(), 2, "{r:?}");
        assert_eq!(r[0]["id"], "Fox-1D (AO-92)");
        assert_eq!(r[0]["values"]["resets"]["value"], 54);
        assert_eq!(r[0]["values"]["uptime"]["value"], 43_000);
        assert_eq!(r[0]["frame"], "realtime");
        assert_eq!(r[1]["frame"], "max");
        assert_eq!(r[0]["values"]["rs_fixed"]["value"], 3);
        assert_eq!(r[0]["bytes"].as_str().unwrap()[..6], *"001d3a");

        // inverted, FM at 96 kS/s, 3 kHz deviation, Doppler offset and drift
        let a = duv_audio(&duv_bits(true), 96000.0, 0.25, 0.2);
        let iq = fm(&a, 96000.0, 3000.0, 2500.0, -40.0, 0.3);
        let r = run(&mut Fox::default(), &iq, 96000.0);
        assert_eq!(r.len(), 2, "{r:?}");
        assert_eq!(r[1]["values"]["uptime"]["value"], 43_001);
    }

    #[test]
    fn high_speed_frame() {
        let rs = Rs::new(0x187, 112, 11, 32);
        let mut data = header(2, 7, 1234, 1);
        data.extend((0..HS_DATA - 6).map(|i| (i * 7 + 3) as u8));
        let mut par = vec![0u8; HS_WORDS - HS_DATA];
        for k in 0..HS_CW {
            let d: Vec<u8> = data.iter().skip(k).step_by(HS_CW).copied().collect();
            for (j, p) in rs.parity(&d).into_iter().enumerate() {
                par[j * HS_CW + k] = p;
            }
        }
        let (mut bits, mut rd) = (vec![], false);
        for _ in 0..20 {
            push_word(&mut bits, 0b1010101010);
        }
        frame_bits(&data, &par, &mut rd, &[10, 500, 4000, 5200], &mut bits);
        push_word(&mut bits, SYNC[rd as usize]);
        let rate = 48000.0;
        let sps = rate / 9600.0;
        let mut rng = Rng(5);
        let a: Vec<f32> = (0..(bits.len() as f64 * sps) as usize).map(|i| if bits[(i as f64 / sps) as usize] == 1 { 0.4 } else { -0.4 } + 0.15 * rng.gauss()).collect();
        let mut n = Fox::default();
        n.param("mode", &json!("hs9600"));
        let r = run(&mut n, &a, rate);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["id"], "Fox-1B (AO-91)");
        assert!(r[0]["values"]["rs_fixed"]["value"].as_u64().unwrap() >= 4);
        assert_eq!(r[0]["bytes"].as_str().unwrap().len(), 2 * (HS_DATA - 6));
    }
}
