//! dec.horus: Horus Binary v1 and v2 balloon telemetry (4FSK, 100 baud, Golay(23,12), interleaved and scrambled).
//!
//! Ported from horusdemodlib (https://github.com/projecthorus/horusdemodlib): src/horus_l2.c and src/horus_api.c
//! (Copyright (C) 2015-2018 David Rowe), src/golay23.c (Copyright (C) 2016 Tomas Härdin and David Rowe), src/fsk.c
//! from codec2 (Copyright (C) 2016-2020 David Rowe; authors Brady O'Brien and David Rowe), and the v1/v2 packet
//! formats of horusdemodlib/decoder.py and delegates.py (Mark Jessop, VK5QI). Licensed under the GNU Lesser General
//! Public License version 2.1, used here under the GNU General Public License version 3 or later (LGPL-2.1 §3).
//!
//! As horus_demod -m binary: fsk.c's non-coherent 4FSK demodulator (the four tones from the peaks of a smoothed
//! spectrum, integrate-and-dump at 8 timing offsets per symbol, the symbol clock from the |x|² spectral line), the
//! "$$" unique word with at most one bit error, then horus_l2's descrambler, de-interleaver and Golay decoder and the
//! CRC16 of a 22-byte (v1) or 32-byte (v2) packet. Changes: the demodulator runs at 16 kHz instead of 48 kHz (both are
//! whole symbols for fsk.c); Horus v3 (ASN.1 packets) and the RTTY modes are not ported; payload IDs stay numbers
//! (their callsign list is fetched from the network by horusdemodlib).
use super::afsk::Resampler;
use crate::dsp::{fft, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Horus::default()) };

const MANIFEST: &str = r#"{"kind": "dec.horus", "v": 1, "family": "Operador", "category": "Decoder: Weather and science", "name": "Horus Binary",
  "help": "Horus Binary v1/v2 balloon telemetry (4FSK 100 Bd) from USB audio: payload, position, altitude, temperature, battery", "icon": "satellite-dish", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}, {"id": "pos", "type": "position"}], "params": [],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["horus", "horus binary", "balloon", "4fsk", "rs41ng", "434.650"]}"#;

// ---------- fsk.c ----------
const FS: usize = 16000;
const RS: usize = 100;
const TS: usize = FS / RS;
const P: usize = 8; // FSK_DEFAULT_P
const NSYM: usize = 50; // FSK_DEFAULT_NSYM
const N: usize = TS * NSYM;
const NMEM: usize = N + 2 * TS;
const M: usize = 4;
const NDFT: usize = 2048; // 2^ceil(log2(Fs / (0.1 Rs)))
const TC: f64 = 0.1;

/// fsk_create_core's receiver state (4FSK, the peak frequency estimator, no tone-spacing mask).
struct Fsk {
    f_dc: Vec<C>,
    phi_c: [C; M],
    sf: Vec<f64>,
    hann: Vec<f64>,
    norm_rx_timing: f64,
    nin: usize,
    f_est: [f64; M],
    snr: f64,
}

impl Fsk {
    fn new() -> Self {
        let hann = (0..NDFT).map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / (NDFT - 1) as f64).cos()).collect();
        Fsk { f_dc: vec![C::default(); M * NMEM], phi_c: [C::new(1.0, 0.0); M], sf: vec![0.0; NDFT], hann, norm_rx_timing: 0.0, nin: N, f_est: [0.0; M], snr: 0.0 }
    }

    /// fsk_demod_freq_est (est_min 0, est_max Fs): the M strongest peaks of the smoothed spectrum, at least 0.75 Rs apart.
    fn freq_est(&mut self, x: &[C]) {
        let numffts = (x.len() / (NDFT / 2)).saturating_sub(1);
        let mut buf = vec![C::default(); NDFT];
        for j in 0..numffts {
            let a = j * NDFT / 2;
            for (i, b) in buf.iter_mut().enumerate() {
                *b = x[a + i].scale(self.hann[i]);
            }
            fft(&mut buf);
            // kept unshifted: bin k is k·Fs/Ndft (fsk.c shifts DC to the middle and searches the upper half)
            for (s, v) in self.sf.iter_mut().zip(&buf) {
                *s = *s * (1.0 - TC) + v.abs() * TC;
            }
        }
        let mut sf = self.sf[..NDFT / 2].to_vec();
        let zero = (0.75 * RS as f64 * NDFT as f64 / FS as f64) as usize;
        let mut freqi = [0usize; M];
        for f in freqi.iter_mut() {
            let (mut imax, mut max) = (0, 0.0);
            for (j, &v) in sf.iter().enumerate() {
                if v > max {
                    (imax, max) = (j, v);
                }
            }
            sf[imax.saturating_sub(zero)..(imax + zero).min(NDFT / 2)].iter_mut().for_each(|v| *v = 0.0);
            *f = imax;
        }
        freqi.sort_unstable();
        self.f_est = freqi.map(|i| i as f64 * FS as f64 / NDFT as f64);
    }

    /// fsk_demod_core: nin samples in, 2·Nsym bits out (MSB of each symbol first).
    fn demod(&mut self, x: &[C]) -> Vec<u8> {
        let nin = x.len();
        self.freq_est(x);
        let nold = NMEM - nin;
        for m in 0..M {
            let f = &mut self.f_dc[m * NMEM..(m + 1) * NMEM];
            f.copy_within(NMEM - nold.., 0);
            let dphi = C::expj(2.0 * PI * self.f_est[m] / FS as f64);
            for (i, &v) in x.iter().enumerate() {
                self.phi_c[m] = self.phi_c[m] * dphi;
                f[nold + i] = v * self.phi_c[m].conj();
            }
            let a = self.phi_c[m].abs();
            self.phi_c[m] = if a > 0.0 { self.phi_c[m].scale(1.0 / a) } else { C::new(1.0, 0.0) };
        }
        // integrate over a symbol at P offsets per symbol
        let nint = (NSYM + 1) * P;
        let mut f_int = vec![[C::default(); M]; nint];
        for (i, fi) in f_int.iter_mut().enumerate() {
            let st = i * TS / P;
            for (m, v) in fi.iter_mut().enumerate() {
                *v = self.f_dc[m * NMEM + st..m * NMEM + st + TS].iter().fold(C::default(), |s, &z| s + z);
            }
        }
        // fine timing from the spectral line of Σ|f_int|² at Rs
        let mut t_c = C::default();
        for (i, fi) in f_int.iter().enumerate() {
            let ft1: f64 = fi.iter().map(|z| z.norm()).sum();
            t_c += C::expj(2.0 * PI * i as f64 / P as f64).scale(ft1);
        }
        if !(t_c.re.is_finite() && t_c.im.is_finite()) {
            return vec![];
        }
        let norm = t_c.arg() / (2.0 * PI);
        let rx_timing = norm * P as f64;
        self.norm_rx_timing = norm;
        self.nin = if norm > 0.25 {
            N + TS / 2
        } else if norm < -0.25 {
            N - TS / 2
        } else {
            N
        };
        let low = rx_timing.floor() as isize;
        let high = rx_timing.ceil() as isize;
        let fract = rx_timing - low as f64;
        let (mut bits, mut mean, mut sq) = (Vec::with_capacity(2 * NSYM), 0.0, 0.0);
        for i in 0..NSYM {
            let st = ((i + 1) * P) as isize;
            let at = |k: isize| f_int[k.clamp(0, nint as isize - 1) as usize];
            let (lo, hi) = (at(st + low), at(st + high));
            let tmax: Vec<f64> = (0..M).map(|m| (lo[m].scale(1.0 - fract) + hi[m].scale(fract)).norm()).collect();
            let mut sym = 0;
            for m in 1..M {
                if tmax[m] > tmax[sym] {
                    sym = m;
                }
            }
            bits.push((sym >> 1) as u8 & 1);
            bits.push(sym as u8 & 1);
            sq += tmax[sym];
            mean += tmax[sym].sqrt();
        }
        mean /= NSYM as f64;
        let std = (sq / NSYM as f64 - mean * mean).max(0.0).sqrt();
        let ebno = -6.0 + 20.0 * ((1e-6 + mean) / (1e-6 + std)).log10();
        self.snr = 0.5 * self.snr + 0.5 * ebno;
        bits
    }
}

// ---------- golay23.c ----------
const GOLAY_POLY: u32 = 0xC75;

pub fn golay_syndrome(mut c: u32) -> u32 {
    for x in (0..=11).rev() {
        if c & ((1 << 11) << x) != 0 {
            c ^= GOLAY_POLY << x;
        }
    }
    c
}

/// golay23_init's decoding table: the error pattern (up to 3 bits) of each syndrome.
fn golay_table() -> &'static [u32] {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = vec![0u32; 2048];
        for x in 0..23 {
            t[golay_syndrome(1 << x) as usize] = 1 << x;
        }
        for x in 0..22 {
            for y in x + 1..23 {
                let d = (1 << x) | (1 << y);
                t[golay_syndrome(d) as usize] = d;
            }
        }
        for x in 0..21 {
            for y in x + 1..22 {
                for z in y + 1..23 {
                    let d = (1 << x) | (1 << y) | (1 << z);
                    t[golay_syndrome(d) as usize] = d;
                }
            }
        }
        t
    })
}

/// golay23_decode: the corrected codeword (message in bits 22..11).
pub fn golay_decode(c: u32) -> u32 {
    let c = c & 0x7F_FFFF;
    c ^ golay_table()[golay_syndrome(c) as usize]
}

// ---------- horus_l2.c ----------
pub fn num_tx_bytes(payload: usize) -> usize {
    let bits = payload * 8;
    (16 + bits + bits.div_ceil(12) * 11).div_ceil(8)
}

/// The 16-bit additive scrambler (its own inverse), restarted every frame.
pub fn scramble(d: &mut [u8]) {
    let mut s: u16 = 0x4a80;
    for i in 0..d.len() * 8 {
        let out = ((s & 2) >> 1) ^ (s & 1);
        let (byte, sh) = (i / 8, i % 8);
        d[byte] ^= (out as u8) << sh;
        s >>= 1;
        s |= out << 14;
    }
}

fn is_prime(x: u32) -> bool {
    (2..x).all(|i| x % i != 0)
}

/// The algebraic interleaver (Xie et al.), b = 337 for v1 and 389 for v2; `dir` true de-interleaves.
pub fn interleave(d: &mut [u8], dir: bool) {
    let nbits = (d.len() * 8) as u32;
    let b = match d.len() {
        43 => 337,
        63 => 389,
        _ => {
            let mut b = (nbits as f64 / 1.62).floor() as u32 + 1;
            while !is_prime(b) {
                b += 1;
            }
            b
        }
    };
    let mut out = vec![0u8; d.len()];
    for n in 0..nbits {
        let (mut i, mut j) = (n, (b * n) % nbits);
        if dir {
            std::mem::swap(&mut i, &mut j);
        }
        let bit = (d[i as usize / 8] >> (i % 8)) & 1;
        out[j as usize / 8] |= bit << (j % 8);
    }
    d.copy_from_slice(&out);
}

/// horus_l2_decode_rx_packet: a received frame ("$$" first) → its payload, Golay-corrected.
pub fn l2_decode(rx: &[u8], n: usize) -> Vec<u8> {
    let ntx = num_tx_bytes(n);
    let mut rx = rx[..ntx.min(rx.len())].to_vec();
    rx.resize(ntx, 0);
    scramble(&mut rx[2..]);
    interleave(&mut rx[2..], true);
    // payload bits, then the parity bits from the bytes after it, both MSB first
    let data_bit = |k: usize| (rx[2 + k / 8] as u32 >> (7 - k % 8)) & 1;
    let parity_bit = |k: usize| (rx.get(2 + n + k / 8).copied().unwrap_or(0) as u32 >> (7 - k % 8)) & 1;
    let nbits = n * 8;
    let (mut bits, mut k, mut np) = (Vec::with_capacity(nbits), 0, 0);
    while k < nbits {
        let take = (nbits - k).min(12);
        let data = (0..take).fold(0u32, |v, i| v << 1 | data_bit(k + i));
        let gp = (0..11).fold(0u32, |v, i| v << 1 | parity_bit(np + i));
        np += 11;
        // the last, partial codeword carries its bits shifted left by one (as horus_l2 encodes it)
        let sh = if take == 12 { 0 } else { 1 };
        let d = golay_decode((data << sh) << 11 | gp) >> 11 >> sh;
        bits.extend((0..take).rev().map(|i| (d >> i) as u8 & 1));
        k += take;
    }
    bits.chunks(8).map(|b| b.iter().fold(0u8, |v, &x| v << 1 | x)).collect()
}

/// CRC16-CCITT (0x1021, initial 0xFFFF), as horus_l2_gen_crc16.
pub fn crc16(d: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in d {
        let mut x = ((crc >> 8) as u8) ^ b;
        x ^= x >> 4;
        crc = (crc << 8) ^ ((x as u16) << 12) ^ ((x as u16) << 5) ^ x as u16;
    }
    crc
}

/// A payload whose trailing CRC matches → its message record and position.
fn records(p: &[u8], snr: f64, hz: &[f64; M]) -> Option<(Value, Option<Value>)> {
    let n = p.len();
    if crc16(&p[..n - 2]) != u16::from_le_bytes([p[n - 2], p[n - 1]]) {
        return None;
    }
    let u16le = |i: usize| u16::from_le_bytes([p[i], p[i + 1]]);
    let f32le = |i: usize| f32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]]) as f64;
    // v1: <BH3sffHBBbBH; v2: <HH3sffHBBbB9sH
    let (v, id, o) = if n == 22 { (1, p[0] as u16, 1) } else { (2, u16le(0), 2) };
    let (lat, lon, alt) = (f32le(o + 5), f32le(o + 9), u16le(o + 13));
    let mut f = json!({
        "version": v, "payload_id": id, "sequence": u16le(o), "time": format!("{:02}:{:02}:{:02}", p[o + 2], p[o + 3], p[o + 4]),
        "lat": lat, "lon": lon, "alt_m": alt, "speed_kmh": p[o + 15], "sats": p[o + 16], "temp_c": p[o + 17] as i8,
        "batt_v": (5.0 * p[o + 18] as f64 / 255.0 * 100.0).round() / 100.0, "snr_db": (snr * 10.0).round() / 10.0,
        "tones_hz": hz.map(|h| h.round()),
    });
    if v == 2 {
        f["custom"] = json!(p[21..30].iter().map(|b| format!("{b:02X}")).collect::<String>());
    }
    let key = id.to_string();
    let ok = lat.is_finite() && lon.is_finite() && lat.abs() <= 90.0 && lon.abs() <= 180.0 && (lat, lon) != (0.0, 0.0);
    let pos = ok.then(|| {
        json!({ "id": format!("horus-{id}"), "kind": "sonde", "lat": lat, "lon": lon, "alt_m": alt, "speed": p[o + 15] as f64 / 3.6, "label": format!("Horus {id}"), "icon": "sonde" })
    });
    Some((json!({ "schema": "horus.packet", "key": key, "ttl_s": 600, "fields": f }), pos))
}

const UW: u16 = 0x2424; // "$$"
const V1_BITS: usize = 8 * 45; // HORUS_BINARY_V1_NUM_CODED_BITS (padded to whole bytes)
const V2_BITS: usize = 8 * 65;

struct Rx {
    rs: Resampler,
    a: Vec<f32>,
    x: Vec<f32>,
    fsk: Fsk,
    bits: Vec<u8>,
    /// Absolute index of bits[0], and where the unique-word search goes on from.
    base: usize,
    searched: usize,
    /// Unique words found: absolute bit index, v1 tried.
    uw: Vec<(usize, bool)>,
}

#[derive(Default)]
pub struct Horus {
    rx: Option<Rx>,
    out: Vec<(String, Value)>,
}

impl Rx {
    fn new(rate: f64) -> Self {
        Rx { rs: Resampler::new(rate, FS as f64, 7000.0), a: vec![], x: vec![], fsk: Fsk::new(), bits: vec![], base: 0, searched: 0, uw: vec![] }
    }

    fn bytes(&self, at: usize, nbits: usize) -> Vec<u8> {
        self.bits[at - self.base..at - self.base + nbits].chunks(8).map(|b| b.iter().fold(0u8, |v, &x| v << 1 | x)).collect()
    }

    fn packets(&mut self, out: &mut Vec<(String, Value)>) {
        let end = self.base + self.bits.len();
        // horus_find_uw: up to one bit error in the 16
        let mut at = self.searched.max(self.base);
        while at + 16 <= end {
            let w = self.bits[at - self.base..at - self.base + 16].iter().fold(0u16, |v, &b| v << 1 | b as u16);
            if (w ^ UW).count_ones() <= 1 {
                self.uw.push((at, false));
            }
            at += 1;
        }
        self.searched = at;
        let mut i = 0;
        while i < self.uw.len() {
            let (p, v1_tried) = self.uw[i];
            let mut done = None;
            if !v1_tried && end >= p + V1_BITS {
                self.uw[i].1 = true;
                let pl = l2_decode(&self.bytes(p, V1_BITS), 22);
                if let Some(r) = records(&pl, self.fsk.snr, &self.fsk.f_est) {
                    done = Some((r, V1_BITS));
                }
            }
            if done.is_none() && end >= p + V2_BITS {
                let pl = l2_decode(&self.bytes(p, V2_BITS), 32);
                match records(&pl, self.fsk.snr, &self.fsk.f_est) {
                    Some(r) => done = Some((r, V2_BITS)),
                    None => {
                        self.uw.remove(i);
                        continue;
                    }
                }
            }
            match done {
                Some(((msg, pos), len)) => {
                    out.push(("out".into(), msg));
                    if let Some(pos) = pos {
                        out.push(("pos".into(), pos));
                    }
                    // a packet found clears the unique words inside it
                    self.uw.retain(|u| u.0 < p || u.0 >= p + len);
                }
                None => i += 1,
            }
        }
        let keep = self.uw.iter().map(|u| u.0).min().unwrap_or(end).min(self.searched).saturating_sub(self.base);
        self.bits.drain(..keep);
        self.base += keep;
    }
}

impl Node for Horus {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if !(meta.rate >= 4000.0) {
            return;
        }
        if self.rx.as_ref().is_none_or(|r| r.rs.rate != meta.rate) {
            self.rx = Some(Rx::new(meta.rate));
        }
        let r = self.rx.as_mut().unwrap();
        r.a.clear();
        r.rs.run(x, &mut r.a);
        r.x.extend_from_slice(&r.a);
        while r.x.len() >= r.fsk.nin {
            let frame: Vec<C> = r.x[..r.fsk.nin].iter().map(|&v| C::new(v as f64, 0.0)).collect();
            r.x.drain(..r.fsk.nin);
            let b = r.fsk.demod(&frame);
            r.bits.extend(b);
            r.packets(&mut self.out);
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    /// horus_l2_encode_tx_packet with the interleaver and scrambler on: "$$", the payload, the Golay parity bits.
    fn l2_encode(payload: &[u8]) -> Vec<u8> {
        let n = payload.len();
        let mut out = vec![b'$', b'$'];
        out.extend_from_slice(payload);
        let (mut ingolay, mut ningolay, mut paritybyte, mut nparity) = (0u32, 0, 0u32, 0);
        let mut put = |gp: u32, out: &mut Vec<u8>| {
            for i in 0..11 {
                paritybyte |= (gp >> (10 - i)) & 1;
                nparity += 1;
                if nparity % 8 != 0 {
                    paritybyte <<= 1;
                } else {
                    out.push(paritybyte as u8);
                    paritybyte = 0;
                }
            }
        };
        for k in 0..n * 8 {
            ingolay |= (payload[k / 8] as u32 >> (7 - k % 8)) & 1;
            ningolay += 1;
            if ningolay % 12 != 0 {
                ingolay <<= 1;
            } else {
                put(golay_syndrome(ingolay << 11), &mut out);
                ingolay = 0;
            }
        }
        if ningolay % 12 != 0 {
            put(golay_syndrome((ingolay >> 1) << 12), &mut out);
        }
        if nparity % 8 != 0 {
            out.push((paritybyte << (7 - nparity % 8)) as u8);
        }
        assert_eq!(out.len(), num_tx_bytes(n));
        interleave(&mut out[2..], false);
        scramble(&mut out[2..]);
        out
    }

    fn v1(id: u8, seq: u16, lat: f32, lon: f32, alt: u16) -> Vec<u8> {
        let mut p = vec![id];
        p.extend(seq.to_le_bytes());
        p.extend([12, 34, 56]);
        p.extend(lat.to_le_bytes());
        p.extend(lon.to_le_bytes());
        p.extend(alt.to_le_bytes());
        p.extend([42, 9, (-12i8) as u8, 153]);
        let c = crc16(&p);
        p.extend(c.to_le_bytes());
        p
    }

    fn v2(id: u16, seq: u16, lat: f32, lon: f32, alt: u16) -> Vec<u8> {
        let mut p = id.to_le_bytes().to_vec();
        p.extend(seq.to_le_bytes());
        p.extend([1, 2, 3]);
        p.extend(lat.to_le_bytes());
        p.extend(lon.to_le_bytes());
        p.extend(alt.to_le_bytes());
        p.extend([10, 11, 25, 200]);
        p.extend([0xDE, 0xAD, 0xBE, 0xEF, 1, 2, 3, 4, 5]);
        let c = crc16(&p);
        p.extend(c.to_le_bytes());
        p
    }

    /// fsk_mod: 2 bits a symbol (MSB first) → tone f1 + sym·spacing, continuous phase; `drift` Hz/s; noise RMS `noise`.
    fn modulate(bytes: &[u8], rate: f64, f1: f64, spacing: f64, drift: f64, noise: f32, seed: u64) -> Vec<f32> {
        let bits: Vec<u8> = bytes.iter().flat_map(|b| (0..8).rev().map(move |k| (b >> k) & 1)).collect();
        let sps = rate / RS as f64;
        let (mut ph, mut out, mut rng) = (0.0f64, vec![], Rng(seed));
        for (k, s) in bits.chunks(2).enumerate() {
            let sym = (s[0] << 1 | s.get(1).copied().unwrap_or(0)) as f64;
            let n = ((k + 1) as f64 * sps) as usize - (k as f64 * sps) as usize;
            for _ in 0..n {
                let f = f1 + drift * out.len() as f64 / rate + sym * spacing;
                ph += 2.0 * PI * f / rate;
                out.push(0.5 * ph.cos() as f32 + noise * rng.gauss());
            }
        }
        out
    }

    fn run(audio: &[f32], rate: f64) -> Vec<(String, Value)> {
        let mut n = Horus::default();
        let mut r = vec![];
        for b in audio.chunks(9000) {
            n.push("in", b, Meta { rate, center: 0.0 });
            r.extend(n.take());
        }
        r
    }

    #[test]
    fn layer2_round_trip_corrects_errors() {
        for p in [v1(7, 1, 1.0, 2.0, 3), v2(256, 9, -34.5, 138.6, 12000)] {
            let mut f = l2_encode(&p);
            assert_eq!(&f[..2], b"$$");
            assert_eq!(l2_decode(&f, p.len()), p);
            // a burst of 6 bit errors after the unique word: spread by the interleaver, each codeword corrects 3
            for b in 40..46 {
                f[b / 8] ^= 1 << (b % 8);
            }
            assert_eq!(l2_decode(&f, p.len()), p);
        }
    }

    #[test]
    fn v1_and_v2_packets_from_noisy_drifting_audio() {
        let mut rng = Rng(21);
        let mut bytes: Vec<u8> = (0..60).map(|_| (rng.next() * 256.0) as u8).collect();
        let pk = [l2_encode(&v1(1, 100, -34.9, 138.6, 1234)), l2_encode(&v2(512, 7, 52.25, -0.125, 30500)), l2_encode(&v1(1, 101, -34.91, 138.61, 1300))];
        for p in &pk {
            bytes.extend(p);
            bytes.extend((0..25).map(|_| (rng.next() * 256.0) as u8));
        }
        for (rate, f1, spacing, drift) in [(48000.0, 1210.0, 270.0, 0.5), (16000.0, 830.0, 244.0, -0.3), (44100.0, 2025.0, 100.0, 0.2)] {
            let r = run(&modulate(&bytes, rate, f1, spacing, drift, 0.6, 2), rate);
            let msgs: Vec<&Value> = r.iter().filter(|r| r.0 == "out").map(|r| &r.1["fields"]).collect();
            assert_eq!(msgs.len(), 3, "{rate}: {r:?}");
            assert_eq!(msgs[0]["version"], 1);
            assert_eq!(msgs[0]["sequence"], 100);
            assert_eq!(msgs[0]["alt_m"], 1234);
            assert_eq!(msgs[0]["temp_c"], -12);
            assert_eq!(msgs[0]["time"], "12:34:56");
            assert_eq!(msgs[1]["version"], 2);
            assert_eq!(msgs[1]["payload_id"], 512);
            assert_eq!(msgs[1]["custom"], "DEADBEEF0102030405");
            assert!((msgs[1]["lat"].as_f64().unwrap() - 52.25).abs() < 1e-6);
            let pos: Vec<&Value> = r.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
            assert_eq!(pos.len(), 3);
            assert_eq!(pos[1]["id"], "horus-512");
            assert_eq!(pos[1]["alt_m"], 30500);
        }
    }

    #[test]
    fn noise_finds_no_packets() {
        let mut rng = Rng(4);
        let x: Vec<f32> = (0..16000 * 30).map(|_| rng.gauss()).collect();
        assert!(run(&x, 16000.0).is_empty());
    }
}
