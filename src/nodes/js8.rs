//! dec.js8: JS8 (JS8Call's keyboard chat on FT8-style framing) from USB audio, one speed per node, each period on the
//! UTC clock.
//!
//! Ported from JS8Call (https://github.com/js8call/js8call): JS8.cpp (syncjs8, js8_downsample, syncjs8d, js8dec, the
//! decode loop and the table of submodes), JS8.hpp (Costas arrays), commons.h and JS8Submode.cpp (symbol lengths,
//! periods, start delays), lib/js8/genjs8.f90 (frame and tone map), lib/ft8/ldpc_174_87_params.f90 and
//! lib/ft8/bpdecode174.f90 (the code tables in js8_tables.rs), lib/ft8/chkcrc12a.f90 and crc12.cpp (CRC-12),
//! varicode.cpp and decodedtext.cpp (frame types; callsign, grid and command packing; Huffman text).
//!
//! JS8Call: (C) 2018 Jordan Sherer, KN4CRD. JS8.cpp: (C) 2025 Allan Bazinet, W6BAZ. Built on WSJT-X: Copyright (C)
//! 2001-2018 Joseph H Taylor, Jr, K1JT, and the WSJT Development Group. This program is free software: you can
//! redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software
//! Foundation, either version 3 of the License, or (at your option) any later version.
//!
//! Changes: one pass, without subtracting decoded signals (JS8Call: up to three); belief propagation only, like
//! JS8.cpp; S/N from the symbol powers; the fine frequency search scales with the tone spacing. Text JS8Call packs with
//! its JSC dictionary (262 144 words: most free text, and all of it outside Normal speed) is shown as "…": the
//! dictionary is not in the pack.
use super::wsjt::{bits_of, c, crc_bits, db, normalize, num, smooth, Fft, Ldpc, Slots, C, FS};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::f64::consts::PI;
use std::sync::OnceLock;

include!("js8_tables.rs");

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Js8::new(&MODES[0])) };

const MANIFEST: &str = r#"{"kind": "dec.js8", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "JS8",
  "help": "JS8Call frames (heartbeats, CQs, directed commands, Huffman text) from USB audio, each period on the UTC clock. Needs the clock right to 1 s",
  "icon": "radio-tower", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}],
  "params": [{"id": "speed", "type": "enum", "name": "Speed", "default": "normal", "options": [{"id": "slow", "name": "Slow"}, {"id": "normal", "name": "Normal"}, {"id": "fast", "name": "Fast"}, {"id": "turbo", "name": "Turbo"}, {"id": "ultra", "name": "Ultra"}]}],
  "requires": {"tx": "never"}, "cost": "medium", "aliases": ["js8", "js8call", "chat", "ft8"]}"#;

/// A JS8 submode (JS8.cpp ModeA…ModeI).
pub struct Mode {
    id: &'static str,
    nsps: usize,
    period: usize,
    /// samples per symbol after the per-candidate downsampling
    nds: usize,
    /// lags searched each side of the start delay, in quarter symbols
    jz: i64,
    /// the transmitter's start delay (s)
    astart: f64,
    /// candidates closer than az·baud Hz are one
    az: f64,
    costas: [[usize; 7]; 3],
}

const ORIGINAL: [[usize; 7]; 3] = [[4, 2, 5, 6, 1, 3, 0]; 3];
const MODIFIED: [[usize; 7]; 3] = [[0, 6, 2, 3, 5, 4, 1], [1, 5, 0, 2, 3, 6, 4], [2, 5, 0, 6, 4, 1, 3]];
#[rustfmt::skip]
pub static MODES: [Mode; 5] = [
    Mode { id: "normal", nsps: 1920, period: 15, nds: 32, jz: 62, astart: 0.5, az: 0.64, costas: ORIGINAL },
    Mode { id: "fast", nsps: 1200, period: 10, nds: 20, jz: 144, astart: 0.2, az: 0.8, costas: MODIFIED },
    Mode { id: "turbo", nsps: 600, period: 6, nds: 12, jz: 172, astart: 0.1, az: 0.6, costas: MODIFIED },
    Mode { id: "slow", nsps: 3840, period: 30, nds: 32, jz: 32, astart: 0.5, az: 0.64, costas: MODIFIED },
    Mode { id: "ultra", nsps: 384, period: 4, nds: 12, jz: 250, astart: 0.1, az: 0.64, costas: MODIFIED },
];

const NN: usize = 79;
const POLY12: u32 = 0xc06;
/// tone-0 frequencies searched (Hz)
const FMIN: f64 = 100.0;
const FMAX: f64 = 3000.0;

pub struct Js8 {
    mode: &'static Mode,
    slots: Slots,
    out: Vec<(String, Value)>,
}

impl Js8 {
    pub fn new(mode: &'static Mode) -> Js8 {
        Js8 { mode, slots: Slots::new(mode.period as f64, mode.period as f64 / 10.0), out: vec![] }
    }
}

impl Node for Js8 {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        let (mode, out) = (self.mode, &mut self.out);
        self.slots.push(x, meta, &mut |buf, at| {
            for d in decode(buf, mode) {
                out.push(("out".into(), d.record(at)));
            }
        });
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        if id == "speed" {
            let m = v.as_str().and_then(|s| MODES.iter().find(|m| m.id == s)).unwrap_or(&MODES[0]);
            if m.id != self.mode.id {
                *self = Js8::new(m);
            }
        }
    }
    fn clock(&mut self, ms: f64) {
        self.slots.clock(ms);
    }
}

fn ldpc() -> &'static Ldpc {
    static L: OnceLock<Ldpc> = OnceLock::new();
    L.get_or_init(|| Ldpc::new(174, 87, &L87_NM, &L87_GEN))
}

fn crc12(m: &[u8]) -> u64 {
    // crc12.cpp over the 75 bits and i3 padded to 11 bytes, xor 42 (genjs8.f90)
    (crc_bits(&[&m[..75], &[0]].concat(), POLY12, 12) ^ 42) as u64
}

/// genjs8: 72 frame bits and the 3 flag bits → 79 tones (Costas, 29 data symbols, Costas, 29, Costas).
pub fn tones(m: &Mode, frame: &[u8], i3: u64) -> Vec<usize> {
    let mut msg = frame[..72].to_vec();
    msg.extend(bits_of(i3, 3));
    msg.extend(bits_of(crc12(&msg), 12));
    let cw = ldpc().encode(&msg);
    let mut tx = [0u8; 174];
    for (j, &t) in L87_TX.iter().enumerate() {
        tx[t as usize] = cw[j];
    }
    let data = |a: usize| (a..a + 29).map(|j| 4 * tx[3 * j] as usize + 2 * tx[3 * j + 1] as usize + tx[3 * j + 2] as usize);
    let mut t = m.costas[0].to_vec();
    t.extend(data(0));
    t.extend(m.costas[1]);
    t.extend(data(29));
    t.extend(m.costas[2]);
    t
}

pub struct Decode {
    frame: Frame,
    i3: u64,
    snr: i32,
    dt: f64,
    freq: f64,
}

impl Decode {
    /// A `messages` record like Antennaut's FT8 ones; `at` = the slot's start. `first`/`last` mark the frames of one
    /// message.
    fn record(&self, at: f64) -> Value {
        let f = &self.frame;
        let text = f.text.trim().to_string();
        let key = if f.de.is_empty() { text.clone() } else { f.de.clone() };
        json!({ "schema": "js8", "key": key, "at": at, "fields": {
            "text": text, "cq": f.cq, "to": f.to, "de": f.de, "extra": "", "grid": f.grid,
            "first": self.i3 & 1 != 0, "last": self.i3 & 2 != 0,
            "snr": self.snr, "dt": (self.dt * 10.0).round() / 10.0, "freq": self.freq.round() }, "ttl_s": 300 })
    }
}

/// Nuttall window (lib/nuttal_window.f90).
fn nuttall(n: usize) -> Vec<f64> {
    (0..n)
        .map(|i| {
            let x = 2.0 * PI * i as f64 / n as f64;
            0.3635819 - 0.4891775 * x.cos() + 0.1365995 * (2.0 * x).cos() - 0.0106411 * (3.0 * x).cos()
        })
        .collect()
}

/// One slot of 12 kHz audio from its start → the frames in it.
pub fn decode(x: &[f32], m: &Mode) -> Vec<Decode> {
    let (nsps, nds) = (m.nsps, m.nds);
    let (nstep, nfft1) = (nsps / 4, 2 * nsps);
    let baud = FS / nsps as f64;
    let df = baud / 2.0;
    if x.len() < nfft1 + nstep || x.iter().any(|v| !v.is_finite()) {
        return vec![];
    }
    // syncjs8: spectra two symbols long, a quarter symbol apart
    let ib = (FMAX / df).round() as usize;
    let ia = (FMIN / df).round() as usize;
    let nb = ib + 15;
    let ncol = (x.len() - nfft1) / nstep + 1;
    let win = nuttall(nfft1);
    let fft = Fft::new(nfft1);
    let mut s = vec![0f32; ncol * nb];
    let mut buf = vec![C::default(); nfft1];
    for col in 0..ncol {
        for (i, b) in buf.iter_mut().enumerate() {
            *b = c(x[col * nstep + i] as f64 * win[i], 0.0);
        }
        fft.run(&mut buf, false);
        for i in 0..nb {
            s[col * nb + i] = buf[i].norm() as f32;
        }
    }
    // all 7 tones of a Costas symbol at each bin
    let mut tot = vec![0f32; ncol * nb];
    for col in 0..ncol {
        for i in 0..nb - 14 {
            tot[col * nb + i] = (0..7).map(|k| s[col * nb + i + 2 * k]).sum();
        }
    }
    let jstrt = (m.astart / (nstep as f64 / FS)).round() as i64;
    let mut red: Vec<(f32, i64, usize)> = vec![];
    for i in ia..=ib {
        let mut best = (f32::NEG_INFINITY, 0);
        for l in jstrt - m.jz..=jstrt + m.jz {
            // symbol n of a signal starting at l quarter symbols is centred in the spectrum l + 4n - 2
            let (mut t, mut t0) = ([0f32; 3], [0f32; 3]);
            for p in 0..3 {
                for n in 0..7 {
                    let col = l - 2 + 4 * (n + 36 * p) as i64;
                    if col >= 0 && (col as usize) < ncol {
                        let r = col as usize * nb + i;
                        t[p] += s[r + 2 * m.costas[p][n]];
                        t0[p] += tot[r];
                    }
                }
            }
            let f = |a: usize, b: usize| {
                let (tx, t0) = (t[a..=b].iter().sum::<f32>(), t0[a..=b].iter().sum::<f32>());
                tx / ((t0 - tx) / 6.0)
            };
            let v = f(0, 2).max(f(0, 1)).max(f(1, 2));
            if v.is_finite() && v > best.0 {
                best = (v, l);
            }
        }
        if best.0.is_finite() {
            red.push((best.0, best.1, i));
        }
    }
    if red.len() < 3 {
        return vec![];
    }
    red.sort_by(|a, b| a.0.total_cmp(&b.0));
    let base = red[red.len() * 4 / 10].0;
    if !(base > 0.0) {
        return vec![];
    }
    let mut cands: Vec<(f64, i64)> = vec![];
    for &(v, l, i) in red.iter().rev() {
        if v / base < 1.5 || cands.len() >= 300 {
            break;
        }
        let f = i as f64 * df;
        if cands.iter().all(|c| (c.0 - f).abs() > m.az * baud) {
            cands.push((f, l));
        }
    }
    if cands.is_empty() {
        return vec![];
    }
    // js8_downsample: one FFT of the slot; each candidate takes 10 tone spacings of it back to the time domain
    let mf = smooth(x.len().div_ceil(nsps));
    let (nd1, nd2) = (nsps * mf, nds * mf);
    let mut big: Vec<C> = (0..nd1).map(|i| c(x.get(i).map_or(0.0, |&v| v as f64), 0.0)).collect();
    Fft::new(nd1).run(&mut big, false);
    let fft2 = Fft::new(nd2);
    let taper: Vec<f64> = (0..=mf).map(|i| 0.5 * (1.0 + (i as f64 * PI / mf as f64).cos())).collect();
    let fs2 = baud * nds as f64;
    let csync: Vec<Vec<Vec<C>>> =
        m.costas.iter().map(|a| a.iter().map(|&t| (0..nds).map(|j| C::expj(2.0 * PI * (t * j) as f64 / nds as f64)).collect()).collect()).collect();
    let dft: Vec<Vec<C>> = (0..8).map(|t| (0..nds).map(|j| C::expj(-2.0 * PI * (t * j) as f64 / nds as f64)).collect()).collect();
    let mut out: Vec<Decode> = vec![];
    let mut seen: Vec<Vec<u8>> = vec![];
    for (f0, l) in cands {
        let fbin = FS / nd1 as f64;
        let i0 = (f0 / fbin).round() as usize;
        let lo = ((f0 - 1.5 * baud) / fbin).round().max(1.0) as usize;
        let hi = (((f0 + 8.5 * baud) / fbin).round() as usize).min(nd1 / 2);
        if hi <= lo + 2 * mf + 2 {
            continue;
        }
        let k = (hi + 1 - lo).min(nd2);
        let mut cd = vec![C::default(); nd2];
        cd[..k].copy_from_slice(&big[lo..lo + k]);
        for j in 0..=mf {
            cd[j] = cd[j].scale(taper[mf - j]);
            cd[k - 1 - mf + j] = cd[k - 1 - mf + j].scale(taper[j]);
        }
        cd.rotate_left(i0.saturating_sub(lo) % nd2);
        fft2.run(&mut cd, true);
        let sync = |cd: &[C], i0: i64, delf: f64| -> f64 {
            let tw: Vec<C> = (0..nds).map(|j| C::expj(2.0 * PI * delf * j as f64 / fs2)).collect();
            let mut sum = 0.0;
            for (p, a) in csync.iter().enumerate() {
                for (n, w) in a.iter().enumerate() {
                    let at = i0 + ((n + 36 * p) * nds) as i64;
                    if at >= 0 && at as usize + nds <= cd.len() {
                        let z = (0..nds).fold(C::default(), |z, j| z + cd[at as usize + j] * (w[j] * tw[j]).conj());
                        sum += z.norm();
                    }
                }
            }
            sum
        };
        // syncjs8d: time to a sample, then frequency
        let t0 = l * (nds / 4) as i64;
        let mut best = (f64::NEG_INFINITY, t0);
        for idt in t0 - nds as i64 / 2..=t0 + nds as i64 / 2 {
            let v = sync(&cd, idt, 0.0);
            if v > best.0 {
                best = (v, idt);
            }
        }
        let ibest = best.1;
        let step = (df / 10.0).max(0.5);
        let mut bf = (f64::NEG_INFINITY, 0.0);
        for ifr in -5..=5 {
            let d = ifr as f64 * step;
            let v = sync(&cd, ibest, d);
            if v > bf.0 {
                bf = (v, d);
            }
        }
        let rot = C::expj(-2.0 * PI * bf.1 / fs2);
        let mut w = C::new(1.0, 0.0);
        for v in cd.iter_mut() {
            w = w * rot;
            *v = *v * w;
        }
        let f1 = f0 + bf.1;
        // symbol spectra: |tone 0..7| per symbol
        let mut s2 = [[0f32; NN]; 8];
        for k in 0..NN {
            let at = ibest + (k * nds) as i64;
            if at >= 0 && at as usize + nds <= cd.len() {
                let seg = &cd[at as usize..at as usize + nds];
                for (t, d) in dft.iter().enumerate() {
                    s2[t][k] = seg.iter().zip(d).fold(C::default(), |z, (a, b)| z + *a * *b).abs() as f32;
                }
            }
        }
        let argmax = |k: usize| (0..8).max_by(|&a, &b| s2[a][k].total_cmp(&s2[b][k])).unwrap_or(0);
        let nsync = (0..3).map(|p| (0..7).filter(|&n| argmax(36 * p + n) == m.costas[p][n]).count()).sum::<usize>();
        if nsync <= 6 {
            continue;
        }
        let Some((msg, hard)) = bits(&s2) else { continue };
        let frame = msg[..72].to_vec();
        if seen.contains(&msg) {
            continue;
        }
        seen.push(msg.clone());
        // 1 − hard/60 below 0.17 is JS8Call's low confidence
        if hard > 49 {
            continue;
        }
        let i3 = num(&msg[72..75]);
        let tn = tones(m, &frame, i3);
        let (mut xsig, mut xnoi) = (0f64, 0f64);
        for (k, &t) in tn.iter().enumerate() {
            xsig += (s2[t][k] as f64).powi(2);
            xnoi += (s2[(t + 4) % 7][k] as f64).powi(2);
        }
        let r = if xnoi > 0.0 { xsig / xnoi - 1.0 } else { 1e6 };
        let snr = (db(r.max(1e-3)) + db(baud / 2500.0)).round().clamp(-60.0, 60.0) as i32;
        out.push(Decode { frame: unpack(&frame, i3), i3, snr, dt: ibest as f64 / fs2 - m.astart, freq: f1 });
    }
    out
}

/// js8dec's bit metrics and four passes of belief propagation → the 87 message bits and the hard errors.
fn bits(s2: &[[f32; NN]; 8]) -> Option<(Vec<u8>, usize)> {
    let (mut l0, mut l1) = ([0f32; 174], [0f32; 174]);
    let met = |ps: [f32; 8]| {
        let mx = |set: [usize; 4]| set.iter().map(|&i| ps[i]).fold(f32::NEG_INFINITY, f32::max);
        [mx([4, 5, 6, 7]) - mx([0, 1, 2, 3]), mx([2, 3, 6, 7]) - mx([0, 1, 4, 5]), mx([1, 3, 5, 7]) - mx([0, 2, 4, 6])]
    };
    for (j, k) in (7..36).chain(43..72).enumerate() {
        let ps: [f32; 8] = std::array::from_fn(|t| s2[t][k]);
        l0[3 * j..3 * j + 3].copy_from_slice(&met(ps));
        l1[3 * j..3 * j + 3].copy_from_slice(&met(ps.map(|v| (v + 1e-32).ln())));
    }
    for l in [&mut l0, &mut l1] {
        normalize(l);
        l.iter_mut().for_each(|v| *v *= 2.83);
    }
    let ok = |m: &[u8]| m.len() >= 87 && crc12(m) == num(&m[75..87]);
    for pass in 0..4 {
        let mut llr = if pass == 1 { l1 } else { l0 };
        if pass >= 2 {
            llr[..24 * (pass - 1)].fill(0.0);
        }
        let li: Vec<f32> = L87_TX.iter().map(|&t| llr[t as usize]).collect();
        let Some(d) = ldpc().decode(&li, &[], 30, -1, 0, &ok) else { continue };
        if d.cw.iter().all(|&b| b == 0) {
            continue;
        }
        // bpdecode174's count: erased bits are not errors
        let hard = d.cw.iter().zip(&li).filter(|(&b, &l)| (2.0 * b as f32 - 1.0) * l < 0.0).count();
        if hard >= 60 || (pass >= 2 && hard > 39) || (pass == 3 && hard > 30) {
            continue;
        }
        return Some((d.cw[..87].to_vec(), hard));
    }
    None
}

// ---------- varicode.cpp: frames → text ----------
const AN: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /@";
const NBASECALL: u64 = 37 * 36 * 10 * 27 * 27 * 27;
const NBASEGRID: u64 = 180 * 180;
const NUSERGRID: u64 = NBASEGRID + 10;
const NMAXGRID: u64 = (1 << 15) - 1;
#[rustfmt::skip]
const GROUPS: [&str; 54] = ["<....>", "@ALLCALL", "@JS8NET", "@DX/NA", "@DX/SA", "@DX/EU", "@DX/AS", "@DX/AF", "@DX/OC",
    "@DX/AN", "@REGION/1", "@REGION/2", "@REGION/3", "@GROUP/0", "@GROUP/1", "@GROUP/2", "@GROUP/3", "@GROUP/4",
    "@GROUP/5", "@GROUP/6", "@GROUP/7", "@GROUP/8", "@GROUP/9", "@COMMAND", "@CONTROL", "@NET", "@NTS", "@RESERVE/0",
    "@RESERVE/1", "@RESERVE/2", "@RESERVE/3", "@RESERVE/4", "@APRSIS", "@RAGCHEW", "@JS8", "@EMCOMM", "@ARES", "@MARS",
    "@AMRRON", "@RACES", "@RAYNET", "@RADAR", "@SKYWARN", "@CQ", "@HB", "@QSO", "@QSOPARTY", "@CONTEST", "@FIELDDAY",
    "@SOTA", "@IOTA", "@POTA", "@QRP", "@QRO"];
/// directed_cmds by number (the first name in sort order where two share one)
#[rustfmt::skip]
const CMDS: [&str; 32] = [" SNR?", " DIT DIT", " NACK", " HEARING?", " GRID?", ">", " STATUS?", " STATUS", " HEARING",
    " MSG", " MSG TO:", " QUERY", " QUERY MSGS", " QUERY CALL", " ACK", " GRID", " INFO?", " INFO", " FB", " HW CPY?",
    " SK", " RR", " QSL?", " QSL", " CMD", " SNR", " NO", " YES", " 73", " HEARTBEAT SNR", " AGN?", " "];
const CQS: [&str; 8] = ["CQ CQ CQ", "CQ DX", "CQ QRP", "CQ CONTEST", "CQ FIELD", "CQ FD", "CQ CQ", "CQ"];
#[rustfmt::skip]
const HUFF: [(char, &str); 44] = [(' ', "01"), ('E', "100"), ('T', "1101"), ('A', "0011"), ('O', "11111"),
    ('I', "11100"), ('N', "10111"), ('S', "10100"), ('H', "00011"), ('R', "00000"), ('D', "111011"), ('L', "110011"),
    ('C', "110001"), ('U', "101101"), ('M', "101011"), ('W', "001011"), ('F', "001001"), ('G', "000101"),
    ('Y', "000011"), ('P', "1111011"), ('B', "1111001"), ('.', "1110100"), ('V', "1100101"), ('K', "1100100"),
    ('-', "1100001"), ('+', "1100000"), ('?', "1011001"), ('!', "1011000"), ('"', "1010101"), ('X', "1010100"),
    ('0', "0010101"), ('J', "0010100"), ('1', "0010001"), ('Q', "0010000"), ('2', "0001001"), ('Z', "0001000"),
    ('3', "0000101"), ('5', "0000100"), ('4', "11110101"), ('9', "11110100"), ('8', "11110001"), ('6', "11110000"),
    ('7', "11101011"), ('/', "11101010")];

#[derive(Debug, Default, PartialEq)]
pub struct Frame {
    pub text: String,
    pub de: String,
    pub to: String,
    pub grid: String,
    pub cq: bool,
}

fn an(i: u64) -> char {
    AN.get(i as usize).map_or('?', |&b| b as char)
}

fn unpack_callsign(v: u64, portable: bool) -> String {
    if v > NBASECALL && v <= NBASECALL + GROUPS.len() as u64 {
        return GROUPS[(v - NBASECALL - 1) as usize].into();
    }
    let mut w = [' '; 6];
    let mut v = v;
    for i in (3..6).rev() {
        w[i] = an(v % 27 + 10);
        v /= 27;
    }
    w[2] = an(v % 10);
    v /= 10;
    w[1] = an(v % 36);
    w[0] = an(v / 36);
    let mut s: String = w.iter().collect();
    if let Some(r) = s.strip_prefix("3D0") {
        s = format!("3DA0{r}");
    }
    if s.starts_with('Q') && s.as_bytes().get(1).is_some_and(|b| b.is_ascii_uppercase()) {
        s = format!("3X{}", &s[1..]);
    }
    if portable {
        s = format!("{}/P", s.trim());
    }
    s.trim().into()
}

fn unpack_alnum50(mut v: u64) -> String {
    let mut w = [' '; 11];
    for i in (0..11).rev() {
        w[i] = match i {
            3 | 7 => {
                let b = v % 2;
                v /= 2;
                if b == 1 { '/' } else { ' ' }
            }
            0 => an(v % 39),
            _ => {
                let b = v % 38;
                v /= 38;
                an(b)
            }
        };
    }
    w.iter().filter(|&&c| c != ' ').collect()
}

fn unpack_grid(v: u64) -> String {
    if v > NBASEGRID {
        return String::new();
    }
    // deg2grid on whole degrees: exact in integers (longitude positive to the west)
    let (dlat, mut dlong) = (v as i64 % 180 - 90, v as i64 / 180 * 2 - 178);
    if dlong < -180 {
        dlong += 360;
    }
    if dlong > 180 {
        dlong -= 360;
    }
    let (nlong, nlat) = (12 * (180 - dlong), 24 * (dlat + 90));
    let ch = |b: u8, n: i64| (b + n as u8) as char;
    format!("{}{}{}{}", ch(b'A', nlong / 240), ch(b'A', nlat / 240), ch(b'0', nlong % 240 / 24), ch(b'0', nlat % 240 / 24))
}

fn format_snr(snr: i64) -> String {
    match snr {
        -60..=-1 => format!("-{:02}", -snr),
        0..=60 => format!("+{snr:02}"),
        _ => String::new(),
    }
}

fn huff_decode(bits: &[u8]) -> String {
    let mut out = String::new();
    let mut at = 0;
    'next: while at < bits.len() {
        for (ch, code) in HUFF {
            let cb = code.as_bytes();
            if bits.len() - at >= cb.len() && cb.iter().zip(&bits[at..]).all(|(c, &b)| (c - b'0') == b) {
                out.push(ch);
                at += cb.len();
                continue 'next;
            }
        }
        break;
    }
    out
}

/// DecodedText's unpack strategies: data, heartbeat, compound, directed; otherwise the raw 12 characters.
pub fn unpack(b: &[u8], i3: u64) -> Frame {
    let flag = num(&b[..3]);
    let (v64, rem) = (num(&b[..64]), num(&b[64..72]));
    let text = |t: String| Frame { text: t, ..Frame::default() };
    if i3 & 4 != 0 || flag >= 6 {
        // JSC-compressed text: its dictionary is not in the pack
        return text("…".into());
    }
    if flag >= 4 {
        let r = &b[1..72];
        let n = r.iter().rposition(|&x| x == 0).unwrap_or(0);
        let t = huff_decode(if n == 0 { &r[1..] } else { &r[1..n] });
        if !t.is_empty() {
            return text(t);
        }
    }
    match flag {
        0..=2 => {
            let call = unpack_alnum50((v64 >> 11) & ((1 << 50) - 1));
            let n = ((v64 & 0x7ff) << 5) | (rem >> 3);
            let bits3 = (rem & 7) as usize;
            if flag == 0 {
                let alt = n & (1 << 15) != 0;
                let grid = unpack_grid(n & 0x7fff);
                let what = if alt { format!("@ALLCALL {}", CQS[bits3]) } else { "@HB HEARTBEAT".into() };
                let to = if alt { "@ALLCALL" } else { "@HB" };
                return Frame { text: format!("{call}: {what} {grid} "), to: to.into(), cq: alt, grid, de: call };
            }
            let mut f = Frame { de: call.clone(), ..Frame::default() };
            let mut extra = vec![];
            if n <= NBASEGRID {
                f.grid = unpack_grid(n);
            } else if (NUSERGRID..NMAXGRID).contains(&n) {
                let v = (n - NUSERGRID) as u8;
                let (cmd, num) = if v & 0x80 != 0 { (if v & 0x40 != 0 { 29 } else { 25 }, (v & 63) as i64) } else { ((v & 127) as usize, 0) };
                let name = CMDS.get(cmd).copied().unwrap_or("");
                extra.push(name.to_string());
                if cmd == 25 || cmd == 29 {
                    extra.push(format_snr(num - 31));
                }
            }
            f.text = if flag == 1 { format!("{call}: ") } else { format!("{call}{} ", extra.join(" ")) };
            f
        }
        3 => {
            let from = unpack_callsign((v64 >> 33) & ((1 << 28) - 1), rem >> 7 & 1 == 1);
            let to = unpack_callsign((v64 >> 5) & ((1 << 28) - 1), rem >> 6 & 1 == 1);
            let cmd = (v64 & 31) as usize;
            let mut parts = vec![CMDS[cmd].to_string()];
            let extra = (rem % 64) as i64;
            if extra != 0 {
                parts.push(if cmd == 25 || cmd == 29 { format_snr(extra - 31) } else { (extra - 31).to_string() });
            }
            Frame { text: format!("{from}: {to}{} ", parts.join(" ")), de: from, to, ..Frame::default() }
        }
        _ => {
            const A72: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+/?.";
            text(b[..72].chunks(6).map(|w| A72.get(num(w) as usize).map_or('?', |&c| c as char)).collect())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::wsjt::tx::fsk;
    use super::*;

    fn pack_call(s: &str) -> u64 {
        // packCallsign for a plain 6-character call (padded in front)
        let w: Vec<u64> = format!("{s:>6}").bytes().map(|b| AN.iter().position(|&a| a == b).unwrap() as u64).collect();
        ((((w[0] * 36 + w[1]) * 10 + w[2]) * 27 + w[3] - 10) * 27 + w[4] - 10) * 27 + w[5] - 10
    }
    fn pack_grid(g: &str) -> u64 {
        // packGrid: grid2deg of the square's centre, truncated
        let g = g.as_bytes();
        let dlong = 180.0 - 20.0 * (g[0] - b'A') as f64 - 2.0 * (g[2] - b'0') as f64 - 62.5 / 60.0;
        let dlat = -90.0 + 10.0 * (g[1] - b'A') as f64 + (g[3] - b'0') as f64 + 31.25 / 60.0;
        ((dlong as i64 + 180) / 2 * 180 + (dlat + 90.0) as i64) as u64
    }
    fn pack50(call: &str) -> u64 {
        let mut w = call.to_string();
        for at in [3, 7] {
            if w.len() > at && w.as_bytes()[at] != b'/' {
                w.insert(at, ' ');
            }
        }
        let w = format!("{w:<11}");
        w.bytes().enumerate().fold(0, |v, (i, b)| match i {
            3 | 7 => v * 2 + (b == b'/') as u64,
            _ => v * 38 + AN.iter().position(|&a| a == b).unwrap() as u64,
        })
    }
    fn directed(from: &str, to: &str, cmd: u64, extra: u64) -> Vec<u8> {
        let mut b = bits_of(3, 3);
        b.extend(bits_of(pack_call(from), 28));
        b.extend(bits_of(pack_call(to), 28));
        b.extend(bits_of(cmd, 5));
        b.extend(bits_of(extra, 8));
        b
    }
    fn heartbeat(call: &str, grid: &str, cq: Option<u64>) -> Vec<u8> {
        let n = pack_grid(grid) | if cq.is_some() { 1 << 15 } else { 0 };
        let mut b = bits_of(0, 3);
        b.extend(bits_of(pack50(call), 50));
        b.extend(bits_of(n >> 5, 11));
        b.extend(bits_of(((n & 31) << 3) | cq.unwrap_or(0), 8));
        b
    }
    fn huff(text: &str) -> Vec<u8> {
        let mut b = vec![1, 0];
        for ch in text.chars() {
            let code = HUFF.iter().find(|h| h.0 == ch).unwrap().1;
            b.extend(code.bytes().map(|c| c - b'0'));
        }
        assert!(b.len() < 72);
        b.push(0);
        b.resize(72, 1);
        b
    }

    #[test]
    fn frames_unpack_as_js8call_shows_them() {
        let t = |b: Vec<u8>, i3| unpack(&b, i3).text.trim().to_string();
        assert_eq!(t(directed("KN4CRD", "OH8STN", 0, 0), 0), "KN4CRD: OH8STN SNR?");
        assert_eq!(t(directed("KN4CRD", "OH8STN", 25, 31 - 7), 0), "KN4CRD: OH8STN SNR -07");
        assert_eq!(t(directed("K1ABC", "W9XYZ", 31, 0), 1), "K1ABC: W9XYZ");
        assert_eq!(t(heartbeat("KN4CRD", "EM73", None), 0), "KN4CRD: @HB HEARTBEAT EM73");
        let cq = unpack(&heartbeat("EA4/K1ABC", "IN80", Some(1)), 0);
        assert_eq!((cq.text.trim(), cq.cq, cq.grid.as_str(), cq.de.as_str()), ("EA4/K1ABC: @ALLCALL CQ DX IN80", true, "IN80", "EA4/K1ABC"));
        assert_eq!(t(huff("HELLO 73"), 2), "HELLO 73");
        assert_eq!(t(huff("HELLO"), 4), "…");
        // every grid square survives packGrid → unpackGrid
        for g in ["AA00", "FN42", "JO65", "RR99", "IN80", "QF22"] {
            assert_eq!(unpack_grid(pack_grid(g)), g);
        }
        assert_eq!(unpack_callsign(NBASECALL + 2, false), "@ALLCALL");
    }

    fn signal(m: &Mode, frame: &[u8], i3: u64, f0: f64, dt: f64, drift: f64, snr: Option<f64>, seed: u64) -> Vec<f32> {
        let t: Vec<u32> = tones(m, frame, i3).iter().map(|&v| v as u32).collect();
        let baud = FS / m.nsps as f64;
        fsk(&t, m.nsps, baud, f0, m.astart + dt, m.period as f64, drift, snr, seed)
    }

    #[test]
    fn normal_through_noise_offset_and_drift() {
        let m = &MODES[0];
        let mut a = signal(m, &directed("KN4CRD", "OH8STN", 0, 0), 0, 1234.5, 0.3, 0.5, Some(-17.0), 3);
        // two more stations in the same slot, as strong
        for (i, (f, s)) in [(600.0, heartbeat("K1ABC", "FN42", Some(7))), (2100.0, huff("TNX FER QSO"))].into_iter().enumerate() {
            let b = signal(m, &s, 3, f, -0.4 + i as f64, 0.0, None, 0);
            a.iter_mut().zip(b).for_each(|(x, y)| *x += y);
        }
        let mut d: Vec<(String, i32, f64, f64)> = decode(&a, m).into_iter().map(|d| (d.frame.text.trim().to_string(), d.snr, d.dt, d.freq)).collect();
        d.sort_by(|a, b| a.3.total_cmp(&b.3));
        assert_eq!(d.len(), 3, "{d:?}");
        assert_eq!(d[0].0, "K1ABC: @ALLCALL CQ FN42");
        assert_eq!(d[1].0, "KN4CRD: OH8STN SNR?");
        assert_eq!(d[2].0, "TNX FER QSO");
        assert!((d[1].1 + 17).abs() <= 3 && (d[1].2 - 0.3).abs() < 0.06 && (d[1].3 - 1234.5).abs() < 1.5, "{d:?}");
    }

    #[test]
    fn ultra_at_48k_through_the_node() {
        let m = &MODES[4];
        let a = signal(m, &heartbeat("OH8STN", "KP20", None), 0, 1500.0, 0.2, 1.0, Some(-10.0), 5);
        let mut a48: Vec<f32> = (0..a.len() * 4).map(|i| a[i / 4]).collect();
        a48.resize(a48.len() + 48000, 0.0);
        let mut n = Js8::new(&MODES[0]);
        n.param("speed", &json!("ultra"));
        let mut t = 1_700_000_000_000.0 - 1_700_000_000_000.0 % 4000.0 + 4000.0;
        let mut recs = vec![];
        for b in a48.chunks(4800) {
            t += 100.0;
            n.clock(t);
            n.push("in", b, Meta { rate: 48000.0, center: 0.0 });
            recs.extend(n.take().into_iter().map(|r| r.1));
        }
        assert_eq!(recs.len(), 1, "{recs:?}");
        assert_eq!(recs[0]["fields"]["text"], "OH8STN: @HB HEARTBEAT KP20");
        assert_eq!(recs[0]["fields"]["de"], "OH8STN");
        assert_eq!(recs[0]["schema"], "js8");
    }

    #[test]
    fn noise_alone_decodes_nothing() {
        for (i, m) in MODES.iter().enumerate() {
            let a = fsk(&[], m.nsps, 1.0, 1000.0, 0.0, m.period as f64, 0.0, Some(0.0), 11 + i as u64);
            assert!(decode(&a, m).is_empty(), "{}", m.id);
        }
    }
}
