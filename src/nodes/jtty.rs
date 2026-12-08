//! dec.jtty: JTTY, WSJT-X's asynchronous keyboard and contest mode (4-GFSK, 31.25 baud, 1.888 s frames).
//!
//! Ported from WSJT-X (https://sourceforge.net/projects/wsjt/, mirror https://github.com/WSJTX/wsjtx), tag
//! v3.3.0-beta11: lib/jtty/jtty_fec_mod.f90 (sync sequence), jtty_tbcc_code_profile.f90 (the K=10 1167/1545 code and
//! CRC-12 0x80F), tbcc.f90 (tbcc_encode, encode_crc12, tbcc_wava_fsk_decode), jtty_source_codec.f90
//! (unpack_jtty_atom, render_jtty_atom and their validity rules), jtty_mod.f90 (unpack_jtty), jtty_mdecode.f90 (how
//! frames join a message: one to three frame periods later within 0.1 s and 10 Hz + 3 Hz per missed frame, " ... " for
//! missed frames, 30 open messages); test vectors from jtty_source_encoding.txt. Callsigns and ARRL sections are
//! pack77.rs's (packjt77).
//!
//! WSJT-X: Copyright (C) 2001-2026 Joseph H Taylor, Jr, K1JT, and the WSJT Development Group. This program is free
//! software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by
//! the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
//!
//! The receiver is this pack's own, simpler than jtty_mdecode: a 1/8-symbol, 7.8 Hz spectrogram, the 13-symbol sync
//! searched over 200-2800 Hz, jtty_mdecode's sync gate (7 of 13 tones, 4.6 dB), the peak and its four neighbours (1/8
//! symbol, half a bin) tried in turn, tone amplitudes into tbcc.f90's WAVA decoder. Not ported: jtty_mdecode's list
//! Viterbi with block-coherent metrics, signal subtraction, retro sweeps and SNR. A message is shown once, when its EOM
//! frame arrives or three frame periods after its last frame.
use super::afsk::Resampler;
use super::pack77::{unpack28, Hashes, CSEC, MAX22, NTOKENS};
use super::wsjt::{bits_of, crc_bits, num, Fft, C, FS};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::collections::VecDeque;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Jtty::new(None)) };

const MANIFEST: &str = r#"{"kind": "dec.jtty", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "JTTY",
  "help": "JTTY keyboard and contest mode (WSJT-X 3.3 beta)", "icon": "text", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "text"}], "params": [],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["jtty", "wsjt", "contest"]}"#;

const NSPS: usize = 384; // 12000 / 31.25
const STEP: usize = 48; // a spectrogram column every 1/8 symbol
const SPB: usize = NSPS / STEP;
const NFFT: usize = 1536; // 7.8125 Hz bins: 4 per tone
const TB: usize = 4;
const B0: usize = 26; // lowest tone 203-2797 Hz
const B1: usize = 358;
const NB: usize = B1 + 3 * TB + 2;
const DATA_END: usize = SPB * 58; // the last data symbol's column, from the frame's first
const KEEP: usize = DATA_END + 8;
const IS13: [usize; 13] = [0, 2, 2, 3, 0, 0, 3, 2, 1, 3, 1, 2, 0];
const FRAME_S: f64 = (59 * NSPS) as f64 / FS;
const G0: u32 = 0o1167;
const G1: u32 = 0o1545;
const CRC12: u32 = 0x80F;
const SYNC_MIN: f32 = 1.7;
const SMIN: f32 = 2.884; // 4.6 dB
const MAX_CANDS: usize = 8;
const MAX_ACTIVE: usize = 30;
const ALPHABET: &[u8; 64] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ +-./?!\"#$%,&*()_'=[]{}<>|:;";
const B36: &[u8; 36] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const CONTROL: [&str; 18] = ["AGN?", "CALL?", "AGN CALL", "NR?", "AGN NR", "EXCH?", "STATE?", "SECTION?", "ZONE?", "GRID?", "RPRT?", "QSL TU", "TU", "QRZ?", "QSO B4", "WAIT", "NIL?", "OK?"];

/// The tone the code sends on entering `state` (newest bit last) from the state that held `dropped` (build_incoming_tones).
fn tone(dropped: usize, state: usize) -> usize {
    let reg = (state | dropped << 9) as u32;
    [0, 1, 3, 2][(2 * ((reg & G0).count_ones() & 1) + ((reg & G1).count_ones() & 1)) as usize]
}

/// tbcc_wava_fsk_decode with a list of one: two wrap-around Viterbi passes over the tone amplitudes, then the best
/// tail-biting path, kept if its reserved bit is zero and the CRC-12 passes; its 34 payload bits. (A list of four found
/// nothing more in the tests here and let four times as many noise frames through the CRC.)
fn wava(e: &[[f32; 4]; 46]) -> Option<Vec<u8>> {
    let mut prev = [0f32; 512];
    let mut tb = vec![[0u8; 512]; 46];
    for _ in 0..2 {
        for (t, row) in tb.iter_mut().enumerate() {
            let mut cur = [0f32; 512];
            for s in 0..512 {
                let (m0, m1) = (prev[s >> 1] + e[t][tone(0, s)], prev[s >> 1 | 256] + e[t][tone(1, s)]);
                (cur[s], row[s]) = if m0 > m1 { (m0, 0) } else { (m1, 1) };
            }
            prev = cur;
        }
    }
    let mut list: Vec<(f32, Vec<u8>)> = (0..512)
        .filter_map(|s| {
            let (mut cs, mut bits) = (s, vec![0u8; 46]);
            for t in (0..46).rev() {
                bits[t] = (cs & 1) as u8;
                cs = cs >> 1 | (tb[t][cs] as usize) << 8;
            }
            (cs == s).then_some((prev[s], bits))
        })
        .collect();
    list.sort_by(|a, b| b.0.total_cmp(&a.0));
    list.into_iter().take(1).find(|(_, b)| b[32] == 0 && crc_bits(b, CRC12, 12) == 0).map(|(_, mut b)| {
        b.truncate(34);
        b
    })
}

fn base36(mut v: u64, n: usize) -> String {
    let mut s = vec![b'0'; n];
    for c in s.iter_mut().rev() {
        *c = B36[(v % 36) as usize];
        v /= 36;
    }
    String::from_utf8(s).unwrap()
}

/// A 2- or 3-character base-36 token, None unless canonical.
fn token(n: u64, v: u64) -> Option<String> {
    (v < 36u64.pow(n as u32) && (n == 2 || v >= 36 * 36)).then(|| base36(v, n as usize))
}

/// render_number
fn number(kind: u64, v: u64) -> String {
    match kind {
        0 => format!("{v:03}"),
        1 | 2 | 5 => format!("{v:02}"),
        6 => format!("{v:04}"),
        _ => v.to_string(),
    }
}

/// unpack_jtty_atom and render_jtty_atom: one frame's 34 bits → (its text, TEXT5's spaces as '~'; whether TEXT5;
/// EOM), None if the source word is invalid.
pub fn atom(b: &[u8]) -> Option<(String, bool, bool)> {
    if b[32] != 0 || b[..32].iter().all(|&x| x == 0) {
        return None;
    }
    let v = |a: usize, n: usize| num(&b[a..a + n]);
    let full = |role: u64, s: String| if role == 1 { format!("599 {s}") } else { s };
    let i2 = v(30, 2);
    let text = match i2 {
        0 | 1 => {
            let (n28, n2) = (v(0, 28), v(28, 2));
            if i2 == 1 && n2 > 1 {
                return None;
            }
            // standard_call: a standard call that round-trips, no '/', not Q...
            let call = unpack28(n28, &Hashes::default()).filter(|c| n28 >= NTOKENS + MAX22 && c.bytes().all(|x| x.is_ascii_alphanumeric()) && !c.starts_with('Q'))?;
            match i2 * 4 + n2 {
                0 => format!("CQ {call} CQ"),
                1 => call,
                2 => format!("TU {call} CQ"),
                3 => format!("{call} TU"),
                4 => format!("{call} AGN?"),
                _ => format!("TU NOW {call}"),
            }
        }
        2 => match v(27, 3) {
            0 => {
                let (role, kind, value) = (v(0, 1), v(1, 4), v(5, 17));
                let ok = match kind {
                    1 => (1..=40).contains(&value),
                    2 => (1..=90).contains(&value),
                    6 => value <= 9999,
                    k => k <= 7,
                };
                if v(22, 5) != 0 || !ok {
                    return None;
                }
                full(role, number(kind, value))
            }
            1 => {
                if v(22, 5) != 0 || v(1, 4) > 4 {
                    return None;
                }
                full(v(0, 1), token(v(5, 1) + 2, v(6, 16))?)
            }
            2 if v(26, 1) == 0 => match v(0, 3) {
                0 => {
                    let zone = v(3, 6);
                    if !(1..=40).contains(&zone) {
                        return None;
                    }
                    format!("599 {zone:02} {}", token(v(9, 1) + 2, v(10, 16))?)
                }
                1 => {
                    let (count, class, section) = (v(3, 6), v(9, 3), v(12, 7));
                    if !(1..=32).contains(&count) || class > 5 || !(1..=86).contains(&section) || v(19, 7) != 0 {
                        return None;
                    }
                    format!("{count}{} {}", (b'A' + class as u8) as char, CSEC[section as usize - 1])
                }
                _ => return None,
            },
            3 => {
                let (role, serial, minute) = (v(0, 1), v(1, 14), v(15, 11));
                if v(26, 1) != 0 || minute > 1439 {
                    return None;
                }
                full(role, format!("{} {:02}{:02}", number(0, serial), minute / 60, minute % 60))
            }
            4 => match v(0, 4) {
                0 if v(11, 16) == 0 => CONTROL.get(v(4, 7) as usize)?.to_string(),
                1 if v(20, 7) == 0 => {
                    let g = v(5, 15);
                    if g >= 32400 {
                        return None;
                    }
                    let grid = format!("{}{}{}{}", (b'A' + (g / 1800) as u8) as char, (b'A' + (g / 100 % 18) as u8) as char, g / 10 % 10, g % 10);
                    full(v(4, 1), grid)
                }
                _ => return None,
            },
            _ => return None,
        },
        _ => (0..5).map(|i| match ALPHABET[v(6 * i, 6) as usize] {
            b' ' => '~',
            c => c as char,
        }).collect(),
    };
    Some((text, i2 == 3, b[33] == 1))
}

/// A message being received (jtty_mdecode's message_assembly).
struct Msg {
    t: f64,
    f: f64,
    text: String,
    sep: bool,
    frames: usize,
}

struct Jtty {
    rs: Option<(f64, Resampler)>,
    fft: Fft,
    x: Vec<f32>,
    x0: usize,
    spec: VecDeque<Vec<f32>>,
    c0: usize,
    next: usize,
    metric: VecDeque<Vec<f32>>,
    recent: Vec<(f64, f64, Vec<u8>)>,
    active: Vec<Msg>,
    out: Vec<(String, Value)>,
}

impl Jtty {
    fn new(rs: Option<(f64, Resampler)>) -> Self {
        Jtty { rs, fft: Fft::new(NFFT), x: vec![], x0: 0, spec: VecDeque::new(), c0: 0, next: 0, metric: VecDeque::new(), recent: vec![], active: vec![], out: vec![] }
    }

    /// The newest spectrogram column is in: the sync metric of the column a whole frame earlier, then the peaks of the
    /// column four before that, decoded.
    fn column(&mut self) {
        let n = self.next - 1;
        if n < DATA_END {
            return;
        }
        let mc = n - DATA_END;
        let m: Vec<f32> = (B0..=B1)
            .map(|b| {
                let (mut right, mut all) = (0f32, 0f32);
                for (i, &t) in IS13.iter().enumerate() {
                    let p = &self.spec[mc + SPB * i - self.c0];
                    right += p[b + TB * t];
                    all += p[b] + p[b + TB] + p[b + 2 * TB] + p[b + 3 * TB];
                }
                if all > 0.0 { 4.0 * right / all } else { 0.0 }
            })
            .collect();
        self.metric.push_back(m);
        if self.metric.len() > 9 {
            self.metric.pop_front();
        }
        if self.metric.len() < 9 {
            return;
        }
        let d = mc - 4;
        let mut cands: Vec<(f32, usize)> = (0..=B1 - B0)
            .filter_map(|j| {
                let v = self.metric[4][j];
                let (lo, hi) = (j.saturating_sub(2), (j + 2).min(B1 - B0));
                (v >= SYNC_MIN && self.metric.iter().all(|r| r[lo..=hi].iter().all(|&w| w <= v))).then_some((v, j))
            })
            .collect();
        cands.sort_by(|a, b| b.0.total_cmp(&a.0));
        for &(_, j) in cands.iter().take(MAX_CANDS) {
            // the peak, then 1/8 symbol and half a bin around it
            let found = [(0, 0), (-1, 0), (1, 0), (0, -1), (0, 1)].iter().find_map(|&(dc, db)| {
                let (c, b) = (d.checked_add_signed(dc)?, (B0 + j).checked_add_signed(db)?);
                if !self.gate(c, b) {
                    return None;
                }
                Some((c, b, wava(&self.energies(c, b))?))
            });
            if let Some((c, b, bits)) = found {
                self.frame(c as f64 * STEP as f64 / FS, b as f64 * FS / NFFT as f64, bits);
            }
        }
        let t = d as f64 * STEP as f64 / FS;
        for m in std::mem::take(&mut self.active) {
            if t - m.t > 3.0 * FRAME_S + 0.1 {
                self.emit(m, false);
            } else {
                self.active.push(m);
            }
        }
        self.recent.retain(|r| t - r.0 < 10.0);
    }

    /// jtty_mdecode's sync gate: more than 6 of the 13 sync tones strongest, and their power at least 4.6 dB (smin)
    /// over the mean of the other tones.
    fn gate(&self, c: usize, b: usize) -> bool {
        let (mut pt, mut pa, mut nsync) = (0f32, 0f32, 0);
        for (i, &t) in IS13.iter().enumerate() {
            let p = &self.spec[c + SPB * i - self.c0];
            let pw = [0, 1, 2, 3].map(|k| p[b + TB * k]);
            nsync += pw.iter().all(|&x| x <= pw[t]) as usize;
            pt += pw[t];
            pa += pw.iter().sum::<f32>();
        }
        nsync > 6 && pt >= SMIN * (pa - pt) / 3.0
    }

    /// The data symbols' tone amplitudes for a frame starting at column `c`, lowest tone at bin `b`, mean 1.
    fn energies(&self, c: usize, b: usize) -> [[f32; 4]; 46] {
        let mut e = [[0f32; 4]; 46];
        for (s, es) in e.iter_mut().enumerate() {
            let p = &self.spec[c + SPB * (13 + s) - self.c0];
            for (k, v) in es.iter_mut().enumerate() {
                *v = p[b + TB * k].sqrt();
            }
        }
        let mean = e.iter().flatten().sum::<f32>() / 184.0;
        e.iter_mut().flatten().for_each(|v| *v /= mean.max(f32::MIN_POSITIVE));
        e
    }

    /// A frame that passed the CRC at `t` s, lowest tone `f` Hz: its message continued or started.
    fn frame(&mut self, t: f64, f: f64, bits: Vec<u8>) {
        if self.recent.iter().any(|r| r.2 == bits && (r.0 - t).abs() < 0.1 && (r.1 - f).abs() < 12.0) {
            return;
        }
        let Some((text, text5, eom)) = atom(&bits) else { return };
        self.recent.push((t, f, bits));
        let gap = |m: &Msg| {
            let n = ((t - m.t) / FRAME_S).round();
            ((1.0..=3.0).contains(&n) && (t - m.t - n * FRAME_S).abs() < 0.1 && (f - m.f).abs() < 10.0 + 3.0 * (n - 1.0)).then_some(n)
        };
        let m = match self.active.iter().position(|m| gap(m).is_some()) {
            Some(i) => {
                let mut m = self.active.remove(i);
                if gap(&m) > Some(1.0) {
                    m.text = format!("{} ... {text}", m.text);
                } else if m.sep {
                    m.text = format!("{} {text}", m.text);
                } else {
                    m.text += &text;
                }
                (m.t, m.f, m.sep, m.frames) = (t, f, !text5, m.frames + 1);
                m
            }
            None => Msg { t, f, text, sep: !text5, frames: 1 },
        };
        if eom {
            self.emit(m, true);
        } else if self.active.len() < MAX_ACTIVE {
            self.active.push(m);
        }
    }

    fn emit(&mut self, m: Msg, eom: bool) {
        let mut text = m.text.replace('~', " ");
        text.truncate(80);
        self.out.push(("out".into(), json!({ "text": text.trim(), "hz": m.f.round(), "mode": "JTTY", "final": true, "eom": eom, "frames": m.frames })));
    }
}

impl Node for Jtty {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if !(meta.rate.is_finite() && meta.rate >= 1000.0) {
            return;
        }
        if self.rs.as_ref().is_none_or(|(r, _)| *r != meta.rate) {
            *self = Jtty::new(Some((meta.rate, Resampler::new(meta.rate, FS, 5000.0))));
        }
        let mut y = vec![];
        if let Some((_, rs)) = self.rs.as_mut() {
            rs.run(x, &mut y);
        }
        self.x.extend(y);
        let mut buf = vec![C::default(); NFFT];
        while self.next * STEP + NSPS <= self.x0 + self.x.len() {
            let a = self.next * STEP - self.x0;
            buf.iter_mut().for_each(|v| *v = C::default());
            for (v, &s) in buf.iter_mut().zip(&self.x[a..a + NSPS]) {
                v.re = s as f64;
            }
            self.fft.run(&mut buf, false);
            self.spec.push_back(buf[..NB].iter().map(|v| v.norm() as f32).collect());
            self.next += 1;
            self.column();
        }
        let used = self.next * STEP - self.x0;
        self.x.drain(..used);
        self.x0 += used;
        while self.spec.len() > KEEP {
            self.spec.pop_front();
            self.c0 += 1;
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

/// tbcc_encode: 34 payload bits → CRC-12 → tail-biting K=10 code → 46 Gray-coded tones.
pub fn encode(payload: &[u8]) -> Vec<usize> {
    let mut info = payload.to_vec();
    info.extend(bits_of(crc_bits(payload, CRC12, 12) as u64, 12));
    let mut state = info[37..].iter().fold(0usize, |s, &b| (s << 1 | b as usize) & 511);
    info.iter()
        .map(|&b| {
            let dropped = state >> 8;
            state = (state << 1 | b as usize) & 511;
            tone(dropped, state)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::wsjt::tx::fsk;

    /// jtty_source_encoding.txt's representative vectors.
    const VECTORS: [(u64, &str, bool); 10] = [
        (0x026F78D41, "CQ K1ABC CQ", true),
        (0x20007B008, "599 123", false),
        (0x20007B009, "599 123", true),
        (0x2001BA019, "599 CA", true),
        (0x00B790D29, "599 05 NWT", true),
        (0x082C58029, "1D EMA", true),
        (0x204E42D39, "599 156 1749", true),
        (0x000000049, "AGN?", true),
        (0x04A198049, "FN42", true),
        (0x11395558D, "HELLO", true),
    ];

    #[test]
    fn source_vectors_render() {
        for (hex, text, eom) in VECTORS {
            assert_eq!(atom(&bits_of(hex, 34)), Some((text.to_string(), text == "HELLO", eom)), "{hex:09X}");
        }
        let mut b = bits_of(0x20007B009, 34);
        b[32] = 1; // reserved bit
        assert!(atom(&b).is_none());
        assert!(atom(&bits_of(1, 34)).is_none()); // all-zero grammar word
        assert!(atom(&bits_of(0x20007B009 | 0b111 << 4, 34)).is_none()); // family 111
    }

    #[test]
    fn codec_round_trip() {
        let mut r = crate::dsp::Rng(3);
        for _ in 0..50 {
            let mut p: Vec<u8> = (0..34).map(|_| (r.next() > 0.5) as u8).collect();
            p[32] = 0;
            let mut e = [[0f32; 4]; 46];
            for (s, t) in encode(&p).into_iter().enumerate() {
                e[s][t] = 1.0;
            }
            e[7] = [0.25; 4]; // an erased symbol
            assert_eq!(wava(&e), Some(p));
        }
    }

    fn tones(frames: &[u64]) -> Vec<u32> {
        frames.iter().flat_map(|&p| IS13.into_iter().chain(encode(&bits_of(p, 34))).map(|t| t as u32)).collect()
    }

    /// Decoder output for 12 kHz audio said to be at 12000·(1 + clk) Hz (a clock error), in 0.25 s blocks.
    fn run(audio: &[f32], clk: f64) -> Vec<Value> {
        let mut n = Jtty::new(None);
        let mut r = vec![];
        for b in audio.chunks(3000) {
            n.push("in", b, Meta { rate: FS * (1.0 + clk), center: 0.0 });
            r.extend(n.take().into_iter().map(|x| x.1));
        }
        r
    }

    #[test]
    fn two_stations_from_audio() {
        // CQ then a serial at 1003.3 Hz, drifting 0.5 Hz; HELLO from another station at 1621.1 Hz; each at -12 dB in 2500 Hz
        let a = fsk(&tones(&[0x026F78D40, 0x20007B009]), NSPS, 31.25, 1003.3, 0.77, 12.0, 0.5, Some(-12.0), 1);
        let b = fsk(&tones(&[0x11395558D]), NSPS, 31.25, 1621.1, 3.1, 12.0, 0.0, None, 2);
        let audio: Vec<f32> = a.iter().zip(&b).map(|(x, y)| x + y).collect();
        for clk in [3e-4, -3e-4] {
            let mut r = run(&audio, clk);
            r.sort_by(|x, y| x["hz"].as_f64().unwrap().total_cmp(&y["hz"].as_f64().unwrap()));
            assert_eq!(r.len(), 2, "{clk}: {r:?}");
            assert_eq!((&r[0]["text"], &r[0]["eom"], &r[0]["frames"]), (&json!("CQ K1ABC CQ 599 123"), &json!(true), &json!(2)));
            assert!((r[0]["hz"].as_f64().unwrap() - 1003.3).abs() < 8.0);
            assert_eq!(r[1]["text"], "HELLO");
        }
    }

    #[test]
    fn missed_frame_and_no_eom() {
        // three frames, the middle one lost; the message never sees its EOM
        let mut t = tones(&[0x026F78D40, 0x000000048, 0x20007B008]);
        t[59..118].iter_mut().for_each(|x| *x = 99); // far above the band: silence for the decoder
        let audio = fsk(&t, NSPS, 31.25, 1500.0, 0.3, 14.0, 0.0, Some(-10.0), 4);
        let r = run(&audio, 0.0);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!((&r[0]["text"], &r[0]["eom"]), (&json!("CQ K1ABC CQ ... 599 123"), &json!(false)));
    }
}
