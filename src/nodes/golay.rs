//! dec.golay: Motorola Golay Sequential Code (GSC) pager calls by address.
//!
//! Ported from multimon-ng's demod_gsc.c (https://github.com/EliasOenal/multimon-ng):
//!   demod_gsc.c -- GSC (Golay Sequential Code) paging decoder
//!   Copyright (C) 2026 Vasyl Samoilov (vasyl.samoilov@gmail.com)
//!   Credits: Andreas Eversberg (jolly@eversberg.eu) for the original GSC encoder in the osmocom-analog project.
//!   This program is free software; you can redistribute it and/or modify it under the terms of the GNU General Public
//!   License as published by the Free Software Foundation; either version 2 of the License, or (at your option) any
//!   later version.
//! and the Golay(23,12) and BCH(15,7) tables of multimon-ng's bch.c (public domain, The Unlicense).
//!
//! Ported: the 600 baud bit clock (PLL), preamble lock (both polarities, batch mode), start code, address words and
//! their reverse mapping to the 7-digit address, function, tone, voice start/end, alpha and numeric data blocks (with
//! demod_gsc.c's scoring between the two), and further addresses in a batch. Input: NFM audio (the discriminator).
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::sync::OnceLock;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Golay::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.golay",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: Digital voice",
  "name": "Golay (GSC) pagers",
  "help": "Motorola Golay Sequential Code pager calls by address",
  "icon": "message-square-text",
  "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}],
  "outputs": [{"id": "out", "type": "messages"}],
  "params": [],
  "requires": {"tx": "never"},
  "cost": "light",
  "aliases": ["golay", "gsc", "pager", "paging"]
}"#;

const TTL_S: f64 = 3600.0;
const BAUD: f64 = 600.0;
const PREAMBLE_REPS: usize = 18;
const COMMA: usize = 28;
const DUP: usize = 46;
const BCH_BLOCK: usize = 120;
const START_CODE: u32 = 713;
const MAX_ADB: usize = 32;
const MAX_NDB: usize = 2;
const MAX_BITS: usize = 16384;
const EOT: u32 = 48;
const ACTIVATION: u32 = 2563;
const LOCK: usize = 3;
const PREAMBLE_END: usize = COMMA + PREAMBLE_REPS * DUP;
const MIN_BITS: usize = PREAMBLE_END + 121 + 121;

const PREAMBLES: [u32; 10] = [2030, 1628, 3198, 647, 191, 3315, 1949, 2540, 1560, 2335];
const WORD1S: [u32; 50] = [
    721, 2731, 2952, 1387, 1578, 1708, 2650, 1747, 2580, 1376, 2692, 696, 1667, 3800, 3552, 3424, 1384, 3595, 876, 3124, 2285, 2608, 899, 3684, 3129, 2124, 1287, 2616, 1647, 3216, 375, 1232, 2824, 1840,
    408, 3127, 3387, 882, 3468, 3267, 1575, 3463, 3152, 2572, 1252, 2592, 1552, 835, 1440, 160,
];
const ALPHA: &[u8; 64] = b" !\"#$%&'()*+,-./0123456789:;<=>?@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\r]\0_";
const NUMERIC: &[u8; 16] = b"0123456789\0U -*\0";
const NUMERIC_SHIFT: &[u8; 16] = b"ABCDE FGHJ\0LNPR?";

// ---------- Golay(23,12) and BCH(15,7), as bch.c ----------

fn syn(cw: u32, top: u32, k: u32, poly: u32) -> u32 {
    let (mut s, mut aux) = (cw, 1u32 << top);
    if s >= 1 << k {
        while s & (((1 << (top + 1)) - 1) & !((1 << k) - 1)) != 0 {
            while aux & s == 0 {
                aux >>= 1;
            }
            s ^= (aux >> k) * poly;
        }
    }
    s
}
fn golay_syn(c: u32) -> u32 {
    syn(c, 22, 11, 0xC75)
}
fn bch_syn(c: u32) -> u32 {
    syn(c, 14, 8, 0x117)
}

struct Tables {
    golay: Vec<u32>,
    bch: Vec<u32>,
}

fn tables() -> &'static Tables {
    static T: OnceLock<Tables> = OnceLock::new();
    T.get_or_init(|| {
        // every error pattern the code corrects, by weight (perfect Golay: each syndrome once)
        let fill = |n: u32, w: u32, sy: fn(u32) -> u32, size: usize| {
            let mut t = vec![u32::MAX; size];
            t[0] = 0;
            let mut put = |e: u32| {
                let k = sy(e) as usize;
                if t[k] == u32::MAX {
                    t[k] = e;
                }
            };
            for i in 0..n {
                put(1 << i);
                for j in i + 1..n {
                    put(1 << i | 1 << j);
                    if w == 3 {
                        for k in j + 1..n {
                            put(1 << i | 1 << j | 1 << k);
                        }
                    }
                }
            }
            t
        };
        let (golay, bch) = (fill(23, 3, golay_syn, 2048), fill(15, 2, bch_syn, 256));
        Tables { golay, bch }
    })
}

/// bch_golay_correct(): the 12 data bits and the errors fixed.
fn golay_fix(cw: u32) -> Option<(u32, u32)> {
    match tables().golay[golay_syn(cw & 0x7F_FFFF) as usize] {
        u32::MAX => None,
        e => Some(((cw ^ e) & 0xFFF, e.count_ones())),
    }
}
/// bch_gsc_correct(): the 7 data bits and the errors fixed.
fn bch_fix(cw: u32) -> Option<(u8, u32)> {
    match tables().bch[bch_syn(cw & 0x7FFF) as usize] {
        u32::MAX => None,
        e => Some((((cw ^ e) & 0x7F) as u8, e.count_ones())),
    }
}
fn bch_enc(d: u8) -> u32 {
    d as u32 | bch_syn((d as u32) << 8) << 7
}
#[cfg(test)]
fn golay_enc(d: u32) -> u32 {
    d | golay_syn(d << 11) << 12
}

// ---------- the batch decoder ----------

/// A duplicated Golay codeword: the first copy of each of its 23 bits.
fn dup(bits: &[u8], pos: &mut usize) -> u32 {
    let c = (0..23).fold(0, |c, i| c | ((bits[*pos + 2 * i] & 1) as u32) << i);
    *pos += DUP;
    c
}

/// 8 interleaved BCH(15,7) codewords (120 bits).
fn deinterleave(bits: &[u8], pos: &mut usize) -> [u32; 8] {
    let mut b = [0u32; 8];
    for j in 0..15 {
        for x in b.iter_mut() {
            *x |= ((bits[*pos] & 1) as u32) << j;
            *pos += 1;
        }
    }
    b
}

fn reverse_w2(w2: u32, g1g0: u32) -> Option<(u32, u32, u32)> {
    const LOW: [u32; 16] = [0, 25, 51, 103, 206, 340, 363, 412, 445, 530, 642, 726, 782, 810, 825, 877];
    const HIGH: [u32; 7] = [0, 292, 425, 584, 631, 841, 851];
    let raw = if g1g0 >= 50 { w2.checked_sub(50)? } else { w2 };
    let (b3b2, b1b0) = (raw / 100, raw % 100);
    let ap = (b3b2 / 10) * 1000 + (b3b2 % 10) * 100 + ((b1b0 * 2) / 10) * 10 + (b1b0 * 2) % 10;
    let (a2, a1, a0) = (ap / 200, (ap / 20) % 10, (ap / 2) % 10);
    if a2 > 9 {
        return None;
    }
    let a = a2 * 100 + a1 * 10 + a0;
    if (g1g0 < 50 && LOW.contains(&a)) || (g1g0 >= 50 && HIGH.contains(&a)) {
        return None;
    }
    Some((a2, a1, a0))
}

/// W2 tried both polarities, its range from its value: (inverted, g1g0 with its range, a2, a1, a0).
fn decode_w2(cw: u32, g1g0: u32) -> Option<(bool, u32, (u32, u32, u32))> {
    for inv in [false, true] {
        let Some((w2, _)) = golay_fix(if inv { cw ^ 0x7F_FFFF } else { cw }) else { continue };
        let hi = if w2 % 100 >= 50 { 50 } else { 0 };
        if let Some(a) = reverse_w2(w2, g1g0 + hi) {
            return Some((inv, g1g0 + hi, a));
        }
    }
    None
}

#[derive(PartialEq, Clone, Copy)]
enum Rx {
    Idle,
    Preamble,
    Data,
    Voice,
}

struct Page {
    addr: String,
    func: u32,
    ty: &'static str,
    text: Option<String>,
    voice: Option<&'static str>,
    blocks: Option<usize>,
}

/// The decoder from demodulated bits on (gsc_rxbit and gsc_decode_batch).
pub struct Gsc {
    state: Rx,
    preamble: usize,
    inverted: bool,
    batch_candidate: bool,
    bits: Vec<u8>,
    shift: Vec<u8>,
    confirm_index: usize,
    confirm_count: usize,
    confirm_bits: Vec<u8>,
    no_transition: u32,
    data_pre_idx: Option<usize>,
    data_pre_inv: bool,
    data_pre_count: usize,
    voice: (String, u32),
    errors: u32,
    bad: u32,
    pages: Vec<Page>,
}

impl Default for Gsc {
    fn default() -> Self {
        Gsc {
            state: Rx::Idle,
            preamble: 0,
            inverted: false,
            batch_candidate: false,
            bits: Vec::with_capacity(MAX_BITS),
            shift: vec![],
            confirm_index: 0,
            confirm_count: 0,
            confirm_bits: vec![],
            no_transition: 0,
            data_pre_idx: None,
            data_pre_inv: false,
            data_pre_count: 0,
            voice: (String::new(), 0),
            errors: 0,
            bad: 0,
            pages: vec![],
        }
    }
}

fn preamble_of(cw: u32) -> Option<usize> {
    golay_fix(cw).and_then(|(v, _)| PREAMBLES.iter().position(|&p| p == v))
}
fn resolve(shift: &[u8]) -> u32 {
    (0..23).fold(0, |c, i| c | ((shift[2 * i] & 1) as u32) << i)
}

impl Gsc {
    fn slide(&mut self, bit: u8) -> bool {
        if self.shift.len() == DUP {
            self.shift.remove(0);
        }
        self.shift.push(bit);
        self.shift.len() == DUP
    }

    fn reset(&mut self) {
        self.state = Rx::Idle;
        self.shift.clear();
        self.bits.clear();
    }

    fn lock(&mut self, idx: usize, batch: bool) {
        self.confirm_index = idx;
        self.confirm_count = 1;
        self.inverted = false;
        self.batch_candidate = batch;
        self.confirm_bits = self.shift.clone();
        self.shift.clear();
        self.bits.clear();
        self.state = Rx::Preamble;
    }

    fn voice_end(&mut self) {
        let (a, f) = self.voice.clone();
        self.pages.push(Page { addr: a, func: f, ty: "voice", text: None, voice: Some("end"), blocks: None });
    }

    pub fn bit(&mut self, bit: u8) {
        match self.state {
            Rx::Idle => {
                if !self.slide(bit) {
                    return;
                }
                let cw = resolve(&self.shift);
                if let Some(i) = preamble_of(cw) {
                    self.lock(i, false);
                } else if let Some(i) = preamble_of(cw ^ 0x7F_FFFF) {
                    // inverted: batch mode (only the preamble inverted) or the whole signal; the start code tells
                    self.lock(i, true);
                }
            }
            Rx::Preamble => {
                self.shift.push(bit);
                if self.shift.len() < DUP {
                    return;
                }
                let mut cw = resolve(&self.shift);
                if self.inverted || self.batch_candidate {
                    cw ^= 0x7F_FFFF;
                }
                if preamble_of(cw) != Some(self.confirm_index) {
                    return self.reset();
                }
                self.confirm_bits.extend_from_slice(&self.shift);
                self.shift.clear();
                self.confirm_count += 1;
                if self.confirm_count < LOCK {
                    return;
                }
                self.preamble = self.confirm_index;
                (self.errors, self.bad) = (0, 0);
                self.bits = vec![0; COMMA];
                let inv = self.batch_candidate || self.inverted;
                self.bits.extend(self.confirm_bits.iter().map(|b| if inv { 1 - b } else { *b }));
                self.no_transition = 0;
                self.state = Rx::Data;
            }
            Rx::Voice => {
                if !self.slide(bit) {
                    return;
                }
                let cw = resolve(&self.shift);
                for inv in [false, true] {
                    let Some((v, _)) = golay_fix(if inv { cw ^ 0x7F_FFFF } else { cw }) else { continue };
                    if let Some(i) = PREAMBLES.iter().position(|&p| p == v) {
                        self.voice_end();
                        return self.lock(i, inv);
                    }
                    if v == ACTIVATION {
                        self.voice_end();
                        return self.reset();
                    }
                }
            }
            Rx::Data => self.data_bit(bit),
        }
    }

    fn data_bit(&mut self, bit: u8) {
        if self.bits.len() >= MAX_BITS {
            return self.reset();
        }
        self.bits.push(if !self.batch_candidate && self.inverted { 1 - bit } else { bit });
        let n = self.bits.len();
        if self.batch_candidate && n >= PREAMBLE_END + COMMA + DUP {
            let mut p = PREAMBLE_END + COMMA;
            let cw = dup(&self.bits, &mut p);
            if golay_fix(cw).is_some_and(|v| v.0 == START_CODE) {
                (self.batch_candidate, self.inverted) = (false, false);
            } else if golay_fix(cw ^ 0x7F_FFFF).is_some_and(|v| v.0 == START_CODE) {
                (self.batch_candidate, self.inverted) = (false, true);
                for b in &mut self.bits[PREAMBLE_END..] {
                    *b = 1 - *b;
                }
            } else {
                return self.reset();
            }
        }
        if n >= 2 && self.bits[n - 1] == self.bits[n - 2] {
            self.no_transition += 1;
        } else {
            self.no_transition = 0;
        }
        // a new preamble during data: back-to-back transmissions (three matches in a row)
        if n > PREAMBLE_END && !self.batch_candidate {
            self.shift.push(if self.inverted { 1 - bit } else { bit });
            if self.shift.len() >= DUP {
                let cw = resolve(&self.shift);
                let mut new = preamble_of(cw).map(|i| (i, false));
                if new.is_none() {
                    new = preamble_of(cw ^ 0x7F_FFFF).map(|i| (i, true));
                }
                match new {
                    Some((i, _)) if Some(i) == self.data_pre_idx => self.data_pre_count += 1,
                    Some((i, inv)) => (self.data_pre_idx, self.data_pre_inv, self.data_pre_count) = (Some(i), inv, 1),
                    None => self.data_pre_count = 0,
                }
                if self.data_pre_count >= LOCK {
                    let old = n - self.data_pre_count * DUP;
                    if old >= MIN_BITS {
                        self.bits.truncate(old);
                        self.decode(true);
                    }
                    self.confirm_index = self.data_pre_idx.unwrap_or(0);
                    self.confirm_count = self.data_pre_count;
                    (self.inverted, self.batch_candidate) = (false, self.data_pre_inv);
                    // as many codewords of preamble as matched, so the start code is where the batch decoder looks
                    self.confirm_bits = self.shift.repeat(self.data_pre_count);
                    self.shift.clear();
                    self.bits.clear();
                    self.no_transition = 0;
                    self.data_pre_count = 0;
                    self.state = Rx::Preamble;
                    return;
                }
                self.shift.clear();
            }
        }
        if n < MIN_BITS {
            return;
        }
        let eot = self.no_transition >= EOT;
        let force = eot || n >= MAX_BITS;
        if force || n.is_multiple_of(DUP) {
            if eot {
                self.bits.truncate((n - self.no_transition as usize).max(MIN_BITS));
            }
            let rc = self.decode(force);
            match rc {
                Some(false) => self.reset(),
                Some(true) => {
                    self.state = Rx::Voice;
                    self.bits.clear();
                    self.shift.clear();
                    self.no_transition = 0;
                }
                None if force => self.reset(),
                None => {} // keep buffering
            }
        }
    }

    /// gsc_decode_batch(): Some(false) decoded, Some(true) a voice message started, None not (yet).
    fn decode(&mut self, force: bool) -> Option<bool> {
        let bits = std::mem::take(&mut self.bits);
        let r = self.batch(&bits, force);
        self.bits = bits;
        r
    }

    fn batch(&mut self, bits: &[u8], force: bool) -> Option<bool> {
        let total = bits.len();
        if total < PREAMBLE_END + 121 {
            return None;
        }
        // the start code, looked for within a codeword of where it should be
        let (from, to) = (PREAMBLE_END - DUP, (PREAMBLE_END + DUP).min(total.saturating_sub(COMMA + DUP)));
        let mut pos = None;
        for p in from..=to {
            let mut q = p + COMMA;
            if q + DUP > total {
                break;
            }
            if let Some((v, e)) = golay_fix(dup(bits, &mut q)) {
                if v == START_CODE {
                    self.errors += e;
                    pos = Some(q);
                    break;
                }
            }
        }
        let mut pos = pos? + 1;
        if pos + DUP > total {
            return None;
        }
        if golay_fix(dup(bits, &mut pos) ^ 0x7F_FFFF).is_none_or(|v| v.0 != START_CODE) {
            self.errors += 1;
        }
        if pos + 121 > total {
            return None;
        }
        pos += COMMA;
        let w1cw = dup(bits, &mut pos);
        let in_table = |v: &(u32, u32)| WORD1S.contains(&v.0);
        let ((w1, e1), w1inv) = match golay_fix(w1cw).filter(in_table) {
            Some(v) => (v, false),
            None => (golay_fix(w1cw ^ 0x7F_FFFF).filter(in_table)?, true),
        };
        self.errors += e1;
        pos += 1;
        let i = WORD1S.iter().position(|&x| x == w1)?;
        let (g1g0, g0) = (i as u32, (i % 10) as u32);
        let (w2inv, g1g0, (a2, a1, a0)) = decode_w2(dup(bits, &mut pos), g1g0)?;
        let g0 = if g1g0 >= 50 { g1g0 % 10 } else { g0 };
        let func = (w1inv as u32) << 1 | w2inv as u32;
        let idx = (self.preamble as u32 + 10 - g0) % 10;
        let addr = format!("{idx}{}{}{a2}{a1}{a0}", g1g0 / 10, g1g0 % 10);
        let remaining = total - pos;

        // what follows the address: voice (activation code), data blocks, or a tone (a long comma)
        let mut ty = 0; // 0 tone, 1 voice, 2 data
        if remaining < 1 + BCH_BLOCK {
            if !force {
                return None;
            }
        } else {
            if remaining >= COMMA + DUP + 1 + DUP {
                let mut q = pos + COMMA;
                if golay_fix(dup(bits, &mut q)).is_some_and(|v| v.0 == ACTIVATION) {
                    ty = 1;
                }
            }
            if ty != 1 {
                let mut q = pos + 1;
                if block_ok(&deinterleave(bits, &mut q)) {
                    ty = 2;
                } else if remaining < 121 * 8 && !force {
                    return None;
                }
            }
        }
        let tone_addr = |a: &str, f: u32| format!("{a}{}", ['9', '0', '3', '4'][f as usize]);
        if ty == 2 {
            let (mut alpha, mut nibs, mut afill, mut nfill, mut blocks, mut last_cont) = (String::new(), Vec::new(), 0i32, 0i32, 0usize, false);
            while pos + 1 + BCH_BLOCK <= total && blocks < MAX_ADB {
                pos += 1;
                let cw = deinterleave(bits, &mut pos);
                let mut d = [0u8; 8];
                for (k, c) in cw.iter().enumerate() {
                    match bch_fix(*c) {
                        Some((v, e)) => {
                            d[k] = v;
                            self.errors += e;
                        }
                        None => self.bad += 1,
                    }
                }
                if (0..7).map(|k| bch_enc(d[k])).sum::<u32>() & 0x7F != d[7] as u32 {
                    self.errors += 1;
                }
                let cont = d[6] >> 6 & 1 == 1;
                for c in alpha6(&d) {
                    if c == 0x3E {
                        afill += 1;
                        continue;
                    }
                    match ALPHA[c as usize] {
                        0 => {}
                        b'\r' => alpha.push('\n'),
                        ch => alpha.push(ch as char),
                    }
                }
                if blocks < MAX_NDB {
                    nibs.extend(nibble4(&d));
                }
                blocks += 1;
                last_cont = cont;
                if !cont {
                    break;
                }
            }
            if last_cont && blocks < MAX_ADB && !force {
                return None;
            }
            let addr5 = format!("{addr}{}", 5 + func);
            if blocks > MAX_NDB {
                self.page(&addr5, func, "alpha", Some(alpha), Some(blocks));
            } else {
                let (num, nscore) = numeric_text(&nibs, &mut nfill);
                let ascore = alpha_score(&alpha) + afill * afill * 2;
                let nscore = nscore + nfill * nfill;
                let is_num = if (ascore - nscore).abs() > 10 {
                    nscore > ascore
                } else if nfill > 0 && afill == 0 {
                    true
                } else if afill > 0 && nfill == 0 {
                    false
                } else if nfill != afill {
                    nfill > afill
                } else {
                    nscore > ascore
                };
                if is_num && !num.is_empty() {
                    self.page(&addr5, func, "numeric", Some(num), Some(blocks));
                } else if !alpha.is_empty() {
                    self.page(&addr5, func, "alpha", Some(alpha), Some(blocks));
                } else {
                    self.page(&tone_addr(&addr, func), func, "tone", None, None);
                }
            }
        } else if ty == 1 {
            self.page(&tone_addr(&addr, func), func, "tone", None, None);
            let va = format!("{addr}{}", 1 + func);
            self.pages.push(Page { addr: va.clone(), func: func + 1, ty: "voice", text: None, voice: Some("start"), blocks: None });
            self.voice = (va, func + 1);
            return Some(true);
        } else {
            self.page(&tone_addr(&addr, func), func, "tone", None, None);
        }

        // more addresses in the batch
        let mut bp = pos;
        for _ in 1..32 {
            if bp + COMMA + DUP > total {
                break;
            }
            bp += COMMA;
            let cw = dup(bits, &mut bp);
            let n = golay_fix(cw).map(|v| v.0);
            if n == Some(START_CODE) {
                if bp + 1 + DUP > total {
                    break;
                }
                bp += 1 + DUP;
                continue;
            }
            let (w1, inv1) = match n.filter(|v| WORD1S.contains(v)) {
                Some(v) => (v, false),
                None if n.is_some_and(|v| PREAMBLES.contains(&v)) => break,
                None => match golay_fix(cw ^ 0x7F_FFFF).map(|v| v.0).filter(|v| WORD1S.contains(v)) {
                    Some(v) => (v, true),
                    None => break,
                },
            };
            let i = WORD1S.iter().position(|&x| x == w1).unwrap_or(0) as u32;
            if bp + 1 + DUP > total {
                break;
            }
            bp += 1;
            let Some((inv2, g1g0, (a2, a1, a0))) = decode_w2(dup(bits, &mut bp), i) else { break };
            let f = (inv1 as u32) << 1 | inv2 as u32;
            let idx = (self.preamble as u32 + 10 - g1g0 % 10) % 10;
            let a = format!("{idx}{}{}{a2}{a1}{a0}", g1g0 / 10, g1g0 % 10);
            let mut q = bp + 1;
            if total - bp > BCH_BLOCK && block_ok(&deinterleave(bits, &mut q)) {
                let (mut text, mut cont, mut blocks) = (String::new(), true, 0);
                while bp + 1 + BCH_BLOCK <= total && blocks < MAX_ADB && cont {
                    bp += 1;
                    let cw = deinterleave(bits, &mut bp);
                    let d: Option<Vec<u8>> = cw.iter().map(|c| bch_fix(*c).map(|v| v.0)).collect();
                    match d {
                        Some(d) => {
                            let d: [u8; 8] = d.try_into().unwrap();
                            cont = d[6] >> 6 & 1 == 1;
                            for c in alpha6(&d) {
                                match ALPHA[c as usize] {
                                    0 => {}
                                    b'\r' => text.push('\n'),
                                    ch => text.push(ch as char),
                                }
                            }
                        }
                        None => cont = false,
                    }
                    blocks += 1;
                }
                self.page(&format!("{a}{}", 5 + f), f, "alpha", Some(text), Some(blocks));
            } else {
                self.page(&tone_addr(&a, f), f, "tone", None, None);
            }
        }
        Some(false)
    }

    fn page(&mut self, addr: &str, func: u32, ty: &'static str, text: Option<String>, blocks: Option<usize>) {
        self.pages.push(Page { addr: addr.to_string(), func: func + 1, ty, text, voice: None, blocks });
    }
}

fn block_ok(cw: &[u32; 8]) -> bool {
    let d: Option<Vec<u8>> = cw.iter().map(|c| bch_fix(*c).map(|v| v.0)).collect();
    d.is_some_and(|d| (0..7).map(|k| bch_enc(d[k])).sum::<u32>() & 0x7F == d[7] as u32)
}

/// 7 data words → 8 six-bit characters.
fn alpha6(d: &[u8; 8]) -> [u8; 8] {
    [
        d[0] & 0x3F,
        ((d[0] >> 6) | (d[1] << 1)) & 0x3F,
        ((d[1] >> 5) | (d[2] << 2)) & 0x3F,
        ((d[2] >> 4) | (d[3] << 3)) & 0x3F,
        ((d[3] >> 3) | (d[4] << 4)) & 0x3F,
        ((d[4] >> 2) | (d[5] << 5)) & 0x3F,
        (d[5] >> 1) & 0x3F,
        d[6] & 0x3F,
    ]
}

/// 7 data words → 12 four-bit numeric codes.
fn nibble4(d: &[u8; 8]) -> [u8; 12] {
    [
        d[0] & 0x0F,
        ((d[0] >> 4) | (d[1] << 3)) & 0x0F,
        (d[1] >> 1) & 0x0F,
        ((d[1] >> 5) | (d[2] << 2)) & 0x0F,
        (d[2] >> 2) & 0x0F,
        ((d[2] >> 6) | (d[3] << 1)) & 0x0F,
        (d[3] >> 3) & 0x0F,
        d[4] & 0x0F,
        ((d[4] >> 4) | (d[5] << 3)) & 0x0F,
        (d[5] >> 1) & 0x0F,
        ((d[5] >> 5) | (d[6] << 2)) & 0x0F,
        (d[6] >> 2) & 0x0F,
    ]
}

fn alpha_score(s: &str) -> i32 {
    s.chars().map(|c| if c.is_ascii_uppercase() || c.is_ascii_digit() || c == ' ' { 3 } else if (' '..='~').contains(&c) { -2 } else { -5 }).sum()
}

/// The numeric text and demod_gsc.c's content score; counts the fill nibbles into `fill`.
fn numeric_text(nibs: &[u8], fill: &mut i32) -> (String, i32) {
    let (mut s, mut shifted) = (String::new(), false);
    for &n in nibs {
        if n == 0x0A {
            *fill += 1;
            continue;
        }
        if n == 0x0F {
            shifted = true;
            continue;
        }
        let c = if shifted { NUMERIC_SHIFT[n as usize] } else { NUMERIC[n as usize] };
        shifted = false;
        if c != 0 {
            s.push(c as char);
        }
    }
    let content: Vec<u8> = nibs.iter().copied().filter(|&n| n != 0x0A).collect();
    let urgent = content.iter().filter(|&&n| n == 0x0B).count() == 1 && nibs.first() == Some(&0x0B);
    let score = content
        .iter()
        .enumerate()
        .map(|(i, &n)| match n {
            0..=9 => if i < 12 { 5 } else { 1 },
            0x0B => if urgent { -1 } else { -15 },
            0x0E => -15,
            _ => -2,
        })
        .sum();
    (s, score)
}

/// 2-FSK at 600 baud from the audio's sign, the bit clock a PLL nudged at each transition (demod_gsc.c's gsc_demod,
/// generalised from 22050 Hz with every second sample to any rate).
#[derive(Default)]
pub struct Golay {
    rate: f64,
    step: usize,
    skip: usize,
    inc: f64,
    phase: f64,
    shreg: u32,
    gsc: Gsc,
}

impl Node for Golay {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate {
            if meta.rate < 4000.0 {
                return;
            }
            self.rate = meta.rate;
            self.step = ((meta.rate / 11025.0).round() as usize).max(1);
            self.inc = BAUD * self.step as f64 / meta.rate;
            self.skip = 0;
        }
        let mut i = self.skip;
        while i < x.len() {
            self.shreg = self.shreg << 1 | (x[i] > 0.0) as u32;
            if (self.shreg ^ self.shreg >> 1) & 1 == 1 {
                self.phase += if self.phase < 0.5 - self.inc / 2.0 { self.inc / 8.0 } else { -self.inc / 8.0 };
            }
            self.phase += self.inc;
            if self.phase >= 1.0 {
                self.phase -= 1.0;
                self.gsc.bit((self.shreg & 1) as u8);
            }
            i += self.step;
        }
        self.skip = i - x.len();
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        let (e, b) = (self.gsc.errors, self.gsc.bad);
        self.gsc
            .pages
            .drain(..)
            .map(|p| {
                let mut f = json!({ "address": p.addr, "function": p.func, "type": p.ty, "errors": e, "bad": b });
                if let Some(t) = p.text {
                    f["text"] = json!(t);
                }
                if let Some(v) = p.voice {
                    f["voice"] = json!(v);
                }
                if let Some(n) = p.blocks {
                    f["blocks"] = json!(n);
                }
                ("out".to_string(), json!({ "schema": "golay.page", "key": p.addr, "ttl_s": TTL_S, "fields": f }))
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_round_trip() {
        for d in [0u32, 713, 2563, 4095] {
            let c = golay_enc(d);
            assert_eq!(golay_fix(c ^ 0b1010_0000_0000_0000_0001), Some((d, 3)));
        }
        for d in [0u8, 0x55, 0x7F] {
            assert_eq!(bch_fix(bch_enc(d) ^ 0b100_0000_0000_0100), Some((d, 2)));
        }
    }

    #[test]
    fn multimon_capture() {
        // 9 s of multimon-ng's test/samples/gsc_capture.flac (cut at 4.4 s, 11025 Hz, 8-bit signed): what run_tests.sh
        // expects of it, at its own rate and at 44.1 kHz
        let a: Vec<f32> = std::fs::read(format!("{}/tests/data/gsc_cut.s8", env!("CARGO_MANIFEST_DIR"))).unwrap().iter().map(|&b| b as i8 as f32 / 128.0).collect();
        let up: Vec<f32> = (0..(a.len() - 1) * 4).map(|i| a[i / 4] + (a[i / 4 + 1] - a[i / 4]) * (i % 4) as f32 / 4.0).collect();
        for (x, rate) in [(&a, 11025.0), (&up, 44100.0)] {
            let mut g = Golay::default();
            let mut recs = vec![];
            for b in x.chunks(2205) {
                g.push("in", b, Meta { rate, center: 0.0 });
                recs.extend(g.take());
            }
            assert!(recs.iter().all(|r| r.0 == "out" && r.1["schema"] == "golay.page" && r.1["key"] == r.1["fields"]["address"]));
            let got: Vec<(String, String, String)> = recs.iter().map(|r| &r.1["fields"]).map(|f| (f["address"].as_str().unwrap().into(), f["type"].as_str().unwrap().into(), f["text"].as_str().unwrap_or("").into())).collect();
            let want = [("2345675", "numeric", "555-1234"), ("3456785", "numeric", "123456789012345678901234"), ("7890125", "numeric", "1234567890123"), ("3333335", "alpha", "CALL 555-1234")];
            assert_eq!(got, want.map(|(a, t, x)| (a.to_string(), t.to_string(), x.to_string())), "at {rate} Hz");
            assert!(recs.iter().all(|r| r.1["fields"]["function"] == 1 && r.1["fields"]["errors"] == 0));
        }
    }
}
