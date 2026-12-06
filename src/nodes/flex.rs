//! dec.flex: FLEX pager messages (1600/3200 bit/s, 2- and 4-level FSK) by capcode.
//!
//! Ported from multimon-ng's demod_flex.c (https://github.com/EliasOenal/multimon-ng):
//!   Copyright 2004,2006,2010 Free Software Foundation, Inc.
//!   Copyright (C) 2015 Craig Shelley (craig@microtron.org.uk)
//!   Copyright (C) 2024 Jason Lingohr (jason@lucid.net.au)
//!   with modifications by Ramon Smits, Bruce Quinton, Rob0101, bierviltje, Ryan Farley and others (see the file).
//!   FLEX Radio Paging Decoder, adapted from GNU Radio for multimon. GNU Radio is free software; you can redistribute
//!   it and/or modify it under the terms of the GNU General Public License as published by the Free Software
//!   Foundation; either version 3, or (at your option) any later version.
//! and the FLEX BCH(31,21) tables of multimon-ng's bch.c (public domain, The Unlicense).
//!
//! Ported: the symbol clock and 4-level slicer, sync and mode detection (both polarities), the frame information word,
//! the phase interleaving, BCH correction, block information and vector words, alphanumeric, numeric, tone-only and
//! short-instruction (group) pages. As in demod_flex.c, a long address is not decoded as such (its first word only).
//! Input: IQ with the channel at its centre, FM-demodulated here (crate::dsp::FmFront).
use crate::dsp::{lowpass, FmFront};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::sync::OnceLock;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Flex::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.flex",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: Digital voice",
  "name": "FLEX",
  "help": "FLEX pager messages (1600/3200 bit/s) by capcode",
  "icon": "message-square-text",
  "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}],
  "outputs": [{"id": "out", "type": "messages"}],
  "params": [],
  "requires": {"tx": "never"},
  "cost": "light",
  "aliases": ["flex", "pager", "paging", "capcode", "reflex"]
}"#;

/// A page stays in a table for an hour (as dec.pocsag's).
const TTL_S: f64 = 3600.0;

/// IQ → FM (≥ 24 kHz) → a 4 kHz audio low-pass → the FLEX demodulator.
#[derive(Default)]
pub struct Flex {
    rate: f64,
    fm: Option<FmFront>,
    taps: Vec<f32>,
    hist: Vec<f32>,
    at: usize,
    core: Option<Core>,
    f: Vec<f32>,
}

impl Node for Flex {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.fm.is_none() {
            if meta.rate < 16000.0 {
                return;
            }
            self.rate = meta.rate;
            let fm = FmFront::new(meta.rate, 24000.0, 16000.0);
            self.taps = lowpass(4000.0 / fm.rate, 31);
            self.hist = vec![0.0; self.taps.len()];
            self.core = Some(Core::new(fm.rate));
            self.fm = Some(fm);
        }
        let (Some(fm), Some(core)) = (self.fm.as_mut(), self.core.as_mut()) else { return };
        core.hz = meta.center;
        self.f.clear();
        fm.run(x, &mut self.f);
        let l = self.taps.len();
        for &v in &self.f {
            self.hist[self.at] = v;
            self.at = (self.at + 1) % l;
            let y: f32 = self.taps.iter().enumerate().map(|(k, t)| t * self.hist[(self.at + k) % l]).sum();
            core.sample(y as f64);
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        self.core.as_mut().map(|c| std::mem::take(&mut c.out)).unwrap_or_default().into_iter().map(|r| ("out".to_string(), r)).collect()
    }
}

// ---------- BCH(31,21), as multimon-ng's bch.c ----------

struct Bch {
    key: [u32; 31],
    err: Vec<u32>,
}

fn bch() -> &'static Bch {
    static B: OnceLock<Bch> = OnceLock::new();
    B.get_or_init(|| {
        let mut exp = [0u32; 31];
        let mut e = 1u32;
        for x in exp.iter_mut() {
            *x = e;
            e <<= 1;
            if e & 0x20 != 0 {
                e ^= 0x25; // x^5 + x^2 + 1
            }
        }
        let mut key = [0u32; 31];
        for (b, k) in key.iter_mut().enumerate() {
            let r = 30 - b;
            *k = exp[r] << 5 | exp[(3 * r) % 31];
        }
        let mut err = vec![0u32; 1024];
        for b in 0..31 {
            err[key[b] as usize] = 1 << b;
        }
        for i in 0..31 {
            for j in i + 1..31 {
                let k = (key[i] ^ key[j]) as usize;
                if err[k] == 0 {
                    err[k] = 1 << i | 1 << j;
                }
            }
        }
        Bch { key, err }
    })
}

fn syndrome(cw: u32) -> u32 {
    let b = bch();
    (0..31).filter(|i| cw >> i & 1 == 1).fold(0, |s, i| s ^ b.key[i])
}

/// bch_flex_correct(): the 31-bit word corrected (up to 2 errors), or None.
fn bch_fix(w: u32) -> Option<u32> {
    let cw = w & 0x7FFF_FFFF;
    match syndrome(cw) {
        0 => Some(cw),
        k => match bch().err[k as usize] {
            0 => None,
            e => Some(cw ^ e),
        },
    }
}

// ---------- the demodulator and frame decoder (demod_flex.c) ----------

const SYNC_MARKER: u32 = 0xA6C6_AAAA;
const SLICE_THRESHOLD: f64 = 0.667;
const DC_OFFSET_FILTER: f64 = 0.010;
const PHASE_LOCKED_RATE: f64 = 0.045;
const PHASE_UNLOCKED_RATE: f64 = 0.050;
const LOCK_LEN: u32 = 24;
const IDLE_THRESHOLD: u32 = 0;
const GROUP_ADDR_MIN: i64 = 2029568;
const GROUP_COUNT: usize = 16;
const GROUP_MAX_CODES: usize = 999;
const DEMOD_TIMEOUT: u32 = 100;
const PHASE_WORDS: usize = 88;
const BCD: &[u8; 16] = b"0123456789 U -][";

#[derive(Clone, Copy, PartialEq, Debug)]
enum State {
    Sync1,
    Fiw,
    Sync2,
    Data,
}

pub struct Core {
    rate: f64,
    pub hz: f64,
    // demodulator
    sample_last: f64,
    locked: bool,
    phase: f64,
    envelope_sum: f64,
    envelope_count: u64,
    lock_buf: u64,
    symcount: [u32; 4],
    timeout: u32,
    nonconsec: u32,
    baud: u32,
    envelope: f64,
    zero: f64,
    // frame
    state: State,
    sync2_count: u32,
    data_count: u32,
    fiwcount: u32,
    sync_baud: u32,
    levels: u32,
    polarity: bool,
    syncbuf: u64,
    fiw_raw: u32,
    cycleno: u32,
    frameno: u32,
    phase_toggle: bool,
    data_bit_counter: u32,
    phases: [[u32; PHASE_WORDS]; 4],
    idle: [u32; 4],
    groups: [Vec<i64>; GROUP_COUNT],
    group_frame: [i32; GROUP_COUNT],
    group_cycle: [i32; GROUP_COUNT],
    pub out: Vec<Value>,
}

impl Core {
    pub fn new(rate: f64) -> Self {
        Core {
            rate,
            hz: 0.0,
            sample_last: 0.0,
            locked: false,
            phase: 0.0,
            envelope_sum: 0.0,
            envelope_count: 0,
            lock_buf: 0,
            symcount: [0; 4],
            timeout: 0,
            nonconsec: 0,
            baud: 1600,
            envelope: 0.0,
            zero: 0.0,
            state: State::Sync1,
            sync2_count: 0,
            data_count: 0,
            fiwcount: 0,
            sync_baud: 0,
            levels: 0,
            polarity: false,
            syncbuf: 0,
            fiw_raw: 0,
            cycleno: 0,
            frameno: 0,
            phase_toggle: false,
            data_bit_counter: 0,
            phases: [[0; PHASE_WORDS]; 4],
            idle: [0; 4],
            groups: Default::default(),
            group_frame: [-1; GROUP_COUNT],
            group_cycle: [-1; GROUP_COUNT],
            out: vec![],
        }
    }

    /// One audio sample (any scale: the slicer follows the envelope).
    pub fn sample(&mut self, x: f64) {
        if self.build_symbol(x) {
            self.nonconsec = 0;
            let mut modal = 0;
            let mut max = 0;
            for j in 0..4 {
                if self.symcount[j] > max {
                    (modal, max) = (j as u8, self.symcount[j]);
                }
            }
            self.symcount = [0; 4];
            if self.locked {
                self.sym(modal);
            } else {
                // max and min symbols map to 1 and 2: a 1010… or 0101… lock pattern
                self.lock_buf = self.lock_buf << 2 | (modal ^ 1) as u64;
                let pat = self.lock_buf ^ 0x6666_6666_6666_6666;
                let mask = (1u64 << (2 * LOCK_LEN)) - 1;
                if pat & mask == 0 || !pat & mask == 0 {
                    self.locked = true;
                    self.lock_buf = 0;
                }
            }
            self.timeout += 1;
            if self.timeout > DEMOD_TIMEOUT {
                self.locked = false;
            }
        }
    }

    fn build_symbol(&mut self, x: f64) -> bool {
        let pct = 100.0 * self.phase;
        if self.state == State::Sync1 {
            let n = self.rate * DC_OFFSET_FILTER;
            self.zero = (self.zero * n + x) / (n + 1.0);
        }
        let s = x - self.zero;
        if self.locked {
            if self.state == State::Sync1 {
                self.envelope_sum += s.abs();
                self.envelope_count += 1;
                self.envelope = self.envelope_sum / self.envelope_count as f64;
            }
        } else {
            (self.envelope, self.envelope_sum, self.envelope_count) = (0.0, 0.0, 0);
            (self.baud, self.timeout, self.nonconsec, self.state) = (1600, 0, 0, State::Sync1);
        }
        if pct > 10.0 && pct < 90.0 {
            let t = self.envelope * SLICE_THRESHOLD;
            let k = if s > 0.0 { if s > t { 3 } else { 2 } } else if s < -t { 0 } else { 1 };
            self.symcount[k] += 1;
        }
        if (self.sample_last < 0.0 && s >= 0.0) || (self.sample_last >= 0.0 && s < 0.0) {
            let err = if pct < 50.0 { self.phase } else { self.phase - 1.0 };
            self.phase -= err * if self.locked { PHASE_LOCKED_RATE } else { PHASE_UNLOCKED_RATE };
            if pct > 10.0 && pct < 90.0 {
                self.nonconsec += 1;
                if self.nonconsec > 20 && self.locked {
                    self.locked = false;
                }
            } else {
                self.nonconsec = 0;
            }
            self.timeout = 0;
        }
        self.sample_last = s;
        self.phase += self.baud as f64 / self.rate;
        if self.phase > 1.0 {
            self.phase -= 1.0;
            true
        } else {
            false
        }
    }

    fn sync_check(buf: u64) -> u32 {
        let marker = ((buf >> 16) & 0xFFFF_FFFF) as u32;
        let hi = (buf >> 48) as u16;
        let lo = !(buf as u16);
        if (marker ^ SYNC_MARKER).count_ones() < 4 && (lo ^ hi).count_ones() < 4 {
            hi as u32
        } else {
            0
        }
    }

    fn sym(&mut self, sym: u8) {
        let rect = if self.polarity { 3 - sym } else { sym };
        match self.state {
            State::Sync1 => {
                // the unrectified symbol
                self.syncbuf = self.syncbuf << 1 | (sym < 2) as u64;
                let mut code = Self::sync_check(self.syncbuf);
                if code != 0 {
                    self.polarity = false;
                } else {
                    code = Self::sync_check(!self.syncbuf);
                    if code != 0 {
                        self.polarity = true;
                    }
                }
                if code != 0 {
                    const MODES: [(u32, u32, u32); 5] = [(0x870C, 1600, 2), (0xB068, 1600, 4), (0x7B18, 3200, 2), (0xDEA0, 3200, 4), (0x4C7C, 3200, 4)];
                    if let Some(m) = MODES.iter().find(|m| (m.0 ^ code).count_ones() < 4) {
                        (self.sync_baud, self.levels) = (m.1, m.2);
                    }
                    if self.sync_baud != 0 && self.levels != 0 {
                        self.state = State::Fiw;
                    }
                }
                self.fiwcount = 0;
                self.fiw_raw = 0;
            }
            State::Fiw => {
                self.fiwcount += 1;
                if self.fiwcount >= 16 {
                    self.fiw_raw = self.fiw_raw >> 1 | if rect > 1 { 0x8000_0000 } else { 0 };
                }
                if self.fiwcount == 48 {
                    if self.decode_fiw() {
                        self.sync2_count = 0;
                        self.baud = self.sync_baud;
                        self.state = State::Sync2;
                    } else {
                        self.state = State::Sync1;
                    }
                }
            }
            State::Sync2 => {
                self.sync2_count += 1;
                if self.sync2_count == self.sync_baud * 25 / 1000 {
                    self.data_count = 0;
                    self.phases = [[0; PHASE_WORDS]; 4];
                    self.idle = [0; 4];
                    self.phase_toggle = false;
                    self.data_bit_counter = 0;
                    self.state = State::Data;
                }
            }
            State::Data => {
                let idle = self.read_data(rect);
                self.data_count += 1;
                if self.data_count == self.sync_baud * 1760 / 1000 || idle {
                    self.decode_data();
                    self.baud = 1600;
                    self.state = State::Sync1;
                    self.data_count = 0;
                }
            }
        }
    }

    fn decode_fiw(&mut self) -> bool {
        let Some(fiw) = bch_fix(self.fiw_raw) else { return false };
        let sum = (fiw & 0xF) + (fiw >> 4 & 0xF) + (fiw >> 8 & 0xF) + (fiw >> 12 & 0xF) + (fiw >> 16 & 0xF) + (fiw >> 20 & 1);
        if sum & 0xF != 0xF {
            return false;
        }
        self.cycleno = fiw >> 4 & 0xF;
        self.frameno = fiw >> 8 & 0x7F;
        // group messages announced for a frame now past were missed: forget their capcodes
        let (cyc, frm) = (self.cycleno as i32, self.frameno as i32);
        for g in 0..GROUP_COUNT {
            if self.group_frame[g] < 0 {
                continue;
            }
            let gc = self.group_cycle[g];
            let reset = if cyc == gc {
                self.group_frame[g] < frm
            } else if cyc == 0 {
                gc == 15
            } else if cyc == 15 && gc == 0 {
                false
            } else {
                gc < cyc
            };
            if reset {
                self.groups[g].clear();
                (self.group_frame[g], self.group_cycle[g]) = (-1, -1);
            }
        }
        true
    }

    fn read_data(&mut self, sym: u8) -> bool {
        let bit_a = sym > 1;
        let bit_b = self.levels == 4 && (sym == 1 || sym == 2);
        if self.sync_baud == 1600 {
            self.phase_toggle = false;
        }
        let c = self.data_bit_counter;
        let idx = ((c >> 5) & 0xFFF8 | c & 7) as usize;
        let (a, b) = if self.phase_toggle { (2, 3) } else { (0, 1) };
        if idx < PHASE_WORDS {
            for (p, bit) in [(a, bit_a), (b, bit_b)] {
                let w = &mut self.phases[p][idx];
                *w = *w >> 1 | if bit { 0x8000_0000 } else { 0 };
                if c & 0xFF == 0xFF && (*w == 0 || *w == 0xFFFF_FFFF) {
                    self.idle[p] += 1;
                }
            }
        }
        self.phase_toggle = !self.phase_toggle;
        if self.sync_baud == 1600 || !self.phase_toggle {
            self.data_bit_counter += 1;
        }
        let i = |p: usize| self.idle[p] > IDLE_THRESHOLD;
        match (self.sync_baud, self.levels) {
            (1600, 2) => i(0),
            (1600, _) => i(0) && i(1),
            (_, 2) => i(0) && i(2),
            _ => i(0) && i(1) && i(2) && i(3),
        }
    }

    fn decode_data(&mut self) {
        let phases: &[usize] = match (self.sync_baud, self.levels) {
            (1600, 2) => &[0],
            (1600, _) => &[0, 1],
            (_, 2) => &[0, 2],
            _ => &[0, 1, 2, 3],
        };
        for &p in phases {
            self.decode_phase(p);
        }
    }

    fn decode_phase(&mut self, p: usize) {
        let mut w = [0u32; PHASE_WORDS];
        for (i, x) in self.phases[p].iter().enumerate() {
            // demod_flex.c gives up on the whole phase at the first word it can't correct
            let Some(v) = bch_fix(*x) else { return };
            w[i] = v & 0x1F_FFFF;
        }
        let biw = w[0];
        if biw == 0 || biw == 0x1F_FFFF {
            return;
        }
        let voffset = (biw >> 10 & 0x3F) as usize;
        let aoffset = ((biw >> 8 & 3) + 1) as usize;
        if voffset < aoffset || voffset + (voffset - aoffset) > PHASE_WORDS {
            return;
        }
        let ph = (b'A' + p as u8) as char;
        for i in aoffset..voffset {
            let j = voffset + i - aoffset;
            if w[i] == 0 || w[i] == 0x1F_FFFF {
                continue;
            }
            let aw = w[i] as i64;
            let long = !(0x8001..=0x1E_0000).contains(&aw);
            let cap = aw - 0x8000;
            let group = (GROUP_ADDR_MIN..GROUP_ADDR_MIN + GROUP_COUNT as i64).contains(&cap);
            if !(0..=4297068542).contains(&cap) || j >= PHASE_WORDS {
                continue;
            }
            let viw = w[j];
            let ty = viw >> 4 & 7;
            let mut mw1 = (viw >> 7 & 0x7F) as usize;
            let len = (viw >> 14 & 0x7F) as usize;
            if ty == 1 {
                // short instruction: this capcode joins a group whose message comes in frame `af`
                let af = (viw >> 10 & 0x7F) as i32;
                let g = (viw >> 17 & 0x7F) as usize;
                if g >= GROUP_COUNT || self.groups[g].len() >= GROUP_MAX_CODES {
                    continue;
                }
                self.groups[g].push(cap);
                self.group_frame[g] = af;
                // the C stores the current cycle and post-increments the frame's own cycle number; the next cycle is meant
                self.group_cycle[g] = if af > self.frameno as i32 { self.cycleno as i32 } else { ((self.cycleno + 1) % 16) as i32 };
                continue;
            }
            let mut mw2 = (mw1 + len).wrapping_sub(1);
            if mw1 == 0 && mw2 == 0 {
                continue;
            }
            if ty == 2 {
                (mw1, mw2) = (0, 0);
            }
            let (kind, text, frag) = match ty {
                0 | 5 => {
                    if mw1 >= PHASE_WORDS || mw2 >= PHASE_WORDS || mw1 > mw2 {
                        continue;
                    }
                    let (t, f) = alpha(&w, mw1, mw2);
                    ("alpha", t, Some(f))
                }
                3 | 4 | 7 => match numeric(&w, j, long, ty == 7) {
                    Some(t) => ("numeric", t, None),
                    None => continue,
                },
                2 => match tone(&w, j, long) {
                    Some(t) => ("tone", t, None),
                    None => continue,
                },
                _ => {
                    if mw1 >= PHASE_WORDS || mw2 >= PHASE_WORDS || mw1 > mw2 {
                        continue;
                    }
                    ("unknown", w[mw1..=mw2].iter().map(|x| format!("{x:08x}")).collect::<Vec<_>>().join(" "), None)
                }
            };
            let mut f = json!({ "capcode": format!("{cap:09}"), "type": kind, "text": text, "baud": self.sync_baud, "levels": self.levels, "phase": ph.to_string(), "cycle": self.cycleno, "frame": self.frameno });
            if let Some(fr) = frag {
                f["frag"] = json!(fr.to_string());
            }
            if group && kind == "alpha" {
                let g = (cap - GROUP_ADDR_MIN) as usize;
                f["group"] = json!(self.groups[g].iter().map(|c| format!("{c:09}")).collect::<Vec<_>>());
                self.groups[g].clear();
                (self.group_frame[g], self.group_cycle[g]) = (-1, -1);
            }
            let mut r = json!({ "schema": "flex.page", "key": format!("{cap:09}"), "ttl_s": TTL_S, "fields": f });
            if self.hz != 0.0 {
                r["hz"] = json!(self.hz);
            }
            self.out.push(r);
        }
    }
}

/// parse_alphanumeric(): the text and the fragment flag (K complete, F fragment, C continuation).
fn alpha(w: &[u32], mw1: usize, mw2: usize) -> (String, char) {
    let frag = w[mw1] >> 11 & 3;
    let cont = w[mw1] >> 10 & 1;
    let flag = if cont == 1 { 'F' } else if frag == 3 { 'K' } else { 'C' };
    let mut s = String::new();
    for (i, &dw) in w.iter().enumerate().take(mw2 + 1).skip(mw1 + 1) {
        for (k, sh) in [0, 7, 14].into_iter().enumerate() {
            if k == 0 && i == mw1 + 1 && frag == 3 {
                continue;
            }
            let ch = (dw >> sh & 0x7F) as u8;
            if ch != 0x03 {
                s.push(ch as char);
            }
        }
    }
    (s, flag)
}

/// parse_numeric(): BCD digits from the message words (or the long address's second word first).
fn numeric(w: &[u32], j: usize, long: bool, numbered: bool) -> Option<String> {
    let mut w1 = (w[j] >> 7) as usize;
    let mut w2 = w1 >> 7;
    w1 &= 0x7F;
    w2 = (w2 & 7) + w1;
    if w1 >= PHASE_WORDS || w2 >= PHASE_WORDS || (long && j + 1 >= PHASE_WORDS) {
        return None;
    }
    let mut dw = if long {
        w[j + 1]
    } else {
        let d = w[w1];
        w1 += 1;
        w2 += 1;
        d
    };
    let (mut digit, mut count, mut s) = (0u8, if numbered { 14 } else { 6 }, String::new());
    #[allow(clippy::needless_range_loop)] // the next word is read after the current one, as the C does
    for i in w1..=w2 {
        for _ in 0..21 {
            digit = (digit >> 1) & 0x0F;
            if dw & 1 == 1 {
                digit ^= 0x08;
            }
            dw >>= 1;
            count -= 1;
            if count == 0 {
                if digit != 0x0C {
                    s.push(BCD[digit as usize] as char);
                }
                count = 4;
            }
        }
        if i < w2 {
            dw = w[i];
        }
    }
    Some(s)
}

/// parse_tone_only(): the optional BCD digits of a tone page.
fn tone(w: &[u32], j: usize, long: bool) -> Option<String> {
    if long && j + 1 >= PHASE_WORDS {
        return None;
    }
    let mut s = String::new();
    if w[j] >> 7 & 3 == 0 {
        for i in (9..=17).step_by(4) {
            s.push(BCD[(w[j] >> i & 0xF) as usize] as char);
        }
        if long {
            for i in (0..=16).step_by(4) {
                s.push(BCD[(w[j + 1] >> i & 0xF) as usize] as char);
            }
        }
    }
    Some(s)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A raw s16 little-endian file of the pack's test data as samples.
    pub fn s16(name: &str) -> Vec<f32> {
        let b = std::fs::read(format!("{}/tests/data/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap();
        b.chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0).collect()
    }

    fn pages(audio: &[f32], rate: f64) -> Vec<Value> {
        let mut c = Core::new(rate);
        for &x in audio {
            c.sample(x as f64);
        }
        c.out
    }

    #[test]
    fn bch_corrects_two() {
        let data = 0x12345u32;
        let p = (0..1024u32).find(|p| syndrome(data | p << 21) == 0).unwrap();
        let cw = data | p << 21;
        assert_eq!(bch_fix(cw ^ 1 << 3 ^ 1 << 27), Some(cw));
        assert_eq!(bch_fix(cw ^ 1 << 30), Some(cw));
        assert_ne!(bch_fix(cw ^ 7), Some(cw)); // 3 errors: beyond the code
    }

    #[test]
    fn multimon_reference_files() {
        // multimon-ng's test/samples/bch_reference (22050 Hz s16, gen-ng's 1600/2 FSK) and what run_tests.sh expects
        for (file, cap, text) in [("flex_clean.raw", "000123456", "FLEX_REF_CLEAN"), ("flex_2bit.raw", "000345678", "FLEX_REF_2BIT")] {
            let p = pages(&s16(file), 22050.0);
            assert!(p.iter().any(|r| r["key"] == cap && r["fields"]["capcode"] == cap && r["fields"]["type"] == "alpha" && r["fields"]["text"].as_str().unwrap().contains(text)), "{file}: {p:?}");
            assert!(p.iter().all(|r| r["schema"] == "flex.page" && r["fields"]["baud"] == 1600 && r["fields"]["levels"] == 2));
        }
    }

    #[test]
    fn through_fm_iq() {
        // the clean file as a transmitter would send it: FM at ±4.8 kHz, 48 kHz IQ, the channel 2 kHz off centre
        let a = s16("flex_clean.raw");
        let peak = a.iter().fold(0f32, |m, x| m.max(x.abs()));
        let (rate, n) = (48000.0, (a.len() as f64 * 48000.0 / 22050.0) as usize);
        let mut rng = crate::dsp::Rng(7);
        let (mut ph, mut iq) = (0f64, Vec::with_capacity(2 * n));
        for i in 0..n {
            let t = i as f64 * 22050.0 / rate;
            let k = (t as usize).min(a.len() - 2);
            let v = a[k] as f64 + (a[k + 1] - a[k]) as f64 * (t - k as f64);
            ph += 2.0 * std::f64::consts::PI * (4800.0 * v / peak as f64 + 2000.0) / rate;
            iq.push(ph.cos() as f32 + 0.2 * rng.gauss());
            iq.push(ph.sin() as f32 + 0.2 * rng.gauss());
        }
        let mut node = Flex::default();
        let mut recs = vec![];
        for b in iq.chunks(4800) {
            node.push("in", b, Meta { rate, center: 929.6125e6 });
            recs.extend(node.take());
        }
        let r = recs.iter().find(|r| r.1["key"] == "000123456").expect("a page");
        assert_eq!(r.0, "out");
        assert_eq!(r.1["hz"], 929.6125e6);
        assert!(r.1["fields"]["text"].as_str().unwrap().contains("FLEX_REF_CLEAN"));
    }
}
