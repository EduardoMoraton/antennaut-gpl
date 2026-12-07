//! dec.chirpchat: SDRangel's ChirpChat, text (or LoRa-coded bytes) sent as chirps.
//!
//! Ported from SDRangel (https://github.com/f4exb/sdrangel), plugins/channelrx/demodchirpchat: chirpchatdemodsink.cpp
//! (the receiver, in css.rs), chirpchatdemoddecoder.cpp, chirpchatdemoddecoderascii.cpp, chirpchatdemoddecodertty.cpp,
//! chirpchatdemoddecoderlora.cpp/.h ("Inspired by: https://github.com/myriadrf/LoRa-SDR") and chirpchatdemodsettings.cpp,
//! Copyright (C) 2019-2020 Edouard Griffiths, F4EXB; and the transmitter's encoder plugins/channeltx/modchirpchat/
//! chirpchatmodencoderlora.cpp/.h (same author) for the tests. GNU General Public License v3 or any later version.
//!
//! Ported: the ASCII (7 bits per symbol) and TTY (Baudot, 5 bits per symbol) codings and SDRangel's LoRa coding: gray
//! mapping, diagonal interleaving, Hamming 4/5…4/8, the SX1272 whitening and CRC reverse-engineered by LoRa-SDR, the
//! explicit header. Not ported: the FT coding (FT8's LDPC and message packing).
use super::css::{Css, Framing, Packet};
use crate::dsp::{Channel, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(ChirpChat::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.chirpchat",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: LoRa",
  "name": "ChirpChat",
  "help": "SDRangel's ChirpChat: text or LoRa-coded messages sent as chirps",
  "icon": "message-square",
  "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}],
  "outputs": [{"id": "out", "type": "text"}],
  "params": [
    {"id": "coding", "type": "enum", "name": "Coding", "default": "lora", "options": [{"id": "lora", "name": "LoRa"}, {"id": "ascii", "name": "ASCII"}, {"id": "tty", "name": "TTY"}]},
    {"id": "bw", "type": "number", "name": "Bandwidth", "unit": "Hz", "default": 3125, "min": 375, "max": 500000},
    {"id": "sf", "type": "number", "name": "Spread factor", "default": 7, "min": 5, "max": 12},
    {"id": "de", "type": "number", "name": "DE bits", "default": 0, "min": 0, "max": 4},
    {"id": "offset", "type": "number", "name": "Offset", "unit": "Hz", "default": 0},
    {"id": "preamble", "type": "number", "name": "Preamble chirps", "default": 8, "min": 4, "max": 64},
    {"id": "header", "type": "bool", "name": "Header", "default": true},
    {"id": "cr", "type": "number", "name": "Parity bits", "default": 1, "min": 0, "max": 4},
    {"id": "length", "type": "number", "name": "Length", "unit": "B", "default": 32, "min": 1, "max": 255},
    {"id": "crc", "type": "bool", "name": "CRC", "default": true},
    {"id": "invert", "type": "bool", "name": "Invert ramps", "default": false}
  ],
  "requires": {"tx": "never"},
  "cost": "light",
  "aliases": ["chirpchat", "chirp", "css", "lora", "sdrangel"]
}"#;

// ---------- SDRangel's LoRa coding (chirpchatdemoddecoderlora) ----------

const HEADER_SYMBOLS: usize = 8;
const HEADER_CODEWORDS: usize = 5;

/// The coding of a LoRa packet. SDRangel sends every symbol with `bits` = SF − DE bits; real LoRa sends the first 8
/// symbols with SF − 2 bits (`hdr_bits`) whatever the payload uses.
#[derive(Clone, Copy, Debug)]
pub struct Lora {
    pub hdr_bits: usize,
    pub bits: usize,
    pub header: bool,
    pub cr: usize,
    pub len: usize,
    pub crc: bool,
}

#[derive(Debug, Default, Clone, PartialEq)]
pub struct LoraOut {
    pub bytes: Vec<u8>,
    pub len: usize,
    pub cr: usize,
    pub has_crc: bool,
    /// header parity: None no header, Some(true) good
    pub header_ok: Option<bool>,
    pub crc_ok: Option<bool>,
    /// payload FEC: 0 clean, 1 corrected, 2 errors left
    pub fec: u8,
}

fn gray(x: u16) -> u16 {
    x ^ (x >> 1)
}

/// diagonalDeinterleaveSx: blocks of 4 + `parity` symbols → `bits` codewords each.
fn deinterleave(syms: &[u16], bits: usize, parity: usize) -> Vec<u8> {
    let k = 4 + parity;
    let mut cw = vec![0u8; syms.len() / k * bits];
    for x in 0..syms.len() / k {
        for j in 0..k {
            for m in 0..bits {
                let i = (m + j) % bits;
                cw[x * bits + i] |= (((syms[x * k + j] >> m) & 1) as u8) << j;
            }
        }
    }
    cw
}

/// Sx1272ComputeWhiteningLfsr: two interleaved LFSRs, masked to the codeword's bits, from codeword `ofs`.
fn whiten(buf: &mut [u8], ofs: usize, parity: usize) {
    const SEED1: [u64; 2] = [0x6572D100E85C2EFF, 0xE85C2EFFFFFFFFFF];
    const SEED2: [u64; 2] = [0x05121100F8ECFEEF, 0xF8ECFEEFEFEFEFEF];
    let m = (0xffu32 >> (4 - parity.min(4))) as u8;
    let mut r = if parity == 1 { SEED2 } else { SEED1 };
    let step = |r: u64| (r >> 8) | (((r >> 32) ^ (r >> 24) ^ (r >> 16) ^ r) << 56);
    let mut i = 0;
    while i < ofs {
        r[i & 1] = step(r[i & 1]);
        i += 1;
    }
    for b in buf.iter_mut() {
        *b ^= (r[i & 1] as u8) & m;
        r[i & 1] = step(r[i & 1]);
        i += 1;
    }
}

fn bit(b: u8, i: u8) -> u8 {
    (b >> i) & 1
}

/// decodeHamming84sx → (nibble, error, uncorrectable)
fn hamming84(b: u8) -> (u8, bool, bool) {
    let p0 = bit(b, 0) ^ bit(b, 1) ^ bit(b, 2) ^ bit(b, 4);
    let p1 = bit(b, 1) ^ bit(b, 2) ^ bit(b, 3) ^ bit(b, 5);
    let p2 = bit(b, 0) ^ bit(b, 1) ^ bit(b, 3) ^ bit(b, 6);
    let p3 = bit(b, 0) ^ bit(b, 2) ^ bit(b, 3) ^ bit(b, 7);
    let parity = p0 | p1 << 1 | p2 << 2 | p3 << 3;
    match parity {
        0xD => ((b ^ 1) & 15, true, false),
        0x7 => ((b ^ 2) & 15, true, false),
        0xB => ((b ^ 4) & 15, true, false),
        0xE => ((b ^ 8) & 15, true, false),
        0 => (b & 15, false, false),
        1 | 2 | 4 | 8 => (b & 15, true, false),
        _ => (b & 15, true, true),
    }
}

/// decodeHamming74sx
fn hamming74(b: u8) -> (u8, bool) {
    let p0 = bit(b, 0) ^ bit(b, 1) ^ bit(b, 2) ^ bit(b, 4);
    let p1 = bit(b, 1) ^ bit(b, 2) ^ bit(b, 3) ^ bit(b, 5);
    let p2 = bit(b, 0) ^ bit(b, 1) ^ bit(b, 3) ^ bit(b, 6);
    match p0 | p1 << 1 | p2 << 2 {
        5 => ((b ^ 1) & 15, true),
        7 => ((b ^ 2) & 15, true),
        3 => ((b ^ 4) & 15, true),
        6 => ((b ^ 8) & 15, true),
        0 => (b & 15, false),
        _ => (b & 15, true),
    }
}

fn parity54(b: u8) -> (u8, bool) {
    let x = b ^ (b >> 2);
    let x = x ^ (x >> 1) ^ (b >> 4);
    (b & 15, x & 1 != 0)
}

fn parity64(b: u8) -> (u8, bool) {
    let x = b ^ (b >> 1) ^ (b >> 2);
    let y = x ^ b ^ (b >> 3);
    let (x, y) = (x ^ (b >> 4), y ^ (b >> 5));
    (b & 15, (x | y) & 1 != 0)
}

/// headerChecksum
fn header_checksum(h: &[u8]) -> u8 {
    let a = |i: u8| bit(h[0], 4 + i);
    let b = |i: u8| bit(h[0], i);
    let c = |i: u8| bit(h[1], i);
    (a(0) ^ a(1) ^ a(2) ^ a(3)) << 4
        | (a(3) ^ b(1) ^ b(2) ^ b(3) ^ c(0)) << 3
        | (a(2) ^ b(0) ^ b(3) ^ c(1) ^ c(3)) << 2
        | (a(1) ^ b(0) ^ b(2) ^ c(0) ^ c(1) ^ c(2)) << 1
        | (a(0) ^ b(1) ^ c(0) ^ c(1) ^ c(2) ^ c(3))
}

/// sx1272DataChecksum: CCITT CRC masked by an 8-bit LFSR.
pub fn lora_crc(data: &[u8]) -> u16 {
    let crc16 = |mut c: u16| {
        for _ in 0..8 {
            c = if c & 0x8000 != 0 { c << 1 ^ 0x1021 } else { c << 1 };
        }
        c
    };
    let xsum = |t: u8| (t.count_ones() & 1) as u8;
    let (mut res, mut v) = (0u16, 0xffu8);
    for &d in data {
        let c = crc16(res);
        v = xsum(v & 0xB8) | v << 1;
        res = c ^ d as u16;
    }
    res ^= v as u16;
    v = xsum(v & 0xB8) | v << 1;
    res ^ (v as u16) << 8
}

/// The header in the first 8 symbols: (length, parity bits, CRC on, parity ok, checksum ok).
fn lora_header(syms: &[u16], hdr_bits: usize) -> (usize, usize, bool, bool, bool) {
    let g: Vec<u16> = syms[..HEADER_SYMBOLS].iter().map(|&s| gray(s)).collect();
    let cw = deinterleave(&g, hdr_bits, 4);
    let (mut bad, mut b) = (false, [0u8; 3]);
    let mut h = |i: usize| {
        let (v, _, u) = hamming84(cw.get(i).copied().unwrap_or(0));
        bad |= u;
        v
    };
    b[0] = h(1) | h(0) << 4;
    b[1] = h(2);
    b[2] = h(4) | h(3) << 4;
    let ok = b[2] ^ header_checksum(&b) == 0;
    (b[0] as usize, ((b[1] >> 1) & 7) as usize, b[1] & 1 != 0, !bad, ok)
}

impl Lora {
    /// The packet's length in symbols, once the header (if any) is in.
    pub fn total(&self, syms: &[u16]) -> Option<usize> {
        let (len, cr, crc) = if self.header {
            if syms.len() < HEADER_SYMBOLS || self.hdr_bits < HEADER_CODEWORDS {
                return None;
            }
            let (len, cr, crc, par, ok) = lora_header(syms, self.hdr_bits);
            if !(par && ok) || cr > 4 {
                return Some(HEADER_SYMBOLS);
            }
            (len, cr, crc)
        } else {
            (self.len, self.cr, self.crc)
        };
        let need = (len + if crc { 2 } else { 0 }) * 2 + if self.header { HEADER_CODEWORDS } else { 0 };
        Some(HEADER_SYMBOLS + need.saturating_sub(self.hdr_bits).div_ceil(self.bits.max(1)) * (4 + cr))
    }

    /// decodeBytes: symbols (values of `hdr_bits` bits for the first 8, `bits` after) → payload.
    pub fn decode(&self, syms: &[u16]) -> Option<LoraOut> {
        if syms.len() < HEADER_SYMBOLS || self.hdr_bits < 1 || self.bits < 1 {
            return None;
        }
        let mut o = LoraOut { len: self.len, cr: self.cr, has_crc: self.crc, ..Default::default() };
        if self.header {
            if self.hdr_bits < HEADER_CODEWORDS {
                return None;
            }
            let (len, cr, crc, par, ok) = lora_header(syms, self.hdr_bits);
            o.header_ok = Some(par && ok);
            (o.len, o.cr, o.has_crc) = (len, cr, crc);
            if !(par && ok) {
                return Some(o);
            }
        }
        if o.cr > 4 {
            return None;
        }
        let k = 4 + o.cr;
        let g: Vec<u16> = syms.iter().map(|&s| gray(s)).collect();
        let mut cw = deinterleave(&g[..HEADER_SYMBOLS], self.hdr_bits, 4);
        let skip = if self.header { HEADER_CODEWORDS } else { 0 };
        whiten(&mut cw[skip.min(self.hdr_bits)..], 0, 4);
        let mut rest: Vec<u16> = g[HEADER_SYMBOLS..].to_vec();
        rest.resize(rest.len().div_ceil(k) * k, 0);
        let mut cw2 = deinterleave(&rest, self.bits, o.cr);
        whiten(&mut cw2, self.hdr_bits.saturating_sub(skip), o.cr);
        cw.extend(cw2);

        let data_len = o.len + if o.has_crc { 2 } else { 0 };
        let first = if self.header { 3 } else { 0 };
        let mut bytes = vec![0u8; first + data_len];
        let (mut err, mut bad) = (false, false);
        let mut fec = |c: u8, header_block: bool| -> u8 {
            if header_block {
                let (v, e, u) = hamming84(c);
                err |= e;
                bad |= u;
                return v;
            }
            let (v, e) = match o.cr {
                1 => parity54(c),
                2 => parity64(c),
                3 => hamming74(c),
                4 => {
                    let (v, e, u) = hamming84(c);
                    bad |= u;
                    (v, e)
                }
                _ => (c & 15, false),
            };
            err |= e;
            v
        };
        // nibbles: the payload starts after the header's 5 codewords, at nibble 6 (byte 3)
        let mut d = 2 * first;
        let mut c = skip;
        while d < 2 * bytes.len() {
            let Some(&w) = cw.get(c) else {
                return None;
            };
            let v = fec(w, c < self.hdr_bits);
            bytes[d / 2] |= if d % 2 == 1 { v << 4 } else { v };
            d += 1;
            c += 1;
        }
        o.fec = if bad { 2 } else { err as u8 };
        let p = &bytes[first..];
        if o.has_crc {
            o.crc_ok = Some(lora_crc(&p[..o.len]) == u16::from_le_bytes([p[o.len], p[o.len + 1]]));
        }
        o.bytes = p[..o.len].to_vec();
        Some(o)
    }
}

// ---------- ASCII and TTY ----------

const TTY_LETTERS: &[u8; 32] = b"_E\nA SIU\rDRJNFCKTZLWHYPQOBG MXV ";
const TTY_FIGURES: &[u8; 32] = b"_3\n- \x0787\r$4',!:(5\")2#6019?& ./; ";

fn ascii(syms: &[u16]) -> String {
    syms.iter().map(|&s| (s & 0x7F) as u8).take_while(|&b| b != 0).map(|b| b as char).collect()
}

fn tty(syms: &[u16]) -> String {
    let mut fig = false;
    let mut s = String::new();
    for &v in syms {
        match (v & 0x1F) as u8 {
            0x1F => fig = false,
            0x1B => fig = true,
            c => s.push((if fig { TTY_FIGURES } else { TTY_LETTERS })[c as usize] as char),
        }
    }
    s
}

// ---------- the node ----------

#[derive(Clone, Copy, PartialEq, Debug)]
enum Coding {
    Lora,
    Ascii,
    Tty,
}

/// SDRangel's framing: every symbol is 2^DE bins, from bin 0.
pub struct Plain {
    de: u32,
    lora: Option<Lora>,
}

impl Framing for Plain {
    fn geom(&self, _i: usize) -> (usize, usize) {
        (1 << self.de, 0)
    }
    fn total(&self, syms: &[u16]) -> Option<usize> {
        self.lora.and_then(|l| l.total(syms))
    }
}

pub struct ChirpChat {
    coding: Coding,
    bw: f64,
    sf: u32,
    de: u32,
    offset: f64,
    preamble: usize,
    header: bool,
    cr: usize,
    len: usize,
    crc: bool,
    invert: bool,
    rate: f64,
    rx: Option<(Channel, Css<Plain>)>,
    y: Vec<C>,
    out: Vec<(String, Value)>,
}

impl Default for ChirpChat {
    fn default() -> Self {
        ChirpChat { coding: Coding::Lora, bw: 3125.0, sf: 7, de: 0, offset: 0.0, preamble: 8, header: true, cr: 1, len: 32, crc: true, invert: false, rate: 0.0, rx: None, y: vec![], out: vec![] }
    }
}

fn num(v: &Value) -> Option<f64> {
    v.as_f64().or_else(|| v.as_str().and_then(|s| s.parse().ok()))
}

impl ChirpChat {
    fn bits(&self) -> usize {
        (self.sf - self.de.min(self.sf - 1)) as usize
    }

    fn record(&mut self, p: Packet) {
        let bits = self.bits();
        let hz = p.cfo * self.bw / (1u64 << self.sf) as f64;
        let mut r = json!({ "coding": format!("{:?}", self.coding).to_lowercase(), "sf": self.sf, "bw": self.bw, "de": self.de, "hz": (hz * 10.0).round() / 10.0, "snr": (p.snr * 10.0).round() / 10.0, "symbols": p.syms.len() });
        match self.coding {
            Coding::Ascii | Coding::Tty => {
                if bits != if self.coding == Coding::Ascii { 7 } else { 5 } {
                    return;
                }
                let text = if self.coding == Coding::Ascii { ascii(&p.syms) } else { tty(&p.syms) };
                r["text"] = json!(text);
            }
            Coding::Lora => {
                if bits < 5 {
                    return;
                }
                let l = Lora { hdr_bits: bits, bits, header: self.header, cr: self.cr, len: self.len, crc: self.crc };
                let Some(o) = l.decode(&p.syms) else {
                    return;
                };
                if o.header_ok == Some(false) {
                    return;
                }
                r["text"] = json!(String::from_utf8_lossy(&o.bytes).trim_end_matches('\0'));
                r["bytes"] = json!(o.bytes.iter().map(|b| format!("{b:02x}")).collect::<String>());
                r["sync"] = json!(p.sync.map(|s| format!("{s:02x}")));
                r["len"] = json!(o.len);
                r["cr"] = json!(o.cr);
                r["crc_ok"] = json!(o.crc_ok);
                r["fec"] = json!(["ok", "corrected", "errors"][o.fec as usize]);
            }
        }
        self.out.push(("out".into(), r));
    }
}

impl Node for ChirpChat {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.rx.is_none() {
            self.rate = meta.rate;
            let lora = (self.coding == Coding::Lora).then(|| Lora { hdr_bits: self.bits(), bits: self.bits(), header: self.header, cr: self.cr, len: self.len, crc: self.crc });
            let mut css = Css::new(self.sf, self.coding == Coding::Lora, self.preamble, Plain { de: self.de, lora });
            css.inv = Some(self.invert);
            // up to 4 samples per chip: windows on a quarter-chip grid
            css.os = ((meta.rate / self.bw) as usize).clamp(1, 4);
            css.eom = (self.coding != Coding::Lora).then_some(6.0);
            self.rx = Channel::new(meta.rate, self.offset, self.bw * css.os as f64, self.bw).map(|c| (c, css));
        }
        let Some((ch, css)) = self.rx.as_mut() else {
            return;
        };
        self.y.clear();
        ch.run(x, &mut self.y);
        css.push(&self.y);
        let pk: Vec<Packet> = css.out.drain(..).collect();
        for p in pk {
            self.record(p);
        }
    }

    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }

    fn param(&mut self, id: &str, v: &Value) {
        match id {
            "coding" => self.coding = match v.as_str() { Some("ascii") => Coding::Ascii, Some("tty") => Coding::Tty, _ => Coding::Lora },
            "bw" => self.bw = num(v).filter(|b| *b > 0.0).unwrap_or(3125.0),
            "sf" => self.sf = num(v).unwrap_or(7.0).clamp(5.0, 12.0) as u32,
            "de" => self.de = num(v).unwrap_or(0.0).clamp(0.0, 4.0) as u32,
            "offset" => self.offset = num(v).unwrap_or(0.0),
            "preamble" => self.preamble = num(v).unwrap_or(8.0).clamp(4.0, 64.0) as usize,
            "header" => self.header = v.as_bool().unwrap_or(true),
            "cr" => self.cr = num(v).unwrap_or(1.0).clamp(0.0, 4.0) as usize,
            "length" => self.len = num(v).unwrap_or(32.0).clamp(1.0, 255.0) as usize,
            "crc" => self.crc = v.as_bool().unwrap_or(true),
            "invert" => self.invert = v.as_bool().unwrap_or(false),
            _ => return,
        }
        self.rx = None;
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::nodes::css::chirp_iq;

    fn bitv(x: u8, i: usize) -> u8 {
        (x >> i) & 1
    }
    pub fn enc84(x: u8) -> u8 {
        let d = |i| bitv(x, i);
        x & 15 | (d(0) ^ d(1) ^ d(2)) << 4 | (d(1) ^ d(2) ^ d(3)) << 5 | (d(0) ^ d(1) ^ d(3)) << 6 | (d(0) ^ d(2) ^ d(3)) << 7
    }
    fn enc74(x: u8) -> u8 {
        enc84(x) & 0x7F
    }
    fn enc64(b: u8) -> u8 {
        let x = b ^ (b >> 1) ^ (b >> 2);
        let y = x ^ b ^ (b >> 3);
        (x & 1) << 4 | (y & 1) << 5 | (b & 15)
    }
    fn enc54(b: u8) -> u8 {
        let x = b ^ (b >> 2);
        let x = x ^ (x >> 1);
        (b & 15) | ((x << 4) & 0x10)
    }

    /// SDRangel's ChirpChatModEncoderLoRa::encodeBytes, generalised to a first block of `hdr_bits` bits per symbol.
    pub fn lora_encode(payload: &[u8], hdr_bits: usize, bits: usize, header: bool, crc: bool, cr: usize) -> Vec<u16> {
        let mut bytes = payload.to_vec();
        if crc {
            bytes.extend(lora_crc(payload).to_le_bytes());
        }
        let mut cw: Vec<u8> = vec![];
        if header {
            let h = [payload.len() as u8, crc as u8 | (cr as u8) << 1, 0];
            let c = header_checksum(&h);
            for v in [h[0] >> 4, h[0] & 15, h[1] & 15, c >> 4, c & 15] {
                cw.push(enc84(v));
            }
        }
        let nib = |d: usize| if d % 2 == 1 { bytes[d / 2] >> 4 } else { bytes[d / 2] & 15 };
        let mut d = 0;
        let skip = cw.len();
        while cw.len() < hdr_bits {
            cw.push(if d < 2 * bytes.len() { enc84(nib(d)) } else { 0 });
            d += 1;
        }
        whiten(&mut cw[skip..], 0, 4);
        let mut rest = vec![];
        while d < 2 * bytes.len() {
            let v = nib(d);
            rest.push(match cr {
                1 => enc54(v),
                2 => enc64(v),
                3 => enc74(v),
                4 => enc84(v),
                _ => v,
            });
            d += 1;
        }
        rest.resize(rest.len().div_ceil(bits) * bits, 0);
        whiten(&mut rest, hdr_bits - skip, cr);
        // diagonalInterleaveSx
        let inter = |cw: &[u8], bits: usize, parity: usize| -> Vec<u16> {
            let k = 4 + parity;
            let mut s = vec![0u16; cw.len() / bits * k];
            for x in 0..cw.len() / bits {
                for j in 0..k {
                    for m in 0..bits {
                        let i = (m + j + bits) % bits;
                        s[x * k + j] |= (((cw[x * bits + i] >> j) & 1) as u16) << m;
                    }
                }
            }
            s
        };
        let mut syms = inter(&cw, hdr_bits, 4);
        syms.extend(inter(&rest, bits, cr));
        // grayToBinary16
        syms.iter()
            .map(|&s| {
                let mut n = s;
                n ^= n >> 8;
                n ^= n >> 4;
                n ^= n >> 2;
                n ^= n >> 1;
                n
            })
            .collect()
    }

    fn run(node: &mut ChirpChat, iq: &[f32], rate: f64) -> Vec<Value> {
        for b in iq.chunks(8192) {
            node.push("in", b, Meta { rate, center: 433e6 });
        }
        node.take().into_iter().map(|r| r.1).collect()
    }

    #[test]
    fn lora_coding_round_trips() {
        for (bits, cr, header, crc) in [(7, 1, true, true), (5, 4, true, false), (8, 2, false, true), (6, 3, false, false), (12, 4, true, true)] {
            let p = b"Hello ChirpChat 0123";
            let syms = lora_encode(p, bits, bits, header, crc, cr);
            let l = Lora { hdr_bits: bits, bits, header, cr, len: p.len(), crc };
            assert_eq!(l.total(&syms), Some(syms.len()), "{bits} {cr} {header}");
            let o = l.decode(&syms).unwrap();
            assert_eq!(o.bytes, p, "{bits} {cr} {header}");
            assert_eq!(o.crc_ok, crc.then_some(true));
            assert_eq!(o.fec, 0);
            // one flipped bit per codeword is corrected with 4/7 and 4/8
            if cr >= 3 {
                let mut s2 = syms.clone();
                s2[HEADER_SYMBOLS + 1] ^= 1 << 2;
                assert_eq!(l.decode(&s2).unwrap().bytes, p);
            }
        }
    }

    #[test]
    fn tty_and_ascii_tables() {
        assert_eq!(tty(&[0x14, 0x01, 0x12, 0x12, 0x18, 0x04, 0x1B, 0x17, 0x1F, 0x14]), "HELLO 1H");
        assert_eq!(ascii(&[72, 105, 0, 33]), "Hi");
    }

    #[test]
    fn radio_to_text() {
        // LoRa coding, SF 8, 7813 Hz, offset carrier with drift, noise
        let msg = b"CQ CQ de EA4XYZ IN80";
        let syms = lora_encode(msg, 8, 8, true, true, 1);
        let (bw, rate) = (7812.5, 48000.0);
        let iq = chirp_iq(8, bw, rate, 8, Some(0x34), 9, &syms, 180.0, 4.0, 0.037, 0.5, false);
        let mut n = ChirpChat::default();
        for (k, v) in [("bw", json!(bw)), ("sf", json!(8))] {
            n.param(k, &v);
        }
        let r = run(&mut n, &iq, rate);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["text"], "CQ CQ de EA4XYZ IN80");
        assert_eq!(r[0]["crc_ok"], true);
        assert_eq!(r[0]["sync"], "34");
        assert!((r[0]["hz"].as_f64().unwrap() - 180.0).abs() < 20.0, "{}", r[0]["hz"]);

        // ASCII, SF 9 DE 2 (7 bits), inverted ramps, at 96 kS/s with a 2 kHz offset channel
        let text = "Chirps carry this line of ASCII text";
        let syms: Vec<u16> = text.bytes().map(|b| (b as u16) << 2).collect();
        let iq = chirp_iq(9, 3125.0, 96000.0, 8, None, 8, &syms, 2000.0 + 60.0, -3.0, 0.11, 0.4, true);
        let mut n = ChirpChat::default();
        for (k, v) in [("coding", json!("ascii")), ("sf", json!(9)), ("de", json!(2)), ("offset", json!(2000)), ("invert", json!(true))] {
            n.param(k, &v);
        }
        let r = run(&mut n, &iq, 96000.0);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["text"], text);

        // TTY, SF 5 DE 0
        let syms: Vec<u16> = [0x14u16, 0x01, 0x12, 0x12, 0x18, 0x04, 0x1B, 0x17, 0x13, 0x01].to_vec();
        let iq = chirp_iq(5, 3125.0, 48000.0, 8, None, 8, &syms, -90.0, 0.0, 0.02, 0.2, false);
        let mut n = ChirpChat::default();
        for (k, v) in [("coding", json!("tty")), ("sf", json!(5))] {
            n.param(k, &v);
        }
        let r = run(&mut n, &iq, 48000.0);
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!(r[0]["text"], "HELLO 123");
    }
}
