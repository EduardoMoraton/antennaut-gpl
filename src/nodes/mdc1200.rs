//! dec.mdc1200: Motorola MDC-1200 signalling (unit ID, PTT ID, emergency).
//!
//! Ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk): module/decode/mdc1200/MDCDecoder.java,
//! MDCMessageProcessor.java, MDCMessage.java, dsp/NRZDecoder.java and the MDC1200 pattern of bits/SyncPattern.java
//! (the AFSK demodulator and framer in afsk.rs).
//!
//! Copyright (C) 2014-2022 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//! under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of
//! the License, or (at your option) any later version.
//!
//! Chain as SDRTrunk's: AFSK 1200 (inverted) → NRZ integration (inverted) → 40-bit sync with up to 3 errors → 304 bits
//! → de-interleave → CRC, repaired by the convolutional parity when it fails. One change: the NRZ integration starts
//! from whatever came before the burst, so the burst may come out inverted; the inverted sync is searched too.
use super::afsk::{val, Afsk1200, Resampler, SyncFramer, AFSK_RATE};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Mdc::default()) };

const MANIFEST: &str = r#"{"kind": "dec.mdc1200", "v": 1, "family": "Operador", "category": "Decoder: Broadcast and tones", "name": "MDC-1200",
  "help": "Motorola MDC-1200 signalling: unit ID, PTT ID (ANI), emergency", "icon": "radio", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}], "params": [],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["mdc1200", "mdc", "motorola", "ptt id", "ani"]}"#;

pub const SYNC: &str = "0000011100001001001010100100010001101111"; // 0x07092A446F
const LEN: usize = 304;
const TTL_S: u32 = 60;

#[derive(Default)]
struct Mdc {
    front: Option<(Resampler, Afsk1200, SyncFramer)>,
    nrz: bool,
    a: Vec<f32>,
    s: Vec<bool>,
    msgs: Vec<(Vec<u8>, bool)>,
    out: Vec<(String, Value)>,
}

/// MDCMessageProcessor.deinterleave: 112 bits from `off`, read column-wise from 7 rows of 16.
fn deinterleave(m: &mut [u8], off: usize) {
    let mut d = [0u8; 112];
    let mut p = 0;
    for col in 0..16 {
        for row in 0..7 {
            d[p] = m[off + row * 16 + col];
            p += 1;
        }
    }
    m[off..off + 112].copy_from_slice(&d);
}

/// Reflected CRC-16/CCITT over data bits 0–31 (LSB first), inverted, against bits 32–47.
fn crc_ok(d: &[u8]) -> bool {
    let mut crc = 0u32;
    for &b in &d[..32] {
        let fb = (crc & 1) as u8 ^ b;
        crc >>= 1;
        if fb == 1 {
            crc ^= 0x8408;
        }
    }
    crc ^= 0xFFFF;
    crc == (0..16).fold(0, |v, x| v | (d[32 + x] as u32) << x)
}

const TAPS: [usize; 4] = [0, 2, 5, 6];

/// MDCMessage.checkAndCorrect: CRC, else flip each data bit that fails 3 of its 4 parity checks; the number of bits
/// corrected when the packet passes.
fn check(m: &mut [u8], off: usize) -> Option<u32> {
    let (mut d, p) = (m[off..off + 56].to_vec(), &m[off + 56..off + 112]);
    if crc_ok(&d) {
        return Some(0);
    }
    let mut syn: Vec<bool> = (0..56).map(|x| TAPS.iter().filter(|&&t| x >= t).fold(p[x] == 1, |c, &t| c ^ (d[x - t] == 1))).collect();
    let mut n = 0;
    for (x, dx) in d.iter_mut().enumerate() {
        let ts: Vec<usize> = TAPS.iter().map(|t| x + t).filter(|&i| i < 56).collect();
        if ts.len() >= 3 && ts.iter().filter(|&&i| syn[i]).count() >= 3 {
            *dx ^= 1;
            n += 1;
            ts.iter().for_each(|&i| syn[i] = !syn[i]);
        }
    }
    if n > 0 && crc_ok(&d) {
        m[off..off + 56].copy_from_slice(&d);
        return Some(n);
    }
    None
}

/// BinaryMessage.getInt over a list of bit indices, the first most significant.
fn int(m: &[u8], idx: &[usize]) -> u32 {
    idx.iter().fold(0, |v, &i| v << 1 | m[i] as u32)
}

/// A framed burst → its record (MDCMessage's fields), if its first packet passes the CRC.
pub fn record(mut m: Vec<u8>) -> Option<Value> {
    deinterleave(&mut m, 40);
    deinterleave(&mut m, 192);
    let corrected = check(&mut m, 40)?;
    let opcode = int(&m, &[47, 46, 45, 44, 43, 42, 41, 40]);
    let unit = int(&m, &[63, 62, 61, 60, 59, 58, 57, 56, 71, 70, 69, 68, 67, 66, 65, 64]);
    let emergency = m[48] == 1;
    let ty = match opcode {
        0 if emergency => "EMERGENCY",
        0 | 1 => "ANI",
        _ => "UNKNOWN",
    };
    let unit = format!("{unit:04X}");
    let fields = json!({
        "unit": unit, "type": ty, "opcode": opcode, "arg": val(&m, 49, 55), "emergency": emergency, "bot": m[55] == 1,
        "packet": if m[47] == 1 { "DATA" } else { "CMND" }, "ack": m[46] == 1, "dir": if m[45] == 1 { "OUT" } else { "IN" },
        "corrected": corrected,
    });
    Some(json!({ "schema": "mdc1200.msg", "key": unit, "ttl_s": TTL_S, "fields": fields }))
}

impl Node for Mdc {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate < 4000.0 {
            return;
        }
        if self.front.as_ref().is_none_or(|f| f.0.rate != meta.rate) {
            self.front = Some((Resampler::new(meta.rate, AFSK_RATE, 3000.0), Afsk1200::new(true), SyncFramer::new(SYNC, LEN, 3, true)));
        }
        let (rs, afsk, fr) = self.front.as_mut().unwrap();
        self.a.clear();
        self.s.clear();
        rs.run(x, &mut self.a);
        afsk.run(&self.a, &mut self.s);
        for &s in &self.s {
            // NRZDecoder, MODE_INVERTED
            self.nrz ^= s;
            fr.bit(!self.nrz, &mut self.msgs);
        }
        for (m, _) in self.msgs.drain(..) {
            if let Some(r) = record(m) {
                self.out.push(("out".into(), r));
            }
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::afsk::{afsk, bits};

    fn lsb(v: u32, n: usize) -> Vec<u8> {
        (0..n).map(|i| ((v >> i) & 1) as u8).collect()
    }

    /// The transmitter side: opcode, argument byte, unit → sync + interleaved packet (data, CRC, status, parity).
    fn burst(op: u32, arg: u32, unit: u32) -> Vec<u8> {
        let mut d = [lsb(op, 8), lsb(arg, 8), lsb(unit >> 8, 8), lsb(unit & 0xFF, 8)].concat();
        let mut crc = 0u32;
        for &b in &d {
            let fb = (crc & 1) as u8 ^ b;
            crc >>= 1;
            if fb == 1 {
                crc ^= 0x8408;
            }
        }
        d.extend(lsb(crc ^ 0xFFFF, 16));
        d.extend(lsb(0, 8));
        let p: Vec<u8> = (0..56).map(|x| TAPS.iter().filter(|&&t| x >= t).fold(0, |c, &t| c ^ d[x - t])).collect();
        let pk = [d, p].concat();
        let mut il = vec![0u8; 112];
        for col in 0..16 {
            for row in 0..7 {
                il[row * 16 + col] = pk[col * 7 + row];
            }
        }
        [bits(SYNC), il].concat()
    }

    /// Decoded bits o → tones: o_n = o_{n-1} ^ s_n, s = 1 at 1800 Hz (the inverted AFSK of the receiver).
    /// `flip`: one extra symbol first, which inverts everything the receiver integrates after it.
    fn modulate(o: &[u8], flip: bool, rate: f64, noise: f32) -> Vec<f32> {
        let mut prev = 0;
        let mut s: Vec<u8> = vec![0; 8];
        s.push(flip as u8);
        s.extend(o.iter().map(|&b| {
            let s = b ^ prev;
            prev = b;
            s
        }));
        afsk(&s, 1800.0, 1200.0, rate, noise, 3)
    }

    fn run(audio: &[f32], rate: f64) -> Vec<Value> {
        let mut n = Mdc::default();
        let mut r = vec![];
        for b in audio.chunks(4800) {
            n.push("in", b, Meta { rate, center: 0.0 });
            r.extend(n.take().into_iter().map(|x| x.1));
        }
        r
    }

    #[test]
    fn ani_and_emergency_from_audio() {
        let pre = bits(&"01".repeat(12));
        let pad = vec![0u8; 200];
        let o = [pre.clone(), burst(0x01, 0x80, 0x1234), pad.clone(), pre.clone(), burst(0x00, 0x81, 0x0A0B), pad.clone()].concat();
        for flip in [false, true] {
            let r = run(&modulate(&o, flip, 48000.0, 0.1), 48000.0);
            assert_eq!(r.len(), 2, "flip {flip}: {r:?}");
            assert_eq!(r[0]["key"], "1234");
            assert_eq!(r[0]["fields"]["type"], "ANI");
            assert_eq!(r[0]["fields"]["opcode"], 1);
            assert_eq!(r[0]["fields"]["bot"], true);
            assert_eq!(r[1]["fields"]["unit"], "0A0B");
            assert_eq!(r[1]["fields"]["type"], "EMERGENCY");
        }
    }

    #[test]
    fn parity_repairs_bit_errors() {
        let mut m = burst(0x01, 0x80, 0xBEEF);
        m.resize(LEN, 0);
        // errors in the interleaved packet: data bits 3 and 30 after de-interleaving
        for x in [3usize, 30] {
            let (col, row) = (x / 7, x % 7);
            m[40 + row * 16 + col] ^= 1;
        }
        let r = record(m).unwrap();
        assert_eq!(r["key"], "BEEF");
        assert_eq!(r["fields"]["corrected"], 2);
    }
}
