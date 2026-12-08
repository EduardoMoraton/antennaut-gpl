//! dec.lojack: LoJack LJ-1200 tower commands (function, reply code, transponder address) and transponder bursts.
//!
//! Ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk): module/decode/lj1200/LJ1200Decoder.java,
//! LJ1200MessageProcessor.java, LJ1200Message.java, LJ1200TransponderMessage.java, LJ1200DecoderState.java,
//! FunctionAndReplyCode.java, edac/CRCLJ.java and the LJ1200 and LJ1200_TRANSPONDER patterns of bits/SyncPattern.java
//! (the AFSK demodulator and framer in afsk.rs).
//!
//! Copyright (C) 2014-2024 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//! under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of
//! the License, or (at your option) any later version.
//!
//! As SDRTrunk: AFSK 1200 (normal) → two 16-bit syncs, no bit errors → 80 bits. A tower message counts when CRCLJ
//! passes or repairs one bit; a transponder burst has no known check or fields and is only reported as heard. The
//! records go to this node's output and nowhere else: nothing here keeps or sends them.
use super::afsk::{int, val, Afsk1200, Resampler, SyncFramer, AFSK_RATE};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Lojack::default()) };

const MANIFEST: &str = r#"{"kind": "dec.lojack", "v": 1, "family": "Operador", "category": "Decoder: Tones and signalling", "name": "LoJack (LJ1200)",
  "help": "LoJack tower commands and transponder bursts", "icon": "car", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}], "params": [],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["lojack", "lj1200"]}"#;

pub const SYNC_TOWER: &str = "0101 0101 0000 1111"; // 0x550F
pub const SYNC_TRANSPONDER: &str = "0010 1010 1101 0101"; // 0x2AD5
const LEN: usize = 80;
const TTL_S: u32 = 60;

/// CRCLJ's checksum of each function and address bit (bit 32 first), then of each CRC bit.
const CHECKS: [u16; 48] = [
    0x26EA, 0x1375, 0xBE0B, 0xE8B4, 0x745A, 0x3A2D, 0xAAA7, 0xE2E2, 0x7171, 0x8F09, 0xF035, 0xCFAB, 0xD064, 0x6832, 0x3419, 0xADBD, 0xE16F,
    0xC706, 0x6383, 0x8670, 0x4338, 0x219C, 0x10CE, 0x0867, 0xB382, 0x59C1, 0x9B51, 0xFA19, 0xCABD, 0xD2EF, 0xDEC6, 0x6F63, 0x8000, 0x4000,
    0x2000, 0x1000, 0x0800, 0x0400, 0x0200, 0x0100, 0x0080, 0x0040, 0x0020, 0x0010, 0x0008, 0x0004, 0x0002, 0x0001,
];

const CODE: &[u8; 32] = b"0123456789ACDEFGHJKLMNPQRSTUVWXY";
const REPLY: [[usize; 5]; 5] = [[39, 38, 37, 36, 43], [42, 41, 40, 47, 46], [45, 44, 51, 50, 49], [48, 55, 54, 53, 52], [59, 58, 57, 56, 63]];
const FUNCTIONS: [&str; 16] = [
    "0-UNKNOWN", "1-SPEED UP", "2-TOWER TEST", "3-DEACTIVATE", "4-ACTIVATE", "5-TRANSPONDER TEST REPLY", "6-TRANSPONDER TEST COMMAND",
    "7-QUIET COMMAND", "8-UNKNOWN", "9-UNKNOWN", "A-UNKNOWN", "B-UNKNOWN", "C-ALT-DEACTIVATE", "D-UNKNOWN", "E-UNKNOWN", "F-TRACK PULSE",
];

#[derive(Default)]
struct Lojack {
    front: Option<(Resampler, Afsk1200, SyncFramer, SyncFramer)>,
    a: Vec<f32>,
    s: Vec<bool>,
    msgs: Vec<(Vec<u8>, bool)>,
    out: Vec<(String, Value)>,
}

/// The CRC bits 32-63 should give.
fn crc(m: &[u8]) -> u16 {
    (32..64).filter(|&i| m[i] == 1).fold(0, |c, i| c ^ CHECKS[i - 32])
}

/// CRCLJ.checkAndCorrect: Some(corrected) if the CRC passes or one bit (data or CRC) repairs it.
fn check(m: &mut [u8]) -> Option<bool> {
    let s = crc(m) ^ val(m, 64, 80) as u16;
    if s == 0 {
        return Some(false);
    }
    m[32 + CHECKS.iter().position(|&c| c == s)?] ^= 1;
    Some(true)
}

/// A framed message → its record (LJ1200MessageProcessor dispatching on the sync).
pub fn record(mut m: Vec<u8>) -> Option<Value> {
    if val(&m, 0, 16) == 0x2AD5 {
        return Some(json!({ "schema": "lojack.msg", "key": "transponder", "ttl_s": TTL_S, "fields": { "type": "TRANSPONDER TEST" } }));
    }
    let corrected = check(&mut m)?;
    let lsb = |a: usize, b: usize| (a..b).rev().fold(0, |v, i| v << 1 | m[i] as u32);
    let function = lsb(32, 36) as usize;
    let code: String = REPLY.iter().map(|r| CODE[int(&m, r) as usize] as char).collect();
    let site = function == 1 && int(&m, &REPLY[2]) == 31; // 'Y' in the middle
    let address = format!("{:07X}", lsb(36, 64));
    let mut f = json!({
        "type": "TOWER", "function": if site { "1Y-SITE ID" } else { FUNCTIONS[function] }, "address": address,
        "vrc": format!("{:02X}", lsb(16, 24)), "lrc": format!("{:02X}", lsb(24, 32)), "corrected": corrected,
    });
    f[if site { "site" } else { "reply" }] = json!(code);
    Some(json!({ "schema": "lojack.msg", "key": address, "ttl_s": TTL_S, "fields": f }))
}

impl Node for Lojack {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate < 4000.0 {
            return;
        }
        if self.front.as_ref().is_none_or(|f| f.0.rate != meta.rate) {
            let fr = |s| SyncFramer::new(s, LEN, 0, false);
            self.front = Some((Resampler::new(meta.rate, AFSK_RATE, 3000.0), Afsk1200::new(false), fr(SYNC_TOWER), fr(SYNC_TRANSPONDER)));
        }
        let (rs, afsk, tower, transponder) = self.front.as_mut().unwrap();
        self.a.clear();
        self.s.clear();
        rs.run(x, &mut self.a);
        afsk.run(&self.a, &mut self.s);
        for &s in &self.s {
            tower.bit(s, &mut self.msgs);
            transponder.bit(s, &mut self.msgs);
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

    /// (rate, tone offset Hz, clock error, noise σ): within what SDRTrunk's AFSK demodulator reads without bit errors
    const CONDITIONS: [(f64, f64, f64, f32); 3] = [(48000.0, 10.0, 0.0005, 0.1), (22050.0, -20.0, -0.001, 0.08), (8000.0, -10.0, 0.0005, 0.05)];

    /// The transmitter side, after LJ1200Message's layout and CRCLJ: fields LSB first, CRC MSB first.
    fn tower(function: u32, address: u32, vrc: u32, lrc: u32) -> Vec<u8> {
        let mut m = bits(SYNC_TOWER);
        for (v, n) in [(vrc, 8), (lrc, 8), (function, 4), (address, 28)] {
            m.extend((0..n).map(|i| ((v >> i) & 1) as u8));
        }
        let c = crc(&m);
        m.extend((0..16).rev().map(|i| ((c >> i) & 1) as u8));
        m
    }

    /// Audio at `rate` with `noise` (tones at 0.5), the tones `off` Hz away and the bit clock `clk` fast (a fraction).
    fn run(tx: &[u8], rate: f64, off: f64, clk: f64, noise: f32) -> Vec<Value> {
        let mut b = bits(&"10".repeat(16));
        b.extend_from_slice(tx);
        b.extend(vec![1; 40]);
        let audio = afsk(&b, 1200.0 + off, 1800.0 + off, rate / (1.0 + clk), noise, 1);
        let mut n = Lojack::default();
        let mut r = vec![];
        for blk in audio.chunks(3000) {
            n.push("in", blk, Meta { rate, center: 0.0 });
            r.extend(n.take().into_iter().map(|x| x.1));
        }
        r
    }

    #[test]
    fn tower_and_transponder_from_audio() {
        let mut rng = crate::dsp::Rng(5);
        let mut tp = bits(SYNC_TRANSPONDER);
        tp.extend((0..64).map(|_| (rng.next() > 0.5) as u8));
        let tx = [tower(4, 0x1234567, 0x5A, 0xC3), vec![1; 30], tp].concat();
        for (rate, off, clk, noise) in CONDITIONS {
            let r = run(&tx, rate, off, clk, noise);
            assert_eq!(r.len(), 2, "{rate} {off} {clk}: {r:?}");
            let f = &r[0]["fields"];
            assert_eq!(r[0]["key"], "1234567");
            assert_eq!(f["function"], "4-ACTIVATE");
            assert_eq!((&f["vrc"], &f["lrc"], &f["corrected"]), (&json!("5A"), &json!("C3"), &json!(false)));
            assert_eq!(f["reply"].as_str().unwrap().len(), 5);
            assert_eq!(r[1]["fields"]["type"], "TRANSPONDER TEST");
        }
    }

    #[test]
    fn site_id_one_error_repaired_two_dropped() {
        // reply digit 3 is bits 45, 44, 51, 50, 49 (address bits 9, 8, 15, 14, 13): all ones → 'Y'
        let mut m = tower(1, 1 << 9 | 1 << 8 | 0b111 << 13, 0, 0);
        let r = record(m.clone()).unwrap();
        assert_eq!(r["fields"]["function"], "1Y-SITE ID");
        assert_eq!(r["fields"]["site"], "00Y00");
        for e in [33, 50, 70] {
            let mut x = m.clone();
            x[e] ^= 1;
            let r = record(x).unwrap();
            assert_eq!((r["key"].clone(), r["fields"]["corrected"].clone()), (json!("000E300"), json!(true)), "bit {e}");
        }
        m[40] ^= 1;
        m[41] ^= 1;
        assert!(record(m).is_none());
    }
}
