//! dec.edacs: the EDACS (Ericsson/GE/Harris) outbound control channel, metadata only (no voice, nothing decrypted).
//!
//! Ported from DSD-FME (https://github.com/lwvmobile/dsd-fme), src/edacs-fme.c: "EDACS-FME, a program for decoding
//! EDACS (ported to DSD-FME)", LWVMOBILE 2023 (from https://github.com/lwvmobile/edacs-fm, GPL-3.0), portions from
//! https://github.com/sp5wwp/ledacs (XTAL Labs / SP5WWP 2016, Unlicense), EDACS standard parsing rewritten to spec with
//! reverse-engineered EA messages by ilyacodes (2024). DSD-FME's COPYRIGHT puts this file under its ISC licence:
//!   Copyright (C) 2010 DSD Author. Permission to use, copy, modify, and/or distribute this software for any purpose
//!   with or without fee is hereby granted, provided that the above copyright notice and this permission notice appear
//!   in all copies. THE SOFTWARE IS PROVIDED "AS IS" AND ISC DISCLAIMS ALL WARRANTIES ...
//! Ported: the frame (9600 baud, sync 0x555557125555, two 40-bit messages each sent three times, the middle one
//! inverted, bit-voted), the BCH check, and the Standard/Networked and Extended Addressing (EA) messages that carry
//! system, site, call and unit metadata, with the ESK mask. Not ported: tuning to voice channels, audio, ProVoice.
//! The BCH(40,28) check is written here from its definition (the shortened BCH(63,51) code, t = 2, of GF(2^6) with
//! p(x) = x^6 + x + 1); DSD-FME's edacs-bch3.c (Morelos-Zaragoza's bch3, non-commercial terms) is not used.
use super::bits::{Front, Repeats};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Edacs::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.edacs",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: Digital voice",
  "name": "EDACS",
  "help": "EDACS (Ericsson/GE/Harris) trunking control channel: sites, calls, units (metadata only)",
  "icon": "radio-tower",
  "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}],
  "outputs": [{"id": "out", "type": "messages"}],
  "params": [{"id": "mode", "type": "enum", "name": "Mode", "default": "std", "options": [{"id": "std", "name": "Standard/Networked"}, {"id": "std_esk", "name": "Standard, ESK"}, {"id": "ea", "name": "Extended Addressing"}, {"id": "ea_esk", "name": "EA, ESK"}]}],
  "requires": {"rate_min": 48000, "tx": "never"},
  "cost": "light",
  "aliases": ["edacs", "ericsson", "ge", "harris", "trunking"]
}"#;

const SYNC: u64 = 0x5555_5712_5555;
const M48: u64 = (1 << 48) - 1;
const M40: u64 = (1 << 40) - 1;
/// g(x) = (x^6 + x + 1)(x^6 + x^4 + x^2 + x + 1), the generator of BCH(63,51) with t = 2 (octal 12471).
const G: u64 = 0o12471;

/// The 40-bit codeword of a 28-bit message: message · x^12 + (message · x^12 mod g(x)), bit j ↔ x^j.
pub fn bch(msg: u64) -> u64 {
    let mut r = (msg & 0xFFF_FFFF) << 12;
    for i in (12..40).rev() {
        if r >> i & 1 == 1 {
            r ^= G << (i - 12);
        }
    }
    (msg & 0xFFF_FFFF) << 12 | r
}

/// The three copies of a message (the second inverted), voted bit by bit (DSD-FME's edacsVoteFr).
fn vote(a: u64, b: u64, c: u64) -> u64 {
    let b = !b & M40;
    (a & b) | (a & c) | (b & c)
}

fn lcn_status(lcn: u64) -> Option<&'static str> {
    match lcn {
        26 | 27 => Some("reserved"),
        28 => Some("convert to callee"),
        29 => Some("queued"),
        30 => Some("busy"),
        31 => Some("denied"),
        _ => None,
    }
}

/// Agency-fleet-subfleet of an 11-bit standard group, the default 4:4:3 split ("AA-FFS").
fn afs(g: u64) -> String {
    format!("{:02}-{:02}{}", g >> 7, (g >> 3) & 0xF, g & 7)
}

/// A frame's message pair → its fields (None: not one of the metadata messages ported, or idle).
pub fn parse(m1: u64, m2: u64, ea: bool) -> Option<Value> {
    let mut f = if ea { parse_ea(m1, m2)? } else { parse_std(m1, m2)? };
    if let Some(s) = f["lcn"].as_u64().and_then(lcn_status) {
        f["lcn_status"] = json!(s);
    }
    Some(f)
}

fn parse_ea(m1: u64, m2: u64) -> Option<Value> {
    let (mt1, mt2) = (m1 >> 23 & 0x1F, m1 >> 19 & 0xF);
    let lcn = m1 >> 17 & 0x1F;
    Some(match (mt1, mt2) {
        (0x1F, 0x0) => json!({ "type": "test_call", "cc_lcn": m1 >> 13 & 0x1F, "lcn": m1 >> 7 & 0x1F }),
        (0x1F, 0x1) => json!({ "type": "adjacent_site", "site": m1 & 0xFF, "index": m1 >> 8 & 0xF, "lcn": m1 >> 12 & 0x1F }),
        (0x1F, 0x4) => {
            let status = m1 & 0xFF;
            json!({ "type": if status == 248 { "status_request" } else { "message_ack" }, "status": status, "unit": m2 & 0xFFFFF })
        }
        (0x1F, 0x7) => {
            let q = ["temporary disable", "corrupt personality", "revoke logical id", "re-enable"][(m2 >> 26 & 3) as usize];
            json!({ "type": "unit_enable", "action": q, "unit": m2 & 0xFFFFF })
        }
        (0x1F, 0x8) => json!({ "type": "system", "system": m1 & 0xFFFF, "cc_lcn": m2 & 0x1F }),
        (0x1F, 0xA) => json!({ "type": "site", "site": (m1 & 0x7000) >> 7 | (m1 & 0x1F), "area": m1 >> 5 & 0x7F }),
        (0x1F, _) => return None,
        (0x1, _) | (0x2, _) => json!({ "type": if mt1 == 1 { "tdma_group_call" } else { "data_group_call" }, "group": m1 & 0xFFFF, "unit": m2 & 0xFFFFF, "lcn": lcn }),
        (0x3, _) | (0x6, _) => json!({
            "type": "group_call", "digital": mt1 == 3, "update": m1 >> 16 & 1 == 1, "group": m1 & 0xFFFF, "unit": m2 & 0xFFFFF,
            "emergency": m2 >> 20 & 1 == 1, "lcn": lcn
        }),
        (0x10, _) => {
            let (target, source) = (m1 & 0xFFFFF, m2 & 0xFFFFF);
            let ty = if target == 0 && source == 0 { "test_call" } else { "individual_call" };
            json!({ "type": ty, "digital": m1 >> 21 & 1 == 1, "update": m1 >> 20 & 1 == 1, "target": target, "unit": source, "lcn": m2 >> 20 & 0x1F })
        }
        (0x19, _) => json!({ "type": "login", "group": m1 & 0xFFFF, "unit": m2 & 0xFFFFF }),
        _ => return None,
    })
}

fn parse_std(m1: u64, m2: u64) -> Option<Value> {
    let (mt_a, mt_b, mt_d) = (m1 >> 25 & 7, m1 >> 22 & 7, m1 >> 17 & 0x1F);
    Some(match mt_a {
        0..=3 => {
            let g = m1 & 0x7FF;
            json!({
                "type": "group_call", "digital": mt_a >= 2, "emergency": mt_a & 1 == 1, "group": g, "afs": afs(g),
                "unit": (m1 & 0x1FC0000) >> 11 | (m2 & 0xFE0000) >> 17, "lcn": m1 >> 12 & 0x1F
            })
        }
        6 => json!({ "type": "login", "group": m1 >> 14 & 0x7FF, "unit": m1 & 0x3FFF }),
        7 => match mt_b {
            0 => {
                let status = m1 >> 14 & 0xFF;
                json!({ "type": if status == 248 { "status_request" } else { "message_ack" }, "status": status, "unit": m1 & 0x3FFF })
            }
            3 => {
                let (mt_c, lcn, ind) = (m1 >> 20 & 3, m1 >> 15 & 0x1F, m1 >> 14 & 1 == 1);
                let digital = mt_c == 1 || mt_c == 3;
                if !ind {
                    let g = m1 & 0x7FF;
                    json!({ "type": "group_call", "update": true, "digital": digital, "emergency": m1 >> 13 & 1 == 1, "group": g, "afs": afs(g), "lcn": lcn })
                } else {
                    let (target, source) = (m1 & 0x3FFF, m2 & 0x3FFF);
                    let ty = if target == 0 && source == 0 { "test_call" } else { "individual_call" };
                    json!({ "type": ty, "update": true, "digital": digital, "target": target, "unit": source, "lcn": lcn })
                }
            }
            4 => json!({ "type": "assigned_id", "sgid": m1 >> 11 & 0x7FF, "group": m1 & 0x7FF }),
            5 => {
                let (target, source) = (m1 & 0x3FFF, m2 & 0x3FFF);
                let ty = if target == 0 && source == 0 { "test_call" } else { "individual_call" };
                json!({ "type": ty, "digital": m1 >> 14 & 1 == 1, "target": target, "unit": source, "lcn": m1 >> 15 & 0x1F })
            }
            7 => match mt_d {
                0x01 => json!({ "type": "adjacent_site", "site": m1 >> 4 & 0x1F, "index": m1 >> 9 & 7, "lcn": m1 >> 12 & 0x1F }),
                0x08..=0x0B => json!({ "type": "site", "site": m1 & 0x1F, "priority": m1 >> 9 & 7, "cc_lcn": m1 >> 12 & 0x1F, "failsoft": m1 >> 6 & 1 == 1 }),
                _ => return None,
            },
            _ => return None,
        },
        _ => return None,
    })
}

#[derive(Default)]
enum Sync {
    #[default]
    Hunt,
    Frame(u8),
}

pub struct Edacs {
    front: Front,
    sr: u64,
    sync: Sync,
    frame: Vec<u8>,
    ea: bool,
    esk: u64,
    hz: f64,
    seen: Repeats,
    out: Vec<(String, Value)>,
}

impl Default for Edacs {
    fn default() -> Self {
        Edacs { front: Front::new(9600.0, 15e3), sr: 0, sync: Sync::Hunt, frame: vec![], ea: false, esk: 0, hz: 0.0, seen: Repeats::new(2.0), out: vec![] }
    }
}

impl Edacs {
    fn frame(&mut self) {
        let fr: Vec<u64> = self.frame.chunks(40).map(|c| c.iter().fold(0, |v, &b| v << 1 | b as u64)).collect();
        let (c1, c2) = (vote(fr[0], fr[1], fr[2]), vote(fr[3], fr[4], fr[5]));
        if bch(c1 >> 12) != c1 || bch(c2 >> 12) != c2 {
            return;
        }
        let esk = self.esk << 20;
        let Some(mut f) = parse((c1 >> 12) ^ esk, (c2 >> 12) ^ esk, self.ea) else { return };
        if !self.seen.fresh(f.to_string(), self.front.t) {
            return;
        }
        f["raw"] = json!(format!("{:07X} {:07X}", c1 >> 12, c2 >> 12));
        let key = f["type"].clone();
        self.out.push(("out".into(), json!({ "schema": "edacs.msg", "key": key, "ttl_s": 60, "hz": self.hz, "fields": f })));
    }
}

impl Node for Edacs {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        self.hz = meta.center;
        self.front.push(x, meta);
        for i in 0..self.front.bits.len() {
            let b = self.front.bits[i];
            if let Sync::Frame(inv) = self.sync {
                self.frame.push(b ^ inv);
                if self.frame.len() == 240 {
                    self.frame();
                    (self.frame, self.sync, self.sr) = (vec![], Sync::Hunt, 0);
                }
                continue;
            }
            self.sr = (self.sr << 1 | b as u64) & M48;
            // DSD-FME matches the sync exactly; two bit errors are let through here (the BCH still has to pass)
            if (self.sr ^ SYNC).count_ones() <= 2 {
                self.sync = Sync::Frame(0);
            } else if (self.sr ^ !SYNC & M48).count_ones() <= 2 {
                self.sync = Sync::Frame(1);
            }
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        if id == "mode" {
            let m = v.as_str().unwrap_or("std");
            (self.ea, self.esk) = (m.starts_with("ea"), if m.ends_with("_esk") { 0xA0 } else { 0 });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::fsk_iq;

    /// Antennaut-side transmitter: sync, then each message's codeword three times (the middle inverted).
    fn tx(pairs: &[(u64, u64)], esk: u64) -> Vec<u8> {
        let mut r = crate::dsp::Rng(3);
        let mut bits: Vec<u8> = (0..300).map(|_| (r.next() > 0.5) as u8).collect();
        let put = |bits: &mut Vec<u8>, v: u64, n: usize| bits.extend((0..n).rev().map(|i| (v >> i & 1) as u8));
        for &(m1, m2) in pairs {
            put(&mut bits, SYNC, 48);
            for m in [m1, m2] {
                let c = bch(m ^ esk << 20);
                put(&mut bits, c, 40);
                put(&mut bits, !c & M40, 40);
                put(&mut bits, c, 40);
            }
        }
        bits.extend((0..300).map(|_| (r.next() > 0.5) as u8));
        bits
    }

    fn run(node: &mut Edacs, iq: &[f32]) -> Vec<Value> {
        let mut out = vec![];
        for b in iq.chunks(8192) {
            node.push("in", b, Meta { rate: 96000.0, center: 851.0125e6 });
            out.extend(node.take().into_iter().map(|r| r.1));
        }
        out
    }

    #[test]
    fn the_generator_has_the_four_roots() {
        // g(α^i) = 0 for i = 1..4 in GF(64) with α^6 = α + 1
        let mul = |a: u32, b: u32| {
            let (mut a, mut b, mut r) = (a, b, 0u32);
            while b != 0 {
                if b & 1 == 1 {
                    r ^= a;
                }
                b >>= 1;
                a <<= 1;
                if a & 0x40 != 0 {
                    a ^= 0x43;
                }
            }
            r
        };
        for i in 1..=4 {
            let mut x = 1;
            for _ in 0..i {
                x = mul(x, 2);
            }
            let (mut v, mut p) = (0, 1);
            for j in 0..13 {
                if G >> j & 1 == 1 {
                    v ^= p;
                }
                p = mul(p, x);
            }
            assert_eq!(v, 0, "α^{i}");
        }
        assert_eq!(bch(0x1234567) >> 12, 0x1234567);
    }

    #[test]
    fn ea_and_standard_messages_from_the_air() {
        // EA: system info, site, a digital group call with emergency; then the same call repeated (filtered)
        let call = (0x3 << 23 | 7 << 17 | 1234, 1 << 20 | 98765);
        let ea = [(0x1F << 23 | 0x8 << 19 | 0x0ABC, 3), (0x1F << 23 | 0xA << 19 | (2 << 12) | (5 << 5) | 0x11, 0), call, call];
        let mut node = Edacs::default();
        node.param("mode", &json!("ea_esk"));
        let iq = fsk_iq(&tx(&ea, 0xA0), 9600.0, 96000.0, 2400.0, -600.0, 0.15);
        let r = run(&mut node, &iq);
        let f: Vec<&Value> = r.iter().map(|r| &r["fields"]).collect();
        assert_eq!(f.len(), 3, "{r:?}");
        assert_eq!((f[0]["type"].as_str(), f[0]["system"].as_u64(), f[0]["cc_lcn"].as_u64()), (Some("system"), Some(0xABC), Some(3)));
        assert_eq!((f[1]["site"].as_u64(), f[1]["area"].as_u64()), (Some(0x51), Some(5)));
        assert_eq!(f[2]["type"], "group_call");
        assert_eq!((f[2]["group"].as_u64(), f[2]["unit"].as_u64(), f[2]["lcn"].as_u64()), (Some(1234), Some(98765), Some(7)));
        assert_eq!((f[2]["digital"].as_bool(), f[2]["emergency"].as_bool()), (Some(true), Some(true)));
        assert_eq!(r[2]["schema"], "edacs.msg");
        assert_eq!(r[2]["hz"], 851.0125e6);

        // Standard, received inverted: an analog group call (group 0x2A5 = 05-040... AFS 05-04 5) and a site id
        let std = [(0 << 25 | 0x15 << 18 | 9 << 12 | 0x2A5, 0x33 << 17), (7 << 25 | 7 << 22 | 0x09 << 17 | 4 << 12 | 2 << 9 | 0x13, 0)];
        let bits: Vec<u8> = tx(&std, 0).iter().map(|b| 1 - b).collect();
        let mut node = Edacs::default();
        let r = run(&mut node, &fsk_iq(&bits, 9600.0, 96000.0, 2400.0, 400.0, 0.15));
        let f: Vec<&Value> = r.iter().map(|r| &r["fields"]).collect();
        assert_eq!(f.len(), 2, "{r:?}");
        assert_eq!((f[0]["type"].as_str(), f[0]["group"].as_u64(), f[0]["afs"].as_str()), (Some("group_call"), Some(0x2A5), Some("05-045")));
        assert_eq!((f[0]["unit"].as_u64(), f[0]["lcn"].as_u64(), f[0]["digital"].as_bool()), (Some(0x15 << 7 | 0x33), Some(9), Some(false)));
        assert_eq!((f[1]["type"].as_str(), f[1]["site"].as_u64(), f[1]["cc_lcn"].as_u64(), f[1]["priority"].as_u64()), (Some("site"), Some(0x13), Some(4), Some(2)));
    }
}
