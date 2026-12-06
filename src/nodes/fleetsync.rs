//! dec.fleetsync: Kenwood FleetSync II ANI, status, acknowledge, paging, emergency and GPS reports.
//!
//! Ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk): module/decode/fleetsync2/Fleetsync2Decoder.java,
//! Fleetsync2MessageProcessor.java, message/Fleetsync2Message.java, message/LocationReport.java, message/Status.java,
//! identifier/FleetsyncIdentifier.java, edac/CRCFleetsync.java and the FLEETSYNC2 pattern of bits/SyncPattern.java
//! (the AFSK demodulator and framer in afsk.rs).
//!
//! Copyright (C) 2014-2022 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//! under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of
//! the License, or (at your option) any later version.
//!
//! As SDRTrunk: FleetSync II only (no FleetSync I decoder there); the GPS layout is SDRTrunk's partial one, latitude
//! taken as north and longitude as west (its own TODO: the hemisphere bits are unknown), speed in the units sent.
use super::afsk::{val, Afsk1200, Resampler, SyncFramer, AFSK_RATE};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Fleetsync::default()) };

const MANIFEST: &str = r#"{"kind": "dec.fleetsync", "v": 1, "family": "Operador", "category": "Decoder: Tones and signalling", "name": "FleetSync I / II",
  "help": "Kenwood FleetSync II ANI, status, emergency and GPS", "icon": "radio", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}, {"id": "pos", "type": "position"}], "params": [],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["fleetsync", "kenwood", "ani", "fleet sync"]}"#;

/// Revs (0x0A) and sync 0x23EB.
pub const SYNC: &str = "01010 0010 0011 1110 1011";
const LEN: usize = 537;
const TTL_S: u32 = 60;

const CHECKS: [u16; 63] = [
    0x740A, 0x3A05, 0x6908, 0x3484, 0x1A42, 0x0D21, 0x729A, 0x394D, 0x68AC, 0x3456, 0x1A2B, 0x791F, 0x4885, 0x5048, 0x2824, 0x1412, 0x0A09,
    0x710E, 0x3887, 0x6849, 0x402E, 0x2017, 0x6401, 0x460A, 0x2305, 0x6588, 0x32C4, 0x1962, 0x0CB1, 0x7252, 0x3929, 0x689E, 0x344F, 0x6E2D,
    0x431C, 0x218E, 0x10C7, 0x7C69, 0x4A3E, 0x251F, 0x6685, 0x4748, 0x23A4, 0x11D2, 0x08E9, 0x707E, 0x383F, 0x6815, 0x4000, 0x2000, 0x1000,
    0x0800, 0x0400, 0x0200, 0x0100, 0x0080, 0x0040, 0x0020, 0x0010, 0x0008, 0x0004, 0x0002, 0x0001,
];

fn syndrome(b: &[u8]) -> u16 {
    (0..48).filter(|&i| b[i] == 1).fold(1, |c, i| c ^ CHECKS[i])
}

/// CRCFleetsync.check and Fleetsync2Message.detectAndCorrect on one 64-bit block: even parity and the 15-bit check;
/// a parity failure is repaired when the syndrome names one bit. True if the block passes (repaired or not).
fn block_ok(b: &mut [u8]) -> bool {
    let sent = val(b, 48, 63) as u16;
    if b.iter().filter(|x| **x == 1).count() % 2 == 0 {
        return syndrome(b) == sent;
    }
    let s = sent ^ syndrome(b);
    if s == 0 {
        b[63] ^= 1;
        return true;
    }
    if let Some(x) = CHECKS.iter().position(|&c| c == s) {
        b[x] ^= 1;
        return true;
    }
    false
}

#[derive(Default)]
struct Fleetsync {
    front: Option<(Resampler, Afsk1200, SyncFramer)>,
    a: Vec<f32>,
    s: Vec<bool>,
    msgs: Vec<(Vec<u8>, bool)>,
    out: Vec<(String, Value)>,
}

/// SDRTrunk's convertDDMToDD: DDMM as an integer and fractional minutes in 1/10000.
fn ddm(dm: u32, frac: u32) -> f64 {
    (dm / 100) as f64 + (dm % 100) as f64 / 60.0 + frac as f64 / 600000.0
}

/// A framed message → its record and, for a GPS report, its position.
pub fn records(mut m: Vec<u8>, out: &mut Vec<(String, Value)>) {
    let gps = m[35] == 1 && m[31] == 0; // an acknowledge wins, as getMessageType()
    let status = !gps && m[31] == 0 && m[30] == 1;
    let blocks = if gps { 8 } else if m[36] == 1 { 2 } else { 1 };
    let ok: Vec<bool> = (0..blocks).map(|x| block_ok(&mut m[21 + 64 * x..85 + 64 * x])).collect();
    if !ok[0] {
        return;
    }
    let fleet = val(&m, 37, 45) + 99;
    let from = format!("{fleet:03}:{:04}", val(&m, 45, 57) + 999);
    let to_fleet = if m[36] == 1 && ok.get(1) == Some(&true) { val(&m, 85, 93) + 99 } else { fleet };
    let to = format!("{to_fleet:03}:{:04}", val(&m, 57, 69) + 999);
    let (emergency, lone, paging) = (m[22] == 0, m[24] == 0, m[26] == 0);
    let ty = if m[31] == 1 {
        "ACK"
    } else if gps {
        "GPS"
    } else if m[30] == 1 {
        "STATUS"
    } else if m[29] == 1 {
        "ANI"
    } else if paging {
        "PAGE"
    } else if lone && emergency {
        "LONE_WORKER_EMERGENCY"
    } else {
        "UNKNOWN"
    };
    let mut f = json!({ "type": ty, "from": from, "to": to, "emergency": emergency, "lone_worker": lone, "paging": paging, "eot": m[27] == 0 });
    if status {
        f["status"] = json!(val(&m, 21, 28));
    }
    if gps && ok[3] && ok[4] {
        let (lat, lon) = (ddm(val(&m, 221, 237), val(&m, 238, 252)), -ddm(val(&m, 301, 317), val(&m, 318, 332)));
        let heading = val(&m, 353, 366);
        let track = (ok[5] && heading != 4095).then_some(heading as f64 / 10.0);
        (f["lat"], f["lon"], f["heading"]) = (json!(lat), json!(lon), json!(track));
        if ok[7] {
            f["speed"] = json!(val(&m, 484, 492) as f64 + val(&m, 492, 500) as f64 / 255.0);
        }
        out.push(("pos".into(), json!({ "id": from, "kind": "generic", "lat": lat, "lon": lon, "track": track, "label": from })));
    }
    out.push(("out".into(), json!({ "schema": "fleetsync.msg", "key": from, "ttl_s": TTL_S, "fields": f })));
}

impl Node for Fleetsync {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate < 4000.0 {
            return;
        }
        if self.front.as_ref().is_none_or(|f| f.0.rate != meta.rate) {
            self.front = Some((Resampler::new(meta.rate, AFSK_RATE, 3000.0), Afsk1200::new(false), SyncFramer::new(SYNC, LEN, 0, false)));
        }
        let (rs, afsk, fr) = self.front.as_mut().unwrap();
        self.a.clear();
        self.s.clear();
        rs.run(x, &mut self.a);
        afsk.run(&self.a, &mut self.s);
        for &s in &self.s {
            fr.bit(s, &mut self.msgs);
        }
        for (m, _) in self.msgs.drain(..) {
            records(m, &mut self.out);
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

    fn put(m: &mut [u8], a: usize, b: usize, v: u32) {
        for (i, x) in m[a..b].iter_mut().enumerate() {
            *x = ((v >> (b - a - 1 - i)) & 1) as u8;
        }
    }

    /// The transmitter side: fill the data bits, then each block's check and parity (CRCFleetsync's table).
    fn seal(m: &mut [u8], blocks: usize) {
        for x in 0..blocks {
            let b = &mut m[21 + 64 * x..85 + 64 * x];
            let c = syndrome(b) as u32;
            put(b, 48, 63, c);
            b[63] = (b[..63].iter().filter(|v| **v == 1).count() % 2) as u8;
        }
    }

    fn message(fleet: u32, from: u32, to: u32, flags: &[usize]) -> Vec<u8> {
        let mut m = vec![0u8; LEN];
        m[..21].copy_from_slice(&bits(SYNC));
        for &i in &[22, 24, 26, 27] {
            m[i] = 1; // no emergency, lone worker, paging; not end of transmission
        }
        for &i in flags {
            m[i] ^= 1;
        }
        put(&mut m, 37, 45, fleet - 99);
        put(&mut m, 45, 57, from - 999);
        put(&mut m, 57, 69, to - 999);
        m
    }

    fn run(tx: &[u8]) -> Vec<(String, Value)> {
        let mut pre = bits(&"10".repeat(10));
        pre.extend_from_slice(tx);
        pre.extend(vec![0; 60]);
        let audio = afsk(&pre, 1200.0, 1800.0, 48000.0, 0.1, 9);
        let mut n = Fleetsync::default();
        let mut r = vec![];
        for b in audio.chunks(4000) {
            n.push("in", b, Meta { rate: 48000.0, center: 0.0 });
            r.extend(n.take());
        }
        r
    }

    #[test]
    fn ani_and_gps_from_audio() {
        let mut ani = message(100, 1001, 1002, &[29]);
        seal(&mut ani, 1);
        ani[40] ^= 1; // one bit error, repaired
        let mut gps = message(123, 2345, 1000, &[35]);
        put(&mut gps, 221, 237, 4012); // 40°12'
        put(&mut gps, 238, 252, 3000); // .3'
        put(&mut gps, 301, 317, 7405); // 74°05'
        put(&mut gps, 318, 332, 1200);
        put(&mut gps, 353, 366, 2705);
        seal(&mut gps, 8);
        let r = run(&[ani.clone(), bits(&"10".repeat(20)), gps.clone()].concat());
        let msgs: Vec<&Value> = r.iter().filter(|x| x.0 == "out").map(|x| &x.1).collect();
        assert_eq!(msgs.len(), 2, "{r:?}");
        assert_eq!(msgs[0]["key"], "100:1001");
        assert_eq!(msgs[0]["fields"]["type"], "ANI");
        assert_eq!(msgs[0]["fields"]["to"], "100:1002");
        assert_eq!(msgs[0]["fields"]["emergency"], false);
        assert_eq!(msgs[1]["fields"]["type"], "GPS");
        let p = &r.iter().find(|x| x.0 == "pos").unwrap().1;
        assert_eq!(p["id"], "123:2345");
        assert!((p["lat"].as_f64().unwrap() - (40.0 + 12.3 / 60.0)).abs() < 1e-9);
        // SDRTrunk's longitude fraction runs into block 5's check bits (its TODO): it reads what the seal left there
        assert_eq!(p["lon"].as_f64().unwrap(), -ddm(7405, val(&gps, 318, 332)));
        assert_eq!(p["track"], 270.5);
    }

    #[test]
    fn status_and_bad_crc() {
        let mut st = message(200, 1500, 1600, &[30, 22]);
        put(&mut st, 21, 28, 0b0101010); // status overlaps the flags, as SDRTrunk reads it
        seal(&mut st, 1);
        let mut out = vec![];
        records(st.clone(), &mut out);
        assert_eq!(out[0].1["fields"]["type"], "STATUS");
        assert_eq!(out[0].1["fields"]["status"], 0b0101010);
        st[50] ^= 1;
        st[51] ^= 1; // two errors: dropped
        out.clear();
        records(st, &mut out);
        assert!(out.is_empty());
    }
}
