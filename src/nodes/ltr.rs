//! dec.ltr: E. F. Johnson LTR, LTR-Net and Trident Passport trunking, from the subaudible 300 bit/s data in NFM audio.
//! Metadata only (channels, talkgroups, IDs).
//!
//! Ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk): module/decode/ltrstandard/LTRStandardDecoder.java,
//! LTRStandardMessageProcessor.java, message/LTRMessage.java; module/decode/ltrnet/LTRNetDecoder.java,
//! LTRNetMessageProcessor.java, message/LtrNetMessage.java, message/LtrNetMessageFactory.java,
//! message/osw/LtrNetOswMessage.java (and SiteId, NeighborId, RegistrationAccept, Frequency, FrequencyHigh,
//! FrequencyLow), message/isw/LtrNetIswMessage.java (and IswUniqueId, RegistrationRequestEsnHigh/Low);
//! module/decode/passport/PassportDecoder.java, PassportMessage.java; edac/CRCLTR.java, edac/CRCPassport.java and the
//! LTR_STANDARD_OSW/ISW and PASSPORT patterns of bits/SyncPattern.java.
//!
//! Copyright (C) 2014-2022 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//! under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of
//! the License, or (at your option) any later version.
//!
//! Not ported: SDRTrunk's 300 baud slope detector (dsp/fsk/LTRDecoder.java), whose thresholds depend on its own audio
//! scale; in its place a 400 Hz low-pass, DC removal and an integrate-and-dump slicer clocked from the zero crossings.
//! Passport channel numbers stay numbers (SDRTrunk's band plan lookup is not ported).
use super::afsk::{val, Resampler, SyncFramer};
use crate::dsp::lowpass;
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::collections::HashMap;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |p| Box::new(Ltr::new(p["system"].as_str().unwrap_or("ltr"))) };

const MANIFEST: &str = r#"{"kind": "dec.ltr", "v": 1, "family": "Operador", "category": "Decoder: Trunking", "name": "LTR / LTR-Net / Passport",
  "help": "E. F. Johnson LTR, LTR-Net and Passport trunking from the subaudible 300 bit/s data in NFM audio", "icon": "network", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}],
  "params": [{"id": "system", "type": "enum", "name": "System", "default": "ltr", "options": [{"id": "ltr", "name": "LTR"}, {"id": "ltrnet", "name": "LTR-Net"}, {"id": "passport", "name": "Passport"}]}],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["ltr", "ltr-net", "passport", "johnson", "trunking"]}"#;

pub const OSW: &str = "101011000";
pub const ISW: &str = "010100111";
const RATE: f64 = 8000.0;
const SPS: f32 = 8000.0 / 300.0;
const TTL_S: u32 = 60;

const CHECKS_LTR: [u8; 24] = [
    0x38, 0x1C, 0x0E, 0x46, 0x23, 0x51, 0x68, 0x75, 0x7A, 0x3D, 0x1F, 0x4F, 0x26, 0x52, 0x29, 0x15, 0x0B, 0x45, 0x62, 0x31, 0x19, 0x0D, 0x07, 0x43,
];
const CHECKS_PASSPORT: [u8; 51] = [
    0x6E, 0xBF, 0xD6, 0xE3, 0xF8, 0x7C, 0x3E, 0x97, 0xC2, 0xE9, 0x75, 0x3B, 0x94, 0x4A, 0xAD, 0x57, 0xA2, 0xD9, 0x6D, 0x37, 0x92, 0xC1, 0x61,
    0x31, 0x19, 0x0D, 0x07, 0x8A, 0xCD, 0x67, 0xBA, 0xD5, 0x6B, 0xBC, 0x5E, 0xA7, 0xDA, 0xE5, 0x73, 0xB0, 0x58, 0x2C, 0x16, 0x83, 0xC8, 0x64,
    0x32, 0x91, 0x49, 0x25, 0x13,
];

/// CRCLTR: the 7-bit check over bits 9–32.
fn ltr_check(m: &[u8]) -> u32 {
    (9..33).filter(|&i| m[i] == 1).fold(0, |c, i| c ^ CHECKS_LTR[i - 9] as u32)
}

/// CRCLTR.check: the outbound word must match; the inbound one may also carry the check inverted.
fn ltr_ok(m: &[u8], isw: bool) -> bool {
    let (c, t) = (ltr_check(m), val(m, 33, 40));
    c == t || (isw && c ^ 127 == t)
}

/// CRCPassport: the residual over bits 9–59 and the checksum in 60–67.
fn passport_residual(m: &[u8]) -> u32 {
    (9..60).filter(|&i| m[i] == 1).fold(0, |c, i| c ^ CHECKS_PASSPORT[i - 9] as u32) ^ val(m, 60, 68)
}

/// SDRTrunk's 300 baud subaudible data → bits (see the header for what differs).
struct Slicer {
    rs: Resampler,
    taps: Vec<f32>,
    hist: Vec<f32>,
    at: usize,
    dc: f32,
    prev: f32,
    phase: f32,
    acc: f32,
    buf: Vec<f32>,
}

impl Slicer {
    fn new(rate: f64) -> Self {
        let taps = lowpass(400.0 / RATE, 129);
        Slicer { rs: Resampler::new(rate, RATE, 3000.0), hist: vec![0.0; taps.len()], taps, at: 0, dc: 0.0, prev: 0.0, phase: 0.0, acc: 0.0, buf: vec![] }
    }

    fn run(&mut self, x: &[f32], out: &mut Vec<bool>) {
        self.buf.clear();
        self.rs.run(x, &mut self.buf);
        let l = self.taps.len();
        for i in 0..self.buf.len() {
            self.hist[self.at] = self.buf[i];
            self.at = (self.at + 1) % l;
            let y: f32 = self.taps.iter().enumerate().map(|(k, t)| t * self.hist[(self.at + k) % l]).sum();
            self.dc += (y - self.dc) / 4000.0;
            let v = y - self.dc;
            if (v >= 0.0) != (self.prev >= 0.0) {
                // a transition belongs on a symbol boundary: pull the clock toward it
                let e = if self.phase < SPS / 2.0 { -self.phase } else { SPS - self.phase };
                self.phase += 0.15 * e;
            }
            self.prev = v;
            self.phase += 1.0;
            self.acc += v;
            if self.phase >= SPS {
                out.push(self.acc > 0.0);
                self.acc = 0.0;
                self.phase -= SPS;
            }
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum System {
    Ltr,
    LtrNet,
    Passport,
}

struct Ltr {
    sys: System,
    rate: f64,
    slicer: Option<Slicer>,
    framers: Vec<(SyncFramer, bool)>,
    freq: HashMap<(bool, bool, u32), u32>,
    esn: [Option<String>; 2],
    b: Vec<bool>,
    msgs: Vec<(Vec<u8>, bool)>,
    out: Vec<(String, Value)>,
}

impl Ltr {
    fn new(system: &str) -> Self {
        let sys = match system {
            "ltrnet" => System::LtrNet,
            "passport" => System::Passport,
            _ => System::Ltr,
        };
        let framers = match sys {
            System::Passport => vec![(SyncFramer::new(OSW, 68, 0, false), false)],
            _ => vec![(SyncFramer::new(OSW, 40, 0, false), false), (SyncFramer::new(ISW, 40, 0, false), true)],
        };
        Ltr { sys, rate: 0.0, slicer: None, framers, freq: HashMap::new(), esn: [None, None], b: vec![], msgs: vec![], out: vec![] }
    }

    /// A 40- or 68-bit word → its record (None if its check fails or it is not a valid word).
    fn record(&mut self, mut m: Vec<u8>, isw: bool) -> Option<Value> {
        if self.sys == System::Passport {
            return passport(m);
        }
        if isw {
            m.iter_mut().for_each(|b| *b ^= 1); // the inbound word is the outbound one inverted
        }
        let (area, channel, home, group, free) = (val(&m, 9, 10), val(&m, 10, 15), val(&m, 15, 20), val(&m, 20, 28), val(&m, 28, 33));
        let ok = ltr_ok(&m, isw);
        let tg = format!("{area}-{home:02}-{group:03}");
        let mut f = json!({ "system": if self.sys == System::Ltr { "LTR" } else { "LTR-Net" }, "dir": if isw { "ISW" } else { "OSW" },
            "area": area, "channel": channel, "home": home, "group": group, "free": free, "talkgroup": tg });
        let ty = if self.sys == System::Ltr {
            if !ok {
                return None;
            }
            let valid = |c: u32| (1..=20).contains(&c);
            if valid(channel) && valid(home) && free <= 20 {
                if channel == free && group == 255 { "IDLE" } else { "CALL" }
            } else if channel == 31 && valid(home) && free <= 20 {
                "CALL_END"
            } else {
                "UNKNOWN"
            }
        } else {
            let ty = if isw { isw_type(channel, free) } else { osw_type(&m, channel, home, group) };
            let special = isw && val(&m, 33, 40) == 127 && (free == 31 || free == 23);
            if !ok && !special {
                return None;
            }
            match ty {
                "SITE_ID" => f["site"] = json!(val(&m, 23, 33)),
                "NEIGHBOR_ID" => (f["neighbor"], f["rank"]) = (json!(val(&m, 23, 33)), json!(val(&m, 15, 19) + 1)),
                "REGISTRATION_ACCEPT" | "UNIQUE_ID" => f["unit"] = json!(val(&m, 17, 33)),
                "REGISTRATION_REQUEST_ESN_HIGH" | "REGISTRATION_REQUEST_ESN_LOW" => {
                    let k = (ty == "REGISTRATION_REQUEST_ESN_LOW") as usize;
                    self.esn[k] = Some(format!("{:04X}", val(&m, 17, 33)));
                    if let [Some(h), Some(l)] = &self.esn {
                        f["esn"] = json!(format!("{h}{l}"));
                    }
                }
                "CALL_START" | "CALL_END" if isw => self.esn = [None, None],
                t if t.contains("FREQUENCY") => {
                    let (tx, high) = (t.starts_with("TRANSMIT"), t.ends_with("HIGH"));
                    let units = if high { val(&m, 29, 33) << 12 } else { val(&m, 21, 33) };
                    self.freq.insert((tx, high, home), units);
                    if let (Some(h), Some(l)) = (self.freq.get(&(tx, true, home)), self.freq.get(&(tx, false, home))) {
                        f["frequency_hz"] = json!(150_000_000 + (h + l) as u64 * 1250);
                    }
                }
                _ => {}
            }
            ty
        };
        f["type"] = json!(ty);
        Some(json!({ "schema": "ltr.msg", "key": tg, "ttl_s": TTL_S, "fields": f }))
    }
}

/// LtrNetOswMessage.getMessageType.
fn osw_type(m: &[u8], channel: u32, home: u32, group: u32) -> &'static str {
    if home != 31 && (channel > 20 || home > 20) {
        match channel {
            17 => "REGISTRATION_ACCEPT",
            18 => "SITE_ID",
            24 => if m[20] == 1 { "TRANSMIT_FREQUENCY_HIGH" } else { "TRANSMIT_FREQUENCY_LOW" },
            25 => if m[20] == 1 { "RECEIVE_FREQUENCY_HIGH" } else { "RECEIVE_FREQUENCY_LOW" },
            26 => "NEIGHBOR_ID",
            28 => if m[17] == 1 { "CHANNEL_MAP_HIGH" } else { "CHANNEL_MAP_LOW" },
            31 => "CALL_END",
            _ => "UNKNOWN",
        }
    } else if group == 255 {
        "SYSTEM_IDLE"
    } else {
        "CALL_START"
    }
}

/// LtrNetIswMessage.getMessageType.
fn isw_type(channel: u32, free: u32) -> &'static str {
    match (channel, free) {
        (31, _) => "CALL_END",
        (24, _) => "UNIQUE_ID",
        (27, _) => "REGISTRATION_REQUEST_ESN_LOW",
        (29, _) => "REGISTRATION_REQUEST_ESN_HIGH",
        (1..=20, 21) => "CALL_START",
        (1..=20, 23) => "CALL_END",
        (1..=20, 31) => "REQUEST_ACCESS",
        _ => "UNKNOWN",
    }
}

/// PassportMessage, after CRCPassport.correct (the residuals it knows flip the last checksum bits).
fn passport(mut m: Vec<u8>) -> Option<Value> {
    let flips: &[usize] = match passport_residual(&m) {
        1 | 136 | 153 => &[67],
        3 | 138 => &[66, 67],
        2 | 139 => &[66],
        140 => &[65, 67],
        142 => &[65, 66, 67],
        _ => &[],
    };
    flips.iter().for_each(|&i| m[i] ^= 1);
    if passport_residual(&m) != 0 {
        return None;
    }
    let (dcc, lcn, site, group, ty, free) = (val(&m, 9, 11), val(&m, 11, 22), val(&m, 22, 29), val(&m, 29, 45), val(&m, 45, 49), val(&m, 49, 60));
    let name = match ty {
        0 | 2 => "CALL_START",
        1 if free == 2042 => "TALKGROUP_ASSIGN",
        1 if lcn < 1792 => "CALL_START",
        1 if lcn == 1792 || lcn == 1793 => "IDLE",
        1 if lcn == 2047 => "CALL_END",
        5 => "PAGE",
        6 => "RADIO_ID",
        9 => "DATA_START",
        11 => "REGISTER",
        _ => "UNKNOWN",
    };
    let mut f = json!({ "system": "Passport", "type": name, "dcc": dcc, "channel": lcn, "site": site, "free": free });
    let key = match name {
        "RADIO_ID" => {
            let id = val(&m, 22, 45);
            f["unit"] = json!(id);
            id.to_string()
        }
        "IDLE" => format!("site {site}"),
        _ => {
            f["talkgroup"] = json!(group);
            group.to_string()
        }
    };
    Some(json!({ "schema": "ltr.msg", "key": key, "ttl_s": TTL_S, "fields": f }))
}

impl Node for Ltr {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate < 2000.0 {
            return;
        }
        if self.rate != meta.rate || self.slicer.is_none() {
            self.rate = meta.rate;
            self.slicer = Some(Slicer::new(meta.rate));
        }
        self.b.clear();
        self.slicer.as_mut().unwrap().run(x, &mut self.b);
        let mut found = vec![];
        for &b in &self.b {
            for (fr, isw) in self.framers.iter_mut() {
                fr.bit(b, &mut self.msgs);
                found.extend(self.msgs.drain(..).map(|(m, _)| (m, *isw)));
            }
        }
        for (m, isw) in found {
            if let Some(r) = self.record(m, isw) {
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
    use crate::nodes::afsk::bits;

    fn put(m: &mut [u8], a: usize, b: usize, v: u32) {
        for (i, x) in m[a..b].iter_mut().enumerate() {
            *x = ((v >> (b - a - 1 - i)) & 1) as u8;
        }
    }

    /// The transmitter side of an LTR word: fields and CRCLTR's check.
    fn word(area: u32, channel: u32, home: u32, group: u32, free: u32) -> Vec<u8> {
        let mut m = vec![0u8; 40];
        m[..9].copy_from_slice(&bits(OSW));
        put(&mut m, 9, 10, area);
        put(&mut m, 10, 15, channel);
        put(&mut m, 15, 20, home);
        put(&mut m, 20, 28, group);
        put(&mut m, 28, 33, free);
        let c = ltr_check(&m);
        put(&mut m, 33, 40, c);
        m
    }

    /// 300 baud NRZ subaudible data under a voice tone, with noise, at `rate`.
    fn audio(bits: &[u8], rate: f64) -> Vec<f32> {
        let sps = rate / 300.0;
        let mut r = crate::dsp::Rng(5);
        let n = (bits.len() as f64 * sps) as usize;
        let mut lp = 0.0f32;
        (0..n)
            .map(|i| {
                let d = if bits[(i as f64 / sps) as usize] == 1 { 0.1 } else { -0.1 };
                lp += (d - lp) * (2000.0 / rate as f32); // the radio's own shaping
                lp + 0.3 * (2.0 * std::f32::consts::PI * 1000.0 * i as f32 / rate as f32).sin() + 0.05 * r.gauss()
            })
            .collect()
    }

    fn run(system: &str, bits: &[u8]) -> Vec<Value> {
        let mut n = Ltr::new(system);
        let a = audio(bits, 48000.0);
        let mut r = vec![];
        for b in a.chunks(4800) {
            n.push("in", b, Meta { rate: 48000.0, center: 0.0 });
            r.extend(n.take().into_iter().map(|x| x.1));
        }
        r
    }

    #[test]
    fn ltr_calls_from_audio() {
        let call = word(1, 5, 7, 42, 3);
        let mut isw = word(0, 9, 4, 100, 9);
        isw.iter_mut().for_each(|b| *b ^= 1);
        let mut tx = vec![];
        for _ in 0..6 {
            tx.extend(&call);
            tx.extend(&isw);
        }
        let r = run("ltr", &tx);
        let calls: Vec<&Value> = r.iter().filter(|v| v["fields"]["dir"] == "OSW").collect();
        assert!(calls.len() >= 4, "{r:?}");
        assert_eq!(calls[1]["key"], "1-07-042");
        assert_eq!(calls[1]["fields"]["type"], "CALL");
        assert_eq!(calls[1]["fields"]["channel"], 5);
        let idle: Vec<&Value> = r.iter().filter(|v| v["fields"]["dir"] == "ISW").collect();
        assert!(idle.len() >= 4);
        assert_eq!(idle[1]["fields"]["type"], "CALL");
        assert_eq!(idle[1]["key"], "0-04-100");
    }

    #[test]
    fn ltrnet_and_passport_words() {
        let mut n = Ltr::new("ltrnet");
        let site = word(0, 18, 21, 0b10, 0b10101); // site id in bits 23–32
        let r = n.record(site, false).unwrap();
        assert_eq!(r["fields"]["type"], "SITE_ID");
        assert_eq!(r["fields"]["site"], 0b10101 | 0b10 << 5);
        let mut fh = word(0, 24, 22, 0b1000_0000, 0b00011); // transmit frequency high: bit 20 set, units in 29–32
        let r = n.record(fh.clone(), false).unwrap();
        assert_eq!(r["fields"]["type"], "TRANSMIT_FREQUENCY_HIGH");
        let fl = word(0, 24, 22, 0b0000_0100, 0b00001); // low: bits 21–32
        let r = n.record(fl, false).unwrap();
        assert_eq!(r["fields"]["type"], "TRANSMIT_FREQUENCY_LOW");
        let units = (0b0011u32 << 12) + val(&word(0, 24, 22, 0b0000_0100, 0b00001), 21, 33);
        assert_eq!(r["fields"]["frequency_hz"], 150_000_000 + units as u64 * 1250);
        fh[35] ^= 1;
        assert!(n.record(fh, false).is_none());

        let mut p = vec![0u8; 68];
        p[..9].copy_from_slice(&bits(OSW));
        put(&mut p, 9, 11, 2);
        put(&mut p, 11, 22, 345);
        put(&mut p, 22, 29, 12);
        put(&mut p, 29, 45, 4321);
        put(&mut p, 45, 49, 0);
        put(&mut p, 49, 60, 7);
        let c = (9..60).filter(|&i| p[i] == 1).fold(0, |c, i| c ^ CHECKS_PASSPORT[i - 9] as u32);
        put(&mut p, 60, 68, c);
        p[67] ^= 1; // residual 1: repaired
        let r = passport(p).unwrap();
        assert_eq!(r["fields"]["type"], "CALL_START");
        assert_eq!(r["fields"]["talkgroup"], 4321);
        assert_eq!(r["fields"]["channel"], 345);
    }

    #[test]
    fn passport_from_audio() {
        let mut p = vec![0u8; 68];
        p[..9].copy_from_slice(&bits(OSW));
        put(&mut p, 11, 22, 1792);
        put(&mut p, 22, 29, 33);
        put(&mut p, 45, 49, 1);
        let c = (9..60).filter(|&i| p[i] == 1).fold(0, |c, i| c ^ CHECKS_PASSPORT[i - 9] as u32);
        put(&mut p, 60, 68, c);
        let r = run("passport", &p.repeat(5));
        assert!(r.len() >= 3, "{r:?}");
        assert_eq!(r[1]["fields"]["type"], "IDLE");
        assert_eq!(r[1]["key"], "site 33");
    }
}
