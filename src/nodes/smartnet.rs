//! dec.smartnet: the Motorola Type II SmartNet/SmartZone outbound control channel (OSWs), metadata only (no voice,
//! nothing decrypted).
//!
//! Ported from trunk-recorder (https://github.com/robotastic/trunk-recorder, GPL-3.0):
//!   lib/op25_repeater/lib/rx_smartnet.cc, "Smartnet Decoder (C) Copyright 2020 Graham J. Norbury, inspiration and
//!   code fragments from mottrunk.txt and gr-smartnet", part of OP25, GNU GPL version 3 or (at your option) any later
//!   version: the framing (3600 baud, sync 0xAC, 84-bit frames that must end in the next sync), the deinterleave, the
//!   rate-1/2 code's syndrome correction, the CRC and the address/group/command fields with their inversion masks;
//!   trunk-recorder/systems/smartnet_parser.cc (trunk-recorder contributors, GPL-3.0): the band plans (channel →
//!   frequency) and the one-, two- and three-OSW messages, of which those carrying system, site, call and unit metadata
//!   are ported (OBT band plans, the idle-interleaving repairs and the queue-reset bookkeeping are not).
use super::bits::{Front, Repeats};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};
use std::collections::VecDeque;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Smartnet::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.smartnet",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: Trunking",
  "name": "Motorola SmartNet / SmartZone",
  "help": "Motorola Type II SmartNet and SmartZone trunking control channel: system, grants, affiliations (metadata only)",
  "icon": "network",
  "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}],
  "outputs": [{"id": "out", "type": "messages"}],
  "params": [
    {"id": "bandplan", "type": "enum", "name": "Band plan", "default": "800_reband", "options": [{"id": "800_reband", "name": "800 MHz rebanded"}, {"id": "800", "name": "800 MHz standard"}, {"id": "800_splinter", "name": "800 MHz splinter"}, {"id": "900", "name": "900 MHz"}]}
  ],
  "requires": {"rate_min": 48000, "tx": "never"},
  "cost": "light",
  "aliases": ["smartnet", "smartzone", "motorola type ii", "trunking", "osw"]
}"#;

const SYNC: u8 = 0xAC;
const FRAME: usize = 84;
const ID_INV_XOR: u16 = !0x33C7;
const CMD_INV_XOR: u16 = !0x32A & 0x3FF;

#[derive(Clone, Copy, Debug)]
pub struct Osw {
    pub addr: u16,
    pub grp: bool,
    pub cmd: u16,
}

/// 76 received bits (after the sync) → the OSW, if its CRC holds (rx_smartnet's deinterleave, error_correction and
/// crc_check).
pub fn osw(buf: &[u8]) -> Option<Osw> {
    let mut raw = [0u8; 76];
    for k in 0..19 {
        for l in 0..4 {
            raw[k * 4 + l] = buf[k + l * 19] & 1;
        }
    }
    let mut syn = [0u8; 76];
    for k in (0..76).step_by(2) {
        let par = raw[k] ^ if k >= 2 { raw[k - 2] } else { 0 };
        syn[k + 1] = par ^ raw[k + 1];
    }
    // two consecutive parity errors: the information bit between them is bad
    let ecc: Vec<u8> = (0..37).map(|k| if syn[2 * k + 1] == 1 && syn[2 * k + 3] == 1 { raw[2 * k] ^ 1 } else { raw[2 * k] }).collect();
    let (mut acc, mut op) = (0x0393u16, 0x036Eu16);
    for &b in &ecc[..27] {
        op = if op & 1 == 1 { (op >> 1) ^ 0x0225 } else { op >> 1 };
        if b == 1 {
            acc ^= op;
        }
    }
    let given = ecc[27..37].iter().fold(0u16, |v, &b| v << 1 | (b ^ 1) as u16);
    if given != acc {
        return None;
    }
    let val = |r: std::ops::Range<usize>| ecc[r].iter().fold(0u16, |v, &b| v << 1 | b as u16);
    Some(Osw { addr: val(0..16) ^ ID_INV_XOR, grp: ecc[16] == 0, cmd: val(17..27) ^ CMD_INV_XOR })
}

#[derive(Clone, Copy, PartialEq)]
enum Plan {
    Reband,
    Standard,
    Splinter,
    Band900,
}

/// smartnet_parser's get_freq/is_chan: a command that is a channel → its outbound frequency (Hz).
fn freq(plan: Plan, ch: u16) -> Option<u64> {
    let c = ch as u64;
    match plan {
        Plan::Band900 => (ch <= 0x1de).then(|| 935_012_500 + 12_500 * c),
        _ => {
            let low = match plan {
                Plan::Reband if ch <= 0x1b7 => Some(851_012_500 + 25_000 * c),
                Plan::Reband if (0x1b8..=0x22f).contains(&ch) => Some(851_025_000 + 25_000 * (c - 0x1b8)),
                Plan::Splinter if ch <= 0x257 => Some(851_000_000 + 25_000 * c),
                Plan::Splinter if (0x258..=0x2cf).contains(&ch) => Some(866_012_500 + 25_000 * (c - 0x258)),
                Plan::Standard if ch <= 0x2cf => Some(851_012_500 + 25_000 * c),
                _ => None,
            };
            match ch {
                0x2d0..=0x2f7 => Some(866_000_000 + 25_000 * (c - 0x2d0)),
                0x32f..=0x33f => Some(867_000_000 + 25_000 * (c - 0x32f)),
                0x3c1..=0x3fe => Some(867_425_000 + 25_000 * (c - 0x3c1)),
                0x3be => Some(868_975_000),
                _ => low,
            }
        }
    }
}

pub struct Smartnet {
    front: Front,
    plan: Plan,
    sr: u8,
    in_sync: bool,
    win: VecDeque<u8>,
    n: usize,
    q: VecDeque<Osw>,
    seen: Repeats,
    hz: f64,
    out: Vec<(String, Value)>,
}

impl Default for Smartnet {
    fn default() -> Self {
        Smartnet { front: Front::new(3600.0, 12.5e3), plan: Plan::Reband, sr: 0, in_sync: false, win: VecDeque::new(), n: 0, q: VecDeque::new(), seen: Repeats::new(2.0), hz: 0.0, out: vec![] }
    }
}

/// A talkgroup address's low four bits: the call options.
fn call(f: &mut Value, addr: u16) {
    let opt = addr & 7;
    f["talkgroup"] = json!(addr & 0xFFF0);
    f["encrypted"] = json!(addr & 8 != 0);
    f["emergency"] = json!(opt == 2 || opt == 4 || opt == 5);
}

impl Smartnet {
    fn ch(&self, o: &Osw) -> Option<u64> {
        freq(self.plan, o.cmd)
    }

    /// smartnet_parser's process_osws: one message off the queue (1–3 OSWs) → its fields; None for idles and unknowns.
    fn process(&mut self) -> Option<Value> {
        let o2 = self.q.pop_front()?;
        let f2 = self.ch(&o2);
        if let (Some(f), true) = (f2, o2.grp) {
            let mut v = json!({ "type": "update", "freq": f });
            call(&mut v, o2.addr);
            return Some(v);
        }
        if let (Some(f), false, 0x1f00) = (f2, o2.grp, o2.addr & 0xff00) {
            return Some(json!({ "type": "cc", "freq": f }));
        }
        match (o2.cmd, o2.grp) {
            (0x2f8, false) => None,
            (0x300, true) => Some(json!({ "type": "busy", "talkgroup": o2.addr })),
            (0x303, true) => Some(json!({ "type": "emergency_busy", "talkgroup": o2.addr })),
            (0x308, _) | (0x321, _) => {
                let Some(o1) = self.q.pop_front() else {
                    self.q.push_front(o2);
                    return None;
                };
                let r = if o2.cmd == 0x308 { self.two(o2, o1) } else { self.digital(o2, o1) };
                if r.is_none() && o1.cmd != 0x2f8 {
                    self.q.push_front(o1);
                }
                r
            }
            (0x32b, false) => Some(json!({ "type": "system", "system": format!("{:04X}", o2.addr) })),
            (0x32c, false) => Some(json!({ "type": "roaming", "unit": o2.addr })),
            (0x360..=0x39f, _) => Some(json!({ "type": "amss", "site": o2.cmd - 0x360 + 1 })),
            _ => None,
        }
    }

    fn two(&mut self, o2: Osw, o1: Osw) -> Option<Value> {
        let f1 = self.ch(&o1);
        let ind = !o1.grp && !o2.grp;
        if let Some(f) = f1 {
            if !o1.grp && o1.addr & 0xff00 == 0x1f00 {
                return Some(json!({ "type": "system", "system": format!("{:04X}", o2.addr), "cc_freq": f }));
            }
            if o1.addr != 0 && o2.addr != 0 {
                if o1.grp {
                    let mut v = json!({ "type": "grant", "mode": "analog", "unit": o2.addr, "freq": f });
                    call(&mut v, o1.addr);
                    return Some(v);
                }
                return Some(json!({ "type": "private_call", "mode": "analog", "unit": o1.addr, "target": o2.addr, "freq": f }));
            }
        }
        Some(match o1.cmd {
            0x300 if o1.grp => json!({ "type": "busy", "talkgroup": o1.addr }),
            0x303 if o1.grp => json!({ "type": "emergency_busy", "talkgroup": o1.addr }),
            0x30b => self.extended(o2, o1),
            0x30d if ind => json!({ "type": "ack", "unit": o2.addr, "talkgroup": o1.addr & 0xfff0, "opcode": o1.addr & 0xf }),
            0x310 if ind => json!({ "type": "affiliation", "unit": o2.addr, "talkgroup": o1.addr & 0xfff0 }),
            0x311 if ind => json!({ "type": "message", "unit": o2.addr, "talkgroup": o1.addr & 0xfff0, "message": (o1.addr & 0xf) + 1 }),
            0x319 if ind => json!({ "type": "call_alert", "unit": o1.addr, "target": o2.addr }),
            0x32e if o1.grp && o2.grp => json!({ "type": "emergency_ptt", "unit": o2.addr, "talkgroup": o1.addr & 0xfff0 }),
            0x340 if o1.grp && o2.grp && matches!(o2.addr & 7, 3 | 4 | 5 | 7) => {
                json!({ "type": "patch", "talkgroup": (o1.addr & 0xfff) << 4, "member": o2.addr & 0xfff0, "mode": o2.addr & 0xf })
            }
            _ => return None,
        })
    }

    /// 0x308 + 0x30b: system and adjacent control channels, extended functions.
    fn extended(&mut self, o2: Osw, o1: Osw) -> Value {
        let a = o1.addr;
        if a & 0xfc00 == 0x2800 && o1.grp {
            let cc = self.q.front().and_then(|o0| self.ch(o0));
            return json!({ "type": "system", "system": format!("{:04X}", o2.addr), "cc_freq": cc });
        }
        if a & 0xfc00 == 0x6000 {
            let ty = if o1.grp { "adjacent_cc" } else { "alternate_cc" };
            return json!({ "type": ty, "system": format!("{:04X}", o2.addr), "cc_freq": freq(self.plan, a & 0x3ff) });
        }
        if o1.grp {
            return if a == 0x2021 { json!({ "type": "patch_cancel", "talkgroup": o2.addr & 0xfff0 }) } else { json!({ "type": "group_function", "talkgroup": o2.addr, "opcode": a }) };
        }
        let u = o2.addr;
        match a {
            0x261b => json!({ "type": "radio_check", "unit": u }),
            0x261c => json!({ "type": "deaffiliation", "unit": u }),
            0x26e0..=0x26e7 => json!({ "type": "status_ack", "unit": u, "status": (a & 7) + 1 }),
            0x26e8 => json!({ "type": "emergency_ack", "unit": u }),
            0x26f0..=0x26ff => json!({ "type": "message_ack", "unit": u, "message": (a & 0xf) + 1 }),
            _ if a & 0xfc00 == 0x2c00 => json!({ "type": "denied", "unit": u, "code": a & 0x3ff }),
            _ => json!({ "type": "unit_function", "unit": u, "opcode": a }),
        }
    }

    /// 0x321 + a channel: digital (ASTRO) grants.
    fn digital(&mut self, o2: Osw, o1: Osw) -> Option<Value> {
        let f = self.ch(&o1)?;
        if o1.grp && o2.grp && o1.addr != 0 {
            let mut v = json!({ "type": "grant", "mode": "digital", "unit": o2.addr, "freq": f });
            call(&mut v, o1.addr);
            return Some(v);
        }
        (!o1.grp && o1.addr != 0 && o2.addr != 0).then(|| json!({ "type": "private_call", "mode": "digital", "unit": o1.addr, "target": o2.addr, "freq": f }))
    }

    fn rx(&mut self, b: u8) {
        self.sr = self.sr << 1 | b;
        let sync = self.sr == SYNC;
        self.win.push_back(b);
        if self.win.len() > FRAME {
            self.win.pop_front();
        }
        self.n += 1;
        if sync && !self.in_sync {
            (self.in_sync, self.n) = (true, 0);
            return;
        }
        if !self.in_sync || self.n < FRAME {
            return;
        }
        self.n = 0;
        if !sync {
            self.in_sync = false;
            return;
        }
        let buf: Vec<u8> = self.win.iter().take(76).copied().collect();
        let Some(o) = osw(&buf) else { return };
        if self.q.len() >= 6 {
            self.q.pop_front();
        }
        self.q.push_back(o);
        if self.q.len() < 6 {
            return;
        }
        let Some(f) = self.process() else { return };
        if self.seen.fresh(f.to_string(), self.front.t) {
            let key = f["type"].clone();
            self.out.push(("out".into(), json!({ "schema": "smartnet.osw", "key": key, "ttl_s": 60, "hz": self.hz, "fields": f })));
        }
    }
}

impl Node for Smartnet {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        self.hz = meta.center;
        self.front.push(x, meta);
        let bits = std::mem::take(&mut self.front.bits);
        for &b in &bits {
            self.rx(b);
        }
        self.front.bits = bits;
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        if id == "bandplan" {
            self.plan = match v.as_str() {
                Some("800") => Plan::Standard,
                Some("800_splinter") => Plan::Splinter,
                Some("900") => Plan::Band900,
                _ => Plan::Reband,
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::fsk_iq;

    /// The transmitter side of osw(): fields → CRC → rate-1/2 code → interleave.
    fn enc(o: Osw) -> Vec<u8> {
        let a = o.addr ^ ID_INV_XOR;
        let c = o.cmd ^ CMD_INV_XOR;
        let mut info: Vec<u8> = (0..16).rev().map(|i| (a >> i & 1) as u8).collect();
        info.push(!o.grp as u8);
        info.extend((0..10).rev().map(|i| (c >> i & 1) as u8));
        let (mut acc, mut op) = (0x0393u16, 0x036Eu16);
        for &b in &info {
            op = if op & 1 == 1 { (op >> 1) ^ 0x0225 } else { op >> 1 };
            if b == 1 {
                acc ^= op;
            }
        }
        info.extend((0..10).rev().map(|i| 1 - (acc >> i & 1) as u8));
        info.push(0);
        let mut raw = [0u8; 76];
        for k in 0..38 {
            raw[2 * k] = info[k];
            raw[2 * k + 1] = info[k] ^ if k > 0 { info[k - 1] } else { 0 };
        }
        let mut buf = vec![0u8; 76];
        for k in 0..19 {
            for l in 0..4 {
                buf[k + l * 19] = raw[k * 4 + l];
            }
        }
        buf
    }

    fn tx(osws: &[Osw]) -> Vec<u8> {
        let mut r = crate::dsp::Rng(5);
        let mut bits: Vec<u8> = (0..200).map(|_| (r.next() > 0.5) as u8).collect();
        let sync: Vec<u8> = (0..8).rev().map(|i| SYNC >> i & 1).collect();
        for &o in osws {
            bits.extend(&sync);
            bits.extend(enc(o));
        }
        bits.extend(&sync);
        bits.extend((0..200).map(|_| (r.next() > 0.5) as u8));
        bits
    }

    #[test]
    fn one_corrected_bit_and_the_crc() {
        let o = Osw { addr: 0x1234, grp: true, cmd: 0x2f8 };
        let mut b = enc(o);
        let back = osw(&b).unwrap();
        assert_eq!((back.addr, back.grp, back.cmd), (0x1234, true, 0x2f8));
        b[5] ^= 1; // an information or parity bit after deinterleaving
        let back = osw(&b).unwrap();
        assert_eq!((back.addr, back.grp, back.cmd), (0x1234, true, 0x2f8));
        b[6] ^= 1;
        b[30] ^= 1;
        b[50] ^= 1;
        assert!(osw(&b).is_none_or(|x| (x.addr, x.cmd) != (0x1234, 0x2f8)));
    }

    #[test]
    fn grants_and_system_from_the_air() {
        let idle = Osw { addr: 0x0F0F, grp: false, cmd: 0x2f8 };
        // a control channel never stops: a random preamble can fake a sync and cost the first frame, as in OP25
        let mut s = vec![
            idle,
            idle,
            Osw { addr: 0xBEEF, grp: false, cmd: 0x308 },
            Osw { addr: 0x1f12, grp: false, cmd: 0x1b0 }, // system + control channel 861.8125 MHz
            Osw { addr: 12345, grp: true, cmd: 0x308 },
            Osw { addr: 0x123A, grp: true, cmd: 0x050 }, // grant: tg 0x1230, encrypted, emergency option 2, 853.0125 MHz
            Osw { addr: 4321, grp: false, cmd: 0x308 },
            Osw { addr: 0x5670, grp: false, cmd: 0x310 }, // affiliation
            idle,
            Osw { addr: 0x123A, grp: true, cmd: 0x050 }, // voice update
        ];
        s.extend([idle; 7]);
        let iq = fsk_iq(&tx(&s), 3600.0, 48000.0, 2500.0, 500.0, 0.2);
        let mut node = Smartnet::default();
        node.param("bandplan", &json!("800_reband"));
        let mut r = vec![];
        for b in iq.chunks(4096) {
            node.push("in", b, Meta { rate: 48000.0, center: 861.8125e6 });
            r.extend(node.take().into_iter().map(|x| x.1));
        }
        let f: Vec<&Value> = r.iter().map(|x| &x["fields"]).collect();
        assert_eq!(f.len(), 4, "{r:?}");
        assert_eq!((f[0]["type"].as_str(), f[0]["system"].as_str(), f[0]["cc_freq"].as_u64()), (Some("system"), Some("BEEF"), Some(861_812_500)));
        assert_eq!((f[1]["type"].as_str(), f[1]["talkgroup"].as_u64(), f[1]["unit"].as_u64(), f[1]["freq"].as_u64()), (Some("grant"), Some(0x1230), Some(12345), Some(853_012_500)));
        assert_eq!((f[1]["encrypted"].as_bool(), f[1]["emergency"].as_bool()), (Some(true), Some(true)));
        assert_eq!((f[2]["type"].as_str(), f[2]["unit"].as_u64(), f[2]["talkgroup"].as_u64()), (Some("affiliation"), Some(4321), Some(0x5670)));
        assert_eq!((f[3]["type"].as_str(), f[3]["talkgroup"].as_u64()), (Some("update"), Some(0x1230)));
        assert_eq!((r[0]["schema"].as_str(), r[0]["hz"].as_f64()), (Some("smartnet.osw"), Some(861.8125e6)));
        assert_eq!(freq(Plan::Band900, 0x10), Some(935_212_500));
        assert_eq!(freq(Plan::Standard, 0x2d0), Some(866_000_000));
    }
}
