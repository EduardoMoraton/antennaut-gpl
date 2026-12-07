//! dec.elrs: ExpressLRS radio-control links on LoRa (900 MHz and 433 MHz bands), reception only: the link's packets and
//! what they say about it (packet type, sync fields, channel values, telemetry), never anything sent.
//!
//! Ported from ExpressLRS (https://github.com/ExpressLRS/ExpressLRS), GNU General Public License v3:
//! src/lib/OTA/OTA.h and OTA.cpp (packet layouts, CRC seeding with the UID and the nonce, the 4×10-bit channel packing),
//! src/lib/CRC/crc.cpp (Crc2Byte), src/lib/FHSS/FHSS.cpp (the FHSS domains and the sync channel), src/src/common.cpp
//! (the SX127x and LR1121 LoRa air rates), src/include/common.h (rate and telemetry-ratio enums), src/src/tx_main.cpp
//! (the model-match XOR on the sync packet's UID byte). The LoRa receiver is css.rs and the LoRa coding chirpchat.rs
//! (SDRangel, GPL-3.0-or-later), run here with real LoRa's first block (8 symbols at SF − 2 bits, CR 4/8) and its
//! one-bin symbol offset, implicit header and no LoRa CRC, as ExpressLRS sets its radios.
//!
//! Every channel of the domain inside the input's band gets a receiver, both IQ polarities are searched (ExpressLRS
//! inverts IQ from the UID), and packets are checked by their own CRC: a sync packet carries the UID bytes that seed it
//! (all 64 model-match values are tried), later packets are checked with that seed and each of the 256 nonces.
//! Not ported: following the hop sequence (it needs the whole UID), 2.4 GHz (long-interleaver LoRa, FLRC) and FSK rates,
//! binding packets.
use super::chirpchat::Lora;
use super::css::{Css, Framing, Packet};
use crate::dsp::{Channel, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Elrs::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.elrs",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: RC and drones",
  "name": "ExpressLRS",
  "help": "ExpressLRS radio-control links on 433 and 900 MHz LoRa: sync packets, stick and switch values, telemetry",
  "icon": "gamepad-2",
  "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}],
  "outputs": [{"id": "out", "type": "messages"}],
  "params": [
    {"id": "domain", "type": "enum", "name": "Domain", "default": "fcc915", "options": [{"id": "fcc915", "name": "FCC 915"}, {"id": "eu868", "name": "EU 868"}, {"id": "au915", "name": "AU 915"}, {"id": "in866", "name": "IN 866"}, {"id": "th920", "name": "TH 920"}, {"id": "br915", "name": "BR 915"}, {"id": "eu433", "name": "EU 433"}, {"id": "au433", "name": "AU 433"}, {"id": "us433", "name": "US 433"}, {"id": "us433w", "name": "US 433 wide"}]},
    {"id": "rate", "type": "enum", "name": "Packet rate", "default": "200hz", "options": [{"id": "200hz", "name": "200 Hz / 50 Hz DVDA (SF6)"}, {"id": "100hz_8ch", "name": "100 Hz full (SF6)"}, {"id": "100hz", "name": "100 Hz (SF7)"}, {"id": "50hz", "name": "50 Hz (SF8)"}, {"id": "25hz", "name": "25 Hz (SF9)"}, {"id": "250hz", "name": "250 Hz (SF5, LR1121)"}, {"id": "200hz_8ch", "name": "200 Hz full (SF5, LR1121)"}]}
  ],
  "requires": {"tx": "never", "rate_min": 500000},
  "cost": "medium",
  "aliases": ["expresslrs", "elrs", "lora rc"]
}"#;

/// (domain, first channel Hz, last channel Hz, channels) from FHSS.cpp
const DOMAINS: [(&str, f64, f64, usize); 10] = [
    ("fcc915", 903.5e6, 926.9e6, 40),
    ("eu868", 863.275e6, 869.575e6, 13),
    ("au915", 915.5e6, 926.9e6, 20),
    ("in866", 865.375e6, 866.95e6, 4),
    ("th920", 920.5e6, 924.7e6, 8),
    ("br915", 902.7e6, 927.3e6, 42),
    ("eu433", 433.1e6, 434.45e6, 3),
    ("au433", 433.42e6, 434.42e6, 3),
    ("us433", 433.25e6, 438.0e6, 8),
    ("us433w", 423.5e6, 438.0e6, 20),
];

/// (rate, SF, parity bits (CR 4/(4+n)), preamble, 13-byte packets) from common.cpp; all at 500 kHz
const RATES: [(&str, u32, usize, usize, bool); 7] = [
    ("200hz", 6, 3, 8, false),
    ("100hz_8ch", 6, 4, 8, true),
    ("100hz", 7, 3, 8, false),
    ("50hz", 8, 3, 10, false),
    ("25hz", 9, 3, 10, false),
    ("250hz", 5, 4, 8, false),
    ("200hz_8ch", 5, 3, 8, true),
];

const BW: f64 = 500e3;
const OTA_VERSION_ID: u16 = 4;
const RF_RATES: [&str; 12] = ["25Hz", "50Hz", "100Hz", "100Hz full", "150Hz", "200Hz", "200Hz full", "250Hz", "333Hz full", "500Hz", "50Hz DVDA", "FSK 1000Hz full"];
const TLM: [&str; 10] = ["std", "off", "1:128", "1:64", "1:32", "1:16", "1:8", "1:4", "1:2", "disarmed"];

/// Crc2Byte::calc, the table computed on the fly
pub fn crc2(bits: u32, poly: u16, data: &[u8], init: u16) -> u16 {
    let high = 1u16 << (bits - 1);
    let tab = |i: u16| {
        let mut c = i << (bits - 8);
        for _ in 0..8 {
            c = (c << 1) ^ if c & high != 0 { poly } else { 0 };
        }
        c
    };
    let crc = data.iter().fold(init, |crc, &x| (crc << 8) ^ tab(((crc >> (bits - 8)) ^ x as u16) & 0xFF));
    crc & ((1u32 << bits) - 1) as u16
}

/// OTA_Packet4_s (8 bytes, CRC-14 split around the type bits) or OTA_Packet8_s (13 bytes, CRC-16 little-endian)
fn crc_ok(b: &[u8], init: u16) -> bool {
    if b.len() == 13 {
        crc2(16, 0x3D65, &b[..11], init) == u16::from_le_bytes([b[11], b[12]])
    } else {
        let mut d = [0u8; 7];
        d.copy_from_slice(&b[..7]);
        d[0] &= 3;
        crc2(14, 0x2E57, &d, init) == ((b[0] >> 2) as u16) << 8 | b[7] as u16
    }
}

/// UnpackChannels4x10ToUInt11 → CRSF 11-bit values, shown as microseconds
fn channels(raw: &[u8]) -> Vec<i64> {
    let v = raw.iter().rev().fold(0u64, |a, &x| a << 8 | x as u64);
    (0..4).map(|n| ((((v >> (10 * n)) & 0x3FF) << 1) as i64 - 992) * 5 / 8 + 1500).collect()
}

/// Real LoRa: the first 8 symbols carry SF − 2 bits (4 bins each), every symbol sits one bin up.
struct RealLora(Lora);

impl Framing for RealLora {
    fn geom(&self, i: usize) -> (usize, usize) {
        if i < 8 {
            (4, 1)
        } else {
            (1, 1)
        }
    }
    fn total(&self, syms: &[u16]) -> Option<usize> {
        self.0.total(syms)
    }
}

struct Rx {
    ch: usize,
    hz: f64,
    chan: Channel,
    css: Css<RealLora>,
}

pub struct Elrs {
    domain: usize,
    rate_i: usize,
    key: (f64, f64),
    rx: Vec<Rx>,
    /// CRC seeds learnt from sync packets, with the UID bytes they came from
    seeds: Vec<u16>,
    t: f64,
    last: Vec<(u16, u8, f64)>,
    y: Vec<C>,
    out: Vec<(String, Value)>,
}

impl Default for Elrs {
    fn default() -> Self {
        Elrs { domain: 0, rate_i: 0, key: (0.0, 0.0), rx: vec![], seeds: vec![], t: 0.0, last: vec![], y: vec![], out: vec![] }
    }
}

impl Elrs {
    fn lora(&self) -> Lora {
        let (_, sf, cr, _, full) = RATES[self.rate_i];
        Lora { hdr_bits: sf as usize - 2, bits: sf as usize, header: false, cr, len: if full { 13 } else { 8 }, crc: false }
    }

    fn build(&mut self, rate: f64, center: f64) {
        let (_, f0, f1, n) = DOMAINS[self.domain];
        let (_, sf, _, pre, _) = RATES[self.rate_i];
        self.rx.clear();
        for ch in 0..n {
            let hz = f0 + ch as f64 * (f1 - f0) / (n - 1) as f64;
            let off = hz - center;
            if off.abs() + BW / 2.0 > rate / 2.0 {
                continue;
            }
            // 2 samples per chip when the input allows: half-chip timing
            let os = ((rate / BW) as usize).clamp(1, 2);
            let Some(chan) = Channel::new(rate, off, BW * os as f64, BW) else {
                continue;
            };
            let mut css = Css::new(sf, true, pre, RealLora(self.lora()));
            css.os = os;
            css.inv = None;
            css.eom = None;
            self.rx.push(Rx { ch, hz, chan, css });
        }
    }

    fn handle(&mut self, ch: usize, hz: f64, p: Packet) {
        let Some(o) = self.lora().decode(&p.syms) else {
            return;
        };
        let b = o.bytes;
        let ty = b[0] & 3;
        let full = b.len() == 13;
        let mut f = json!({ "channel": ch, "freq_mhz": hz / 1e6, "snr": (p.snr * 10.0).round() / 10.0, "inverted_iq": p.inv, "full_res": full });
        let seed = if ty == 2 {
            // sync: the UID bytes that seed the CRC are in the packet (UID5 XORed with the model id when model match is on)
            let Some(mm) = (0..64u8).find(|&mm| crc_ok(&b, ((b[5] as u16) << 8 | (b[6] ^ mm) as u16) ^ OTA_VERSION_ID << 8)) else {
                return;
            };
            let seed = ((b[5] as u16) << 8 | (b[6] ^ mm) as u16) ^ OTA_VERSION_ID << 8;
            if !self.seeds.contains(&seed) {
                if self.seeds.len() >= 8 {
                    self.seeds.remove(0);
                }
                self.seeds.push(seed);
            }
            let fl = b[4];
            f["type"] = json!("sync");
            f["fhss_index"] = json!(b[1]);
            f["nonce"] = json!(b[2]);
            f["rf_rate"] = json!(RF_RATES.get(b[3] as usize).map_or(format!("rate {}", b[3]), |s| s.to_string()));
            f["tlm_ratio"] = json!(TLM.get((fl >> 1 & 7) as usize).copied().unwrap_or("?"));
            f["switch_mode"] = json!(fl & 1 | (fl >> 7) << 1);
            f["gemini"] = json!(fl >> 4 & 1 == 1);
            f["ota_protocol"] = json!(fl >> 5 & 3);
            f["model_match"] = json!(mm != 0);
            seed
        } else {
            let Some((seed, nonce)) = self.seeds.iter().flat_map(|&s| (0..=255u16).map(move |n| (s, n))).find(|&(s, n)| crc_ok(&b, s ^ n)) else {
                return;
            };
            f["nonce"] = json!(nonce);
            match (ty, full) {
                // shortcut: type 0 is RC data uplink and link statistics downlink; read as RC data, telemetry slots aside.
                (0, false) => {
                    f["type"] = json!("rc");
                    f["channels_us"] = json!(channels(&b[1..6]));
                    f["switches"] = json!(b[6] & 0x7F);
                    f["armed"] = json!(b[6] >> 7 == 1);
                }
                (0, true) => {
                    f["type"] = json!("rc");
                    let mut chs = channels(&b[1..6]);
                    chs.extend(channels(&b[6..11]));
                    f["channels_us"] = json!(chs);
                    f["uplink_power"] = json!(b[0] >> 3 & 7);
                    f["high_aux"] = json!(b[0] >> 6 & 1 == 1);
                    f["armed"] = json!(b[0] >> 7 == 1);
                }
                (1, _) => {
                    f["type"] = json!("data");
                    f["package_index"] = json!(if full { b[0] >> 3 } else { b[1] & 0x7F });
                    let end = if full { 11 } else { 7 };
                    let start = if full { 1 } else { 2 };
                    f["payload"] = json!(b[start..end].iter().map(|x| format!("{x:02x}")).collect::<String>());
                }
                _ => f["type"] = json!(format!("type {ty}")),
            }
            seed
        };
        f["uid45"] = json!(format!("{:04x}", seed ^ OTA_VERSION_ID << 8));
        // a link sends up to 500 packets a second: one record per link and packet type every quarter second
        if let Some(l) = self.last.iter_mut().find(|l| l.0 == seed && l.1 == ty) {
            if self.t - l.2 < 0.25 {
                return;
            }
            l.2 = self.t;
        } else {
            self.last.push((seed, ty, self.t));
        }
        let key = format!("{:04x}", seed ^ OTA_VERSION_ID << 8);
        self.out.push(("out".into(), json!({ "schema": "elrs.packet", "key": key, "ttl_s": 30, "hz": hz, "fields": f })));
    }
}

impl Node for Elrs {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if (meta.rate, meta.center) != self.key {
            self.key = (meta.rate, meta.center);
            self.build(meta.rate, meta.center);
        }
        self.t += (x.len() / 2) as f64 / meta.rate.max(1.0);
        let mut got = vec![];
        for r in self.rx.iter_mut() {
            self.y.clear();
            r.chan.run(x, &mut self.y);
            r.css.push(&self.y);
            got.extend(r.css.out.drain(..).map(|p| (r.ch, r.hz, p)));
        }
        for (ch, hz, p) in got {
            self.handle(ch, hz, p);
        }
    }

    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }

    fn param(&mut self, id: &str, v: &Value) {
        let s = v.as_str().unwrap_or("");
        match id {
            "domain" => self.domain = DOMAINS.iter().position(|d| d.0 == s).unwrap_or(0),
            "rate" => self.rate_i = RATES.iter().position(|r| r.0 == s).unwrap_or(0),
            _ => return,
        }
        self.key = (0.0, 0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::chirpchat::tests::lora_encode;
    use crate::nodes::css::chirp_iq;

    fn ota4_crc(b: &mut [u8; 8], init: u16) {
        let mut d = [0u8; 7];
        d.copy_from_slice(&b[..7]);
        d[0] &= 3;
        let c = crc2(14, 0x2E57, &d, init);
        b[0] = b[0] & 3 | ((c >> 8) as u8) << 2;
        b[7] = c as u8;
    }

    /// A packet as the radio sends it: real LoRa symbols (first block at SF − 2 bits) on a channel `off` Hz from the
    /// centre, plus a 1.5 kHz crystal error drifting 2 kHz/s, and noise.
    fn air(b: &[u8], rate_i: usize, rate: f64, off: f64, inv: bool) -> Vec<f32> {
        let (_, sf, cr, pre, _) = RATES[rate_i];
        let n = 1u16 << sf;
        let v = lora_encode(b, sf as usize - 2, sf as usize, false, false, cr);
        let bins: Vec<u16> = v.iter().enumerate().map(|(i, &s)| if i < 8 { (s * 4 + 1) % n } else { (s + 1) % n }).collect();
        chirp_iq(sf, BW, rate, pre, Some(0x12), 9, &bins, off + 1500.0, 2.0e3, 0.0004, 0.4, inv)
    }

    fn pack(ch: [u16; 4]) -> [u8; 5] {
        let v = ch.iter().enumerate().fold(0u64, |a, (n, &c)| a | (c as u64 & 0x3FF) << (10 * n));
        core::array::from_fn(|i| (v >> (8 * i)) as u8)
    }

    #[test]
    fn crc2_matches_a_bitwise_crc() {
        // Crc2Byte's table form against the plain MSB-first shift register
        let d = [0x12u8, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE];
        for (bits, poly) in [(14u32, 0x2E57u16), (16, 0x3D65)] {
            let mut c = 0x1234u32 & ((1 << bits) - 1);
            for &x in &d {
                for k in (0..8).rev() {
                    let fb = (c >> (bits - 1)) & 1 ^ (x as u32 >> k) & 1;
                    c = (c << 1) & ((1 << bits) - 1);
                    if fb == 1 {
                        c ^= poly as u32;
                    }
                }
            }
            assert_eq!(crc2(bits, poly, &d, 0x1234 & ((1 << bits) - 1) as u16) as u32, c, "{bits}");
        }
    }

    #[test]
    fn radio_to_packets() {
        let (uid4, uid5, mm) = (0xA7u8, 0x3Cu8, 0x15u8);
        let seed = ((uid4 as u16) << 8 | uid5 as u16) ^ OTA_VERSION_ID << 8;
        // FCC915, 200 Hz: sync on the sync channel (20, 915.5 MHz), RC data on channel 19 (914.9 MHz) with inverted IQ
        let mut sync = [2u8, 5, 77, 5, 3 << 1, uid4, uid5 ^ mm, 0];
        ota4_crc(&mut sync, seed);
        let ch = pack([512, 100, 900, 1023]);
        let mut rc = [0u8, ch[0], ch[1], ch[2], ch[3], ch[4], 0x80 | 0x55, 0];
        ota4_crc(&mut rc, seed ^ 80);
        let (rate, center) = (1.2e6, 915.2e6);
        let mut iq = air(&sync, 0, rate, 915.5e6 - center, false);
        iq.extend(air(&rc, 0, rate, 914.9e6 - center, true));
        let mut n = Elrs::default();
        for b in iq.chunks(16384) {
            n.push("in", b, Meta { rate, center });
        }
        let r: Vec<Value> = n.take().into_iter().map(|r| r.1["fields"].clone()).collect();
        assert_eq!(r.len(), 2, "{r:?}");
        assert_eq!((r[0]["type"].as_str(), r[0]["channel"].as_u64(), r[0]["nonce"].as_u64()), (Some("sync"), Some(20), Some(77)));
        assert_eq!((r[0]["rf_rate"].as_str(), r[0]["tlm_ratio"].as_str(), r[0]["model_match"].as_bool()), (Some("200Hz"), Some("1:64"), Some(true)));
        assert_eq!(r[0]["uid45"], "a73c");
        assert_eq!((r[1]["type"].as_str(), r[1]["channel"].as_u64(), r[1]["nonce"].as_u64(), r[1]["inverted_iq"].as_bool()), (Some("rc"), Some(19), Some(80), Some(true)));
        assert_eq!(r[1]["channels_us"], json!([((1024 - 992) * 5 / 8 + 1500), ((200 - 992) * 5 / 8 + 1500), ((1800 - 992) * 5 / 8 + 1500), ((2046 - 992) * 5 / 8 + 1500)]));
        assert_eq!((r[1]["switches"].as_u64(), r[1]["armed"].as_bool()), (Some(0x55), Some(true)));
    }

    #[test]
    fn full_resolution_packets() {
        // 100 Hz full (SF6, CR 4/8, 13-byte packets, CRC-16), EU868 sync channel 6 (866.425 MHz)
        let seed = (0x0102u16) ^ OTA_VERSION_ID << 8;
        let mut sync = [2u8, 9, 3, 3, 4 << 1, 0x01, 0x02, 0, 0, 0, 0, 0, 0];
        let c = crc2(16, 0x3D65, &sync[..11], seed);
        sync[11..].copy_from_slice(&c.to_le_bytes());
        let (rate, center) = (1.0e6, 866.3e6);
        let iq = air(&sync, 1, rate, 866.425e6 - center, false);
        let mut n = Elrs::default();
        n.param("domain", &json!("eu868"));
        n.param("rate", &json!("100hz_8ch"));
        for b in iq.chunks(16384) {
            n.push("in", b, Meta { rate, center });
        }
        let r: Vec<Value> = n.take().into_iter().map(|r| r.1["fields"].clone()).collect();
        assert_eq!(r.len(), 1, "{r:?}");
        assert_eq!((r[0]["type"].as_str(), r[0]["channel"].as_u64(), r[0]["full_res"].as_bool()), (Some("sync"), Some(6), Some(true)));
        assert_eq!((r[0]["rf_rate"].as_str(), r[0]["model_match"].as_bool()), (Some("100Hz full"), Some(false)));
    }
}
