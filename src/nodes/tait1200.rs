//! dec.tait1200: Tait 1200 baud ANI and GPS reports.
//!
//! Ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk): module/decode/tait/Tait1200Decoder.java,
//! Tait1200ANIMessage.java, Tait1200GPSMessage.java, Tait1200ANIMessageProcessor.java,
//! Tait1200GPSMessageProcessor.java, Tait1200DecoderState.java, identifier/TaitIdentifier.java and the
//! TAIT_CCDI_GPS_MESSAGE and TAIT_SELCAL_MESSAGE patterns of bits/SyncPattern.java (the AFSK demodulator and framer in
//! afsk.rs).
//!
//! Copyright (C) 2014-2024 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//! under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of
//! the License, or (at your option) any later version.
//!
//! Chain as SDRTrunk's: AFSK 1200 (normal) → two 20-bit syncs, no bit errors → 440 bits. SDRTrunk does not know the
//! checksums and accepts every message; here a message counts only when the sender's 8 characters are printable ASCII
//! (or NUL padding), and a receiver ID that is not is left out. Two slips of Tait1200GPSMessage fixed: the second
//! minute decimal of the latitude is bits 340-343 (it read 344 twice), and a western longitude is negated (it became
//! -1). Bits 388-391, which SDRTrunk reads both as the month and as the speed's hundreds, are taken as speed (as its
//! toString); no month.
use super::afsk::{val, Afsk1200, Resampler, SyncFramer, AFSK_RATE};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Tait::default()) };

const MANIFEST: &str = r#"{"kind": "dec.tait1200", "v": 1, "family": "Operador", "category": "Decoder: Tones and signalling", "name": "Tait 1200 (CCDI)",
  "help": "Tait 1200 baud ANI and GPS reports", "icon": "radio", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}, {"id": "pos", "type": "position"}], "params": [],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["tait", "ccdi", "tait 1200"]}"#;

pub const SYNC_GPS: &str = "1010 0001 0100 1101 1100";
pub const SYNC_ANI: &str = "0100 0001 1000 1110 1110";
const LEN: usize = 440;
const TTL_S: u32 = 60;

#[derive(Default)]
struct Tait {
    front: Option<(Resampler, Afsk1200, SyncFramer, SyncFramer)>,
    a: Vec<f32>,
    s: Vec<bool>,
    ani: Vec<(Vec<u8>, bool)>,
    gps: Vec<(Vec<u8>, bool)>,
    out: Vec<(String, Value)>,
}

/// 8 characters from bit `a` (getCharacter), trimmed as Java's trim(); None unless each is printable ASCII or NUL.
fn id(m: &[u8], a: usize) -> Option<String> {
    let s: String = (0..8).map(|i| val(m, a + 8 * i, a + 8 * i + 8) as u8 as char).collect();
    s.chars().all(|c| c == '\0' || (' '..='~').contains(&c)).then(|| s.trim_matches(|c: char| c <= ' ').to_string())
}

/// A BCD digit (getDigit), None over 9.
fn digit(m: &[u8], a: usize, b: usize) -> Option<f64> {
    let v = val(m, a, b);
    (v <= 9).then_some(v as f64)
}

/// getGPSLocation: degrees and minutes to three decimals in BCD, sign fields 0 for south and west; None if a digit or
/// the result is out of range.
fn position(m: &[u8]) -> Option<(f64, f64)> {
    let d = |a, b| digit(m, a, b);
    let mut lat = d(320, 324)? * 10.0 + d(324, 328)? + d(329, 332)? / 6.0 + d(332, 336)? / 60.0 + d(336, 340)? / 600.0 + d(340, 344)? / 6000.0 + d(344, 348)? / 60000.0;
    let mut lon = 100.0 * m[351] as f64 + d(352, 356)? * 10.0 + d(356, 360)? + d(361, 364)? / 6.0 + d(364, 368)? / 60.0 + d(368, 372)? / 600.0 + d(372, 376)? / 6000.0 + d(376, 380)? / 60000.0;
    if lat > 90.0 || lon > 180.0 {
        return None;
    }
    if val(m, 317, 319) == 0 {
        lat = -lat;
    }
    if val(m, 349, 351) == 0 {
        lon = -lon;
    }
    Some((lat, lon))
}

/// A framed message → its record and, for a GPS report with a valid position, its position.
pub fn record(m: &[u8], gps: bool, out: &mut Vec<(String, Value)>) {
    let Some(from) = id(m, 36).filter(|s| !s.is_empty()) else { return };
    let mut f = json!({ "type": if gps { "GPS" } else { "ANI" }, "from": from, "to": id(m, 204) });
    if gps {
        let d = |a, b| digit(m, a, b);
        f["time"] = json!((|| Some(format!("{:02}:{:02}:{:02}", d(293, 296)? * 10.0 + d(296, 300)?, d(301, 304)? * 10.0 + d(304, 308)?, d(309, 312)? * 10.0 + d(312, 316)?)))());
        f["day"] = json!((|| Some(d(381, 384)? * 10.0 + d(384, 388)?))());
        let speed = (|| Some(d(388, 392)? * 100.0 + d(392, 396)? * 10.0 + d(396, 400)? + d(400, 404)? / 10.0))();
        f["speed_kmh"] = json!(speed);
        if let Some((lat, lon)) = position(m) {
            (f["lat"], f["lon"]) = (json!(lat), json!(lon));
            out.push(("pos".into(), json!({ "id": from, "kind": "generic", "lat": lat, "lon": lon, "speed": speed.map(|v| v / 3.6), "label": from })));
        }
    }
    out.push(("out".into(), json!({ "schema": "tait1200.msg", "key": from, "ttl_s": TTL_S, "fields": f })));
}

impl Node for Tait {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate < 4000.0 {
            return;
        }
        if self.front.as_ref().is_none_or(|f| f.0.rate != meta.rate) {
            let fr = |s| SyncFramer::new(s, LEN, 0, false);
            self.front = Some((Resampler::new(meta.rate, AFSK_RATE, 3000.0), Afsk1200::new(false), fr(SYNC_ANI), fr(SYNC_GPS)));
        }
        let (rs, afsk, ani, gps) = self.front.as_mut().unwrap();
        self.a.clear();
        self.s.clear();
        rs.run(x, &mut self.a);
        afsk.run(&self.a, &mut self.s);
        for &s in &self.s {
            ani.bit(s, &mut self.ani);
            gps.bit(s, &mut self.gps);
        }
        for (m, _) in self.ani.drain(..) {
            record(&m, false, &mut self.out);
        }
        for (m, _) in self.gps.drain(..) {
            record(&m, true, &mut self.out);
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

    fn put(m: &mut [u8], a: usize, b: usize, v: u32) {
        for (i, x) in m[a..b].iter_mut().enumerate() {
            *x = ((v >> (b - a - 1 - i)) & 1) as u8;
        }
    }

    fn text(m: &mut [u8], a: usize, s: &str) {
        for (i, c) in format!("{s:<8}").bytes().enumerate() {
            put(m, a + 8 * i, a + 8 * i + 8, c as u32);
        }
    }

    /// BCD digits of `s` into the fields [a, b).
    fn bcd(m: &mut [u8], s: &str, at: &[(usize, usize)]) {
        for (c, &(a, b)) in s.bytes().zip(at) {
            put(m, a, b, (c - b'0') as u32);
        }
    }

    /// The transmitter side, after SDRTrunk's field layout: sync, sender, receiver and for GPS the report.
    fn message(sync: &str, from: &str, to: &str) -> Vec<u8> {
        let mut m = vec![0u8; LEN];
        m[..20].copy_from_slice(&bits(sync));
        text(&mut m, 36, from);
        text(&mut m, 204, to);
        m
    }

    #[allow(clippy::too_many_arguments)]
    fn gps(from: &str, south: bool, lat: &str, west: bool, lon: &str, time: &str, day: &str, speed: &str) -> Vec<u8> {
        let mut m = message(SYNC_GPS, from, "");
        bcd(&mut m, time, &[(293, 296), (296, 300), (301, 304), (304, 308), (309, 312), (312, 316)]);
        put(&mut m, 317, 319, !south as u32 * 3);
        bcd(&mut m, lat, &[(320, 324), (324, 328), (329, 332), (332, 336), (336, 340), (340, 344), (344, 348)]);
        put(&mut m, 349, 351, !west as u32 * 3);
        m[351] = (lon.as_bytes()[0] == b'1') as u8;
        bcd(&mut m, &lon[1..], &[(352, 356), (356, 360), (361, 364), (364, 368), (368, 372), (372, 376), (376, 380)]);
        bcd(&mut m, day, &[(381, 384), (384, 388)]);
        bcd(&mut m, speed, &[(388, 392), (392, 396), (396, 400), (400, 404)]);
        m
    }

    /// Audio at `rate` with `noise` (tones at 0.5), the tones `off` Hz away and the bit clock `clk` fast (a fraction).
    fn run(tx: &[u8], rate: f64, off: f64, clk: f64, noise: f32) -> Vec<(String, Value)> {
        let mut b = bits(&"10".repeat(16));
        b.extend_from_slice(tx);
        b.extend(vec![1; 40]);
        let audio = afsk(&b, 1200.0 + off, 1800.0 + off, rate / (1.0 + clk), noise, 1);
        let mut n = Tait::default();
        let mut r = vec![];
        for blk in audio.chunks(3000) {
            n.push("in", blk, Meta { rate, center: 0.0 });
            r.extend(n.take());
        }
        r
    }

    #[test]
    fn ani_and_gps_from_audio() {
        let ani = message(SYNC_ANI, "1234", "5678");
        let g = gps("TAIT0001", true, "3651234", false, "17445678", "123456", "21", "0456");
        let tx = [ani, bits(&"10".repeat(20)), g].concat();
        for (rate, off, clk, noise) in CONDITIONS {
            let r = run(&tx, rate, off, clk, noise);
            let msgs: Vec<&Value> = r.iter().filter(|x| x.0 == "out").map(|x| &x.1).collect();
            assert_eq!(msgs.len(), 2, "{rate} {off} {clk}: {r:?}");
            assert_eq!(msgs[0]["key"], "1234");
            assert_eq!(msgs[0]["fields"]["type"], "ANI");
            assert_eq!(msgs[0]["fields"]["to"], "5678");
            let f = &msgs[1]["fields"];
            assert_eq!(f["type"], "GPS");
            assert_eq!(f["from"], "TAIT0001");
            assert_eq!(f["to"], "");
            assert_eq!(f["time"], "12:34:56");
            assert_eq!(f["day"], 21.0);
            assert!((f["speed_kmh"].as_f64().unwrap() - 45.6).abs() < 1e-9);
            let p = &r.iter().find(|x| x.0 == "pos").unwrap().1;
            assert_eq!(p["id"], "TAIT0001");
            assert!((p["lat"].as_f64().unwrap() + (36.0 + 51.234 / 60.0)).abs() < 1e-9);
            assert!((p["lon"].as_f64().unwrap() - (174.0 + 45.678 / 60.0)).abs() < 1e-9);
            assert!((p["speed"].as_f64().unwrap() - 45.6 / 3.6).abs() < 1e-9);
        }
    }

    #[test]
    fn west_bad_digits_and_garbage_sender() {
        let mut out = vec![];
        record(&gps("U7", false, "4012300", true, "07405120", "235959", "01", "0000"), true, &mut out);
        assert!((out[0].1["lon"].as_f64().unwrap() + (74.0 + 5.12 / 60.0)).abs() < 1e-9);
        assert!((out[0].1["lat"].as_f64().unwrap() - (40.0 + 12.3 / 60.0)).abs() < 1e-9);
        out.clear();
        let mut m = gps("U7", false, "4012300", true, "07405120", "235959", "01", "0000");
        put(&mut m, 324, 328, 12); // not a digit: no position, the message still comes
        put(&mut m, 204, 212, 0x81); // nor a receiver
        record(&m, true, &mut out);
        assert_eq!(out.len(), 1);
        assert!(out[0].1["fields"]["lat"].is_null() && out[0].1["fields"]["to"].is_null());
        out.clear();
        put(&mut m, 44, 52, 0x07); // a control character in the sender: dropped
        record(&m, true, &mut out);
        assert!(out.is_empty());
    }
}
