//! dec.rsid: RSID, the Reed-Solomon mode identifier that fldigi and other programs send before a transmission.
//!
//! Ported from fldigi (https://github.com/w1hkj/fldigi): src/rsid/rsid.cxx, src/rsid/rsid_defs.cxx, src/include/rsid.h.
//! Copyright (C) 2008-2014 Dave Freese, W1HKJ; Copyright (C) 2009-2012 Stelios Bounanos, M0GLD; Copyright (C) 2012
//! John Douyere, VK2ETA. RSID itself is Patrick Lindecker's (F6CTE). This program is free software: you can
//! redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free
//! Software Foundation, either version 3 of the License, or (at your option) any later version.
//!
//! As fldigi's receiver: audio at 11025 Hz, a 2048-point Hamming-windowed FFT every 512 samples (half an RSID symbol),
//! the strongest of 16 tones (two bins apart) per bin and time slice, and every code word of both tables compared by
//! Hamming distance (fldigi's default of at most one wrong symbol) at every start bin. The escape code opens fldigi's
//! second table for the next 27 symbols. Changes: the centre is reported as the transmitter's (tone 7, fldigi adds half
//! a bin), the search band comes from `search_hz` around 1500 Hz, and only upper-sideband audio is searched.
use super::afsk::Resampler;
use crate::dsp::{fft, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Rsid::default()) };

const MANIFEST: &str = r#"{"kind": "dec.rsid", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "RSID (mode identification)",
  "help": "Finds the mode and centre of a transmission from its RSID burst and asks the host to start its decoder", "icon": "scan-search", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}, {"id": "ctl", "type": "control"}],
  "params": [{"id": "search_hz", "type": "bw", "name": "Search", "unit": "Hz", "default": 3000, "min": 200, "max": 48000, "step": 100}],
  "requires": {"tx": "never"}, "cost": "light", "aliases": ["rsid", "rs id", "mode id", "digimode id", "txid"]}"#;

const SR: f64 = 11025.0;
const NFFT: usize = 2048; // RSID_ARRAY_SIZE
const HALF: usize = 1024; // RSID_FFT_SIZE
const HOP: usize = 512; // RSID_FFT_SAMPLES
const NSYM: usize = 15;
const NTIMES: usize = 2 * NSYM;
const RESOLUTION: usize = 1; // progdefaults.RsID_label_type, "medium"
const ESCAPE: u16 = 6;
const EOT: u16 = 263;
const TTL_S: u32 = 60;

#[rustfmt::skip]
const SQUARES: [u8; 256] = [
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,15,
    0, 2, 4, 6, 8,10,12,14, 9,11,13,15, 1, 3, 5, 7,
    0, 3, 6, 5,12,15,10, 9, 1, 2, 7, 4,13,14,11, 8,
    0, 4, 8,12, 9,13, 1, 5,11,15, 3, 7, 2, 6,10,14,
    0, 5,10,15,13, 8, 7, 2, 3, 6, 9,12,14,11, 4, 1,
    0, 6,12,10, 1, 7,13,11, 2, 4,14, 8, 3, 5,15, 9,
    0, 7,14, 9, 5, 2,11,12,10,13, 4, 3,15, 8, 1, 6,
    0, 8, 9, 1,11, 3, 2,10,15, 7, 6,14, 4,12,13, 5,
    0, 9,11, 2,15, 6, 4,13, 7,14,12, 5, 8, 1, 3,10,
    0,10,13, 7, 3, 9,14, 4, 6,12,11, 1, 5,15, 8, 2,
    0,11,15, 4, 7,12, 8, 3,14, 5, 1,10, 9, 2, 6,13,
    0,12, 1,13, 2,14, 3,15, 4, 8, 5, 9, 6,10, 7,11,
    0,13, 3,14, 6,11, 5, 8,12, 1,15, 2,10, 7, 9, 4,
    0,14, 5,11,10, 4,15, 1,13, 3, 8, 6, 7, 9, 2,12,
    0,15, 7, 8,14, 1, 9, 6, 5,10, 2,13,11, 4,12, 3,
];
const INDICES: [usize; 12] = [2, 4, 8, 9, 11, 15, 7, 14, 5, 10, 13, 3];

/// rsid_defs.cxx RSID_LIST (the escape code included, the NONE terminator left out).
#[rustfmt::skip]
const TABLE1: &[(u16, &str)] = &[
    (263, "EOT"), (6, "ESCAPE"),
    (1, "BPSK31"), (110, "QPSK31"), (2, "BPSK63"), (3, "QPSK63"), (4, "BPSK125"), (5, "QPSK125"), (126, "BPSK250"), (127, "QPSK250"), (173, "BPSK500"),
    (183, "PSK125R"), (186, "PSK250R"), (187, "PSK500R"), (7, "PSKFEC31"), (8, "PSK10"),
    (9, "MT63_500_LG"), (10, "MT63_500_ST"), (11, "MT63_500_VST"), (12, "MT63_1000_LG"), (13, "MT63_1000_ST"), (14, "MT63_1000_VST"),
    (15, "MT63_2000_LG"), (17, "MT63_2000_ST"), (18, "MT63_2000_VST"),
    (19, "PSKAM10"), (20, "PSKAM31"), (21, "PSKAM50"), (22, "PSK63F"), (23, "PSK220F"), (24, "CHIP64"), (25, "CHIP128"), (26, "CW"),
    (27, "CCW_OOK_12"), (28, "CCW_OOK_24"), (29, "CCW_OOK_48"), (30, "CCW_FSK_12"), (31, "CCW_FSK_24"), (33, "CCW_FSK_48"),
    (34, "PACTOR1_FEC"), (113, "PACKET_110"), (35, "PACKET_300"), (36, "PACKET_1200"),
    (37, "RTTY_ASCII_7"), (38, "RTTY_ASCII_8"), (39, "RTTY_45"), (40, "RTTY_50"), (41, "RTTY_75"), (42, "AMTOR_FEC"),
    (43, "THROB_1"), (44, "THROB_2"), (45, "THROB_4"), (46, "THROBX_1"), (47, "THROBX_2"), (146, "THROBX_4"),
    (204, "CONTESTIA_4_125"), (55, "CONTESTIA_4_250"), (54, "CONTESTIA_4_500"), (255, "CONTESTIA_4_1000"), (254, "CONTESTIA_4_2000"),
    (169, "CONTESTIA_8_125"), (49, "CONTESTIA_8_250"), (52, "CONTESTIA_8_500"), (117, "CONTESTIA_8_1000"), (247, "CONTESTIA_8_2000"),
    (275, "CONTESTIA_16_250"), (50, "CONTESTIA_16_500"), (53, "CONTESTIA_16_1000"), (259, "CONTESTIA_16_2000"),
    (51, "CONTESTIA_32_1000"), (201, "CONTESTIA_32_2000"), (194, "CONTESTIA_64_500"), (193, "CONTESTIA_64_1000"), (191, "CONTESTIA_64_2000"),
    (56, "VOICE"), (60, "MFSK8"), (57, "MFSK16"), (147, "MFSK32"), (148, "MFSK11"), (152, "MFSK22"),
    (61, "RTTYM_8_250"), (62, "RTTYM_16_500"), (63, "RTTYM_32_1000"), (65, "RTTYM_8_500"), (66, "RTTYM_16_1000"), (67, "RTTYM_4_500"),
    (68, "RTTYM_4_250"), (119, "RTTYM_8_1000"), (170, "RTTYM_8_125"),
    (203, "OLIVIA_4_125"), (75, "OLIVIA_4_250"), (74, "OLIVIA_4_500"), (229, "OLIVIA_4_1000"), (238, "OLIVIA_4_2000"),
    (163, "OLIVIA_8_125"), (69, "OLIVIA_8_250"), (72, "OLIVIA_8_500"), (116, "OLIVIA_8_1000"), (214, "OLIVIA_8_2000"),
    (70, "OLIVIA_16_500"), (73, "OLIVIA_16_1000"), (234, "OLIVIA_16_2000"), (71, "OLIVIA_32_1000"), (221, "OLIVIA_32_2000"), (211, "OLIVIA_64_2000"),
    (76, "PAX"), (77, "PAX2"), (78, "DOMINOF"), (79, "FAX"), (81, "SSTV"),
    (84, "DOMINOEX_4"), (85, "DOMINOEX_5"), (86, "DOMINOEX_8"), (87, "DOMINOEX_11"), (88, "DOMINOEX_16"), (90, "DOMINOEX_22"),
    (92, "DOMINOEX_4_FEC"), (93, "DOMINOEX_5_FEC"), (97, "DOMINOEX_8_FEC"), (98, "DOMINOEX_11_FEC"), (99, "DOMINOEX_16_FEC"), (101, "DOMINOEX_22_FEC"),
    (104, "FELD_HELL"), (105, "PSK_HELL"), (106, "HELL_80"), (107, "FM_HELL_105"), (108, "FM_HELL_245"),
    (114, "MODE_141A"), (123, "DTMF"), (125, "ALE400"), (131, "FDMDV"), (132, "JT65_A"), (134, "JT65_B"), (135, "JT65_C"),
    (136, "THOR_4"), (137, "THOR_8"), (138, "THOR_16"), (139, "THOR_5"), (143, "THOR_11"), (145, "THOR_22"),
    (153, "CALL_ID"), (155, "PACKET_PSK1200"), (156, "PACKET_PSK250"), (159, "PACKET_PSK63"), (172, "MODE_188_110A_8N1"),
];

/// rsid_defs.cxx RSID_LIST2, sent after the escape code.
#[rustfmt::skip]
const TABLE2: &[(u16, &str)] = &[
    (450, "PSK63RX4"), (457, "PSK63RX5"), (458, "PSK63RX10"), (460, "PSK63RX20"), (462, "PSK63RX32"),
    (467, "PSK125RX4"), (497, "PSK125RX5"), (513, "PSK125RX10"), (519, "PSK125X12"), (522, "PSK125RX12"), (527, "PSK125RX16"),
    (529, "PSK250RX2"), (533, "PSK250RX3"), (539, "PSK250RX5"), (541, "PSK250X6"), (545, "PSK250RX6"), (551, "PSK250RX7"),
    (553, "PSK500RX2"), (558, "PSK500RX3"), (564, "PSK500RX4"), (566, "PSK500X2"), (569, "PSK500X4"),
    (570, "PSK1000"), (580, "PSK1000R"), (587, "PSK1000X2"), (595, "PSK1000RX2"), (604, "PSK800RX2"), (610, "PSK800X2"),
    (620, "MFSK64"), (625, "MFSK128"), (639, "THOR25x4"), (649, "THOR50x1"), (653, "THOR50x2"), (658, "THOR100"),
    (662, "DOMINOEX_44"), (681, "DOMINOEX_88"), (687, "MFSK31"), (691, "DOMINOEX_MICRO"), (693, "THOR_MICRO"),
    (1026, "MFSK64L"), (1029, "MFSK128L"), (1066, "PSK8P125"), (1071, "PSK8P250"), (1076, "PSK8P500"), (1047, "PSK8P1000"),
    (1037, "PSK8P125F"), (1038, "PSK8P250F"), (1043, "PSK8P500F"), (1078, "PSK8P1000F"), (1058, "PSK8P1200F"),
    (1239, "PSK8P125FL"), (2052, "PSK8P250FL"), (2053, "OFDM500F"), (2094, "OFDM7F0F"), (2118, "OFDM2000"), (2110, "OFDM2000F"),
    (1171, "IFKP"),
];

/// cRsId::Encode: the 12-bit code → its 15 tones (RS over GF(16)).
pub fn encode(code: u16) -> [u8; NSYM] {
    let mut r = [0u8; NSYM];
    r[0] = (code >> 8) as u8 & 0xF;
    r[1] = (code >> 4) as u8 & 0xF;
    r[2] = code as u8 & 0xF;
    for &ix in &INDICES {
        for j in (1..NSYM).rev() {
            r[j] = r[j - 1] ^ SQUARES[((r[j] as usize) << 4) + ix];
        }
        r[0] = SQUARES[((r[0] as usize) << 4) + ix];
    }
    r
}

/// The Antennaut decoder (kind and params) that receives a mode, where it has one.
fn decoder(tag: &str) -> Option<(&'static str, Value)> {
    let p: Vec<&str> = tag.split('_').collect();
    let num = |s: &str| s.parse::<u32>().ok();
    Some(match p.as_slice() {
        [m] if ["BPSK31", "BPSK63", "BPSK125", "QPSK31", "QPSK63"].contains(m) => ("dec.psk", json!({ "mode": m.to_lowercase() })),
        ["MT63", bw, il] if ["500", "1000", "2000"].contains(bw) && ["LG", "ST"].contains(il) => {
            ("dec.mt63", json!({ "bw": bw, "interleave": if *il == "LG" { "long" } else { "short" } }))
        }
        [t @ ("THROB" | "THROBX"), n] if ["1", "2", "4"].contains(n) => ("dec.throb", json!({ "mode": n, "x": *t == "THROBX" })),
        [m @ ("OLIVIA" | "CONTESTIA"), t, b] if num(t).is_some_and(|t| t.is_power_of_two() && (4..=64).contains(&t)) => {
            ("dec.olivia", json!({ "mode": m.to_lowercase(), "tones": t, "bw": b }))
        }
        [m] if m.starts_with("MFSK") => ("dec.mfsk", json!({ "mode": m.to_lowercase() })),
        [m @ ("DOMINOEX" | "THOR"), n, ..] if ["4", "5", "8", "11", "16", "22"].contains(n) => {
            ("dec.thor", json!({ "mode": format!("{}{n}", m.to_lowercase()) }))
        }
        ["RTTY", b @ ("45" | "50" | "75")] => ("dec.rtty", json!({ "baud": if *b == "45" { "45.45" } else { b } })),
        ["CW"] => ("dec.cw", json!({})),
        ["FELD", "HELL"] => ("dec.hell", json!({ "mode": "feld" })),
        _ => return None,
    })
}

struct Rx {
    rs: Resampler,
    x: Vec<f32>,
    a: Vec<f32>,
    win: Vec<f64>,
    buckets: Vec<[u8; HALF]>,
    /// Seconds left to hear the code after an escape (rsid_secondary_time_out).
    second: f64,
}

pub struct Rsid {
    search: f64,
    codes: [Vec<(u16, &'static str, [u8; NSYM])>; 2],
    rx: Option<Rx>,
    out: Vec<(String, Value)>,
}

impl Default for Rsid {
    fn default() -> Self {
        let codes = [TABLE1, TABLE2].map(|t| t.iter().map(|&(c, n)| (c, n, encode(c))).collect());
        Rsid { search: 3000.0, codes, rx: None, out: vec![] }
    }
}

impl Rx {
    fn new(rate: f64) -> Self {
        // cRsId::reset: 1024 zeros, then input
        let win = (0..NFFT).map(|i| 0.54 - 0.46 * (2.0 * std::f64::consts::PI * i as f64 / NFFT as f64).cos()).collect();
        Rx { rs: Resampler::new(rate, SR, 5000.0), x: vec![0.0; HALF], a: vec![], win, buckets: vec![[0; HALF]; NTIMES], second: 0.0 }
    }

    fn reset(&mut self) {
        self.buckets.iter_mut().for_each(|b| *b = [0; HALF]);
        self.second = 0.0;
    }

    /// The FFT of the newest 2048 samples into a new time slice of buckets (CalculateBuckets, both parities).
    fn slice(&mut self) {
        let mut z: Vec<C> = self.x[..NFFT].iter().zip(&self.win).map(|(&v, w)| C::new(v as f64 * w, 0.0)).collect();
        fft(&mut z);
        let amp: Vec<f64> = z[..HALF].iter().map(|c| c.norm()).collect();
        self.buckets.rotate_left(1);
        let b = &mut self.buckets[NTIMES - 1];
        *b = [0; HALF];
        for i in 3..HALF - 32 - NTIMES {
            let mut best = 0;
            for k in 1..16 {
                if amp[i + 2 * k] > amp[i + 2 * best] {
                    best = k;
                }
            }
            b[i] = best as u8;
        }
    }

    /// search_amp: the code word and start bin with the fewest wrong symbols, if within the resolution.
    fn search(&self, codes: &[(u16, &'static str, [u8; NSYM])], lo: usize, hi: usize) -> Option<(usize, usize)> {
        let mut best: Option<(usize, usize, usize)> = None;
        for (n, (_, _, c)) in codes.iter().enumerate() {
            for j in lo..hi.saturating_sub(NTIMES) {
                let mut d = 0;
                for (i, &s) in c.iter().enumerate() {
                    if self.buckets[2 * i + 1][j] != s {
                        d += 1;
                        if d > RESOLUTION {
                            break;
                        }
                    }
                }
                if best.is_none_or(|b| d < b.2) {
                    best = Some((n, j, d));
                    if d == 0 {
                        break;
                    }
                }
            }
        }
        best.filter(|b| b.2 <= RESOLUTION).map(|b| (b.0, b.1))
    }
}

impl Rsid {
    fn found(&mut self, table: usize, n: usize, bin: usize) {
        let (code, tag, _) = self.codes[table][n];
        let hz = (bin + NSYM - 1) as f64 * SR / NFFT as f64;
        let mode = tag.replace('_', "-");
        let mut f = json!({ "mode": mode, "code": code, "hz": (hz * 10.0).round() / 10.0, "extended": table == 1 });
        let dec = decoder(tag);
        if let Some((kind, params)) = &dec {
            f["kind"] = json!(kind);
            f["params"] = params.clone();
        }
        self.out.push(("out".into(), json!({ "schema": "rsid.id", "key": mode, "ttl_s": TTL_S, "fields": f })));
        if code != EOT {
            // a tune any decoder downstream follows; kind and params let the host start the right one
            let mut c = json!({ "t": "tune", "hz": f["hz"], "mode": mode });
            if let Some((kind, params)) = dec {
                c["kind"] = json!(kind);
                c["params"] = params;
            }
            self.out.push(("ctl".into(), c));
        }
    }
}

impl Node for Rsid {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if !(meta.rate >= 4000.0) {
            return;
        }
        if self.rx.as_ref().is_none_or(|r| r.rs.rate != meta.rate) {
            self.rx = Some(Rx::new(meta.rate));
        }
        let bpf = NFFT as f64 / SR;
        let lo = (((1500.0 - self.search / 2.0) * bpf).max(0.0) as usize).max(3);
        let hi = (((1500.0 + self.search / 2.0) * bpf).max(0.0) as usize).min(HALF - 32);
        let mut hits = vec![];
        let r = self.rx.as_mut().unwrap();
        if r.second > 0.0 {
            r.second -= x.len() as f64 / meta.rate;
            if r.second <= 0.0 {
                r.reset();
            }
        }
        r.a.clear();
        r.rs.run(x, &mut r.a);
        r.x.extend_from_slice(&r.a);
        while r.x.len() >= NFFT {
            r.slice();
            r.x.drain(..HOP);
            if r.second <= 0.0 {
                if let Some((n, bin)) = r.search(&self.codes[0], lo, hi) {
                    if self.codes[0][n].0 == ESCAPE {
                        // 10 symbols of gap + 15 of code + 2 for timing errors
                        r.second = 27.0 * HALF as f64 / SR;
                    } else {
                        hits.push((0, n, bin));
                        r.reset();
                    }
                }
            } else if let Some((n, bin)) = r.search(&self.codes[1], lo, hi) {
                hits.push((1, n, bin));
                r.reset();
            }
        }
        for (t, n, bin) in hits {
            self.found(t, n, bin);
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &Value) {
        if id == "search_hz" {
            self.search = v.as_f64().filter(|s| s.is_finite()).unwrap_or(3000.0).clamp(200.0, 48000.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    /// cRsId::send: 5 silent symbols, the 15 tones (continuous phase) around `f0`, 5 silent symbols; with the escape,
    /// 10 more silent symbols and the second code. `drift` in Hz/s.
    fn burst(codes: &[u16], f0: f64, rate: f64, drift: f64) -> Vec<f32> {
        let len = (HALF as f64 / SR * rate).floor() as usize;
        let mut out = vec![0f32; 5 * len];
        let fr = f0 - SR * 7.0 / 1024.0;
        let mut ph = 0.0f64;
        for (k, &c) in codes.iter().enumerate() {
            if k > 0 {
                out.extend(vec![0f32; 10 * len]);
            }
            for t in encode(c) {
                for _ in 0..len {
                    let df = drift * out.len() as f64 / rate;
                    ph += 2.0 * std::f64::consts::PI * (fr + df + t as f64 * SR / 1024.0) / rate;
                    out.push(ph.sin() as f32);
                }
            }
        }
        out.extend(vec![0f32; 5 * len]);
        out
    }

    fn run(x: &[f32], rate: f64, search: f64) -> Vec<(String, Value)> {
        let mut n = Rsid::default();
        n.param("search_hz", &json!(search));
        let mut r = vec![];
        for b in x.chunks(4000) {
            n.push("in", b, Meta { rate, center: 0.0 });
            r.extend(n.take());
        }
        r
    }

    #[test]
    fn code_words_are_distinct_and_rs_spaced() {
        // RS(15,3) over GF(16): any two code words differ in at least 13 symbols
        let all: Vec<[u8; NSYM]> = TABLE1.iter().chain(TABLE2).map(|c| encode(c.0)).collect();
        for (i, a) in all.iter().enumerate() {
            for b in &all[i + 1..] {
                assert!(a.iter().zip(b).filter(|(x, y)| x != y).count() >= 13);
            }
        }
    }

    #[test]
    fn finds_mode_and_centre_in_noise() {
        let mut rng = Rng(5);
        for (code, f0, rate, tag) in [(12u16, 1500.0, 48000.0, "MT63-1000-LG"), (44, 1013.0, 8000.0, "THROB-2"), (1, 2210.0, 44100.0, "BPSK31")] {
            let mut x = vec![0f32; (rate * 0.7) as usize];
            x.extend(burst(&[code], f0, rate, 1.0));
            x.extend(vec![0f32; (rate * 0.5) as usize]);
            let x: Vec<f32> = x.iter().map(|v| 0.3 * v + 0.3 * rng.gauss()).collect();
            let r = run(&x, rate, 3000.0);
            let ids: Vec<&Value> = r.iter().filter(|r| r.0 == "out").map(|r| &r.1).collect();
            assert_eq!(ids.len(), 1, "{tag}: {r:?}");
            assert_eq!(ids[0]["fields"]["mode"], tag);
            let hz = ids[0]["fields"]["hz"].as_f64().unwrap();
            assert!((hz - f0).abs() < SR / NFFT as f64, "{tag}: {hz}"); // a bin, 5.4 Hz
            let ctl: Vec<&Value> = r.iter().filter(|r| r.0 == "ctl").map(|r| &r.1).collect();
            assert_eq!(ctl.len(), 1);
            assert_eq!(ctl[0]["t"], "tune");
        }
        let r = run(&burst(&[12], 1500.0, 48000.0, 0.0), 48000.0, 3000.0);
        assert_eq!(r[1].1["kind"], "dec.mt63");
        assert_eq!(r[1].1["params"], json!({ "bw": "1000", "interleave": "long" }));
    }

    #[test]
    fn escape_opens_the_second_table() {
        let mut x = vec![0f32; 8000];
        x.extend(burst(&[ESCAPE, 1171], 1500.0, 12000.0, -1.0));
        let r = run(&x, 12000.0, 3000.0);
        assert_eq!(r.len(), 2, "{r:?}");
        assert_eq!(r[0].1["fields"]["mode"], "IFKP");
        assert_eq!(r[0].1["fields"]["extended"], true);
    }

    #[test]
    fn search_band_and_noise_find_nothing() {
        let mut rng = Rng(9);
        let noise: Vec<f32> = (0..48000 * 20).map(|_| rng.gauss()).collect();
        assert!(run(&noise, 48000.0, 3000.0).is_empty());
        // a burst at 2500 Hz is outside 1500 ± 300
        assert!(run(&burst(&[12], 2500.0, 48000.0, 0.0), 48000.0, 600.0).is_empty());
    }
}
