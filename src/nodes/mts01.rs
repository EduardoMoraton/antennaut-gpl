//! dec.mts01: Meteosis MTS01 radiosondes.
//!
//! Ported from rs1729's RS, demod/mod/mts01mod.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same file ships in radiosonde_auto_rx (Project Horus, GPL-3.0). Ported: the frame
//! (1200 baud FSK, header AA AA B4 2B, 131 bytes: a 0x80, 128 bytes of comma-separated text, CRC-16), its fields (id,
//! frame number, date and time, battery, position, heading, speed) and the temperature from the thermistor resistance
//! with rs1729's B-parameter guess.
use super::sonde::{records, utc_ms, Fix, Frames, Sonde};
use crate::{sonde_manifest, Kind};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.mts01",
        "MTS01 radiosondes",
        "Meteosis MTS01 weather balloons: serial, position, height, speed, battery",
        "[[400000000, 406000000]]",
        r#"["mts01", "meteosis", "radiosonde", "sonde"]"#
    ),
    make: |_| Box::new(Sonde::new(Mts01)),
};

const RAW_HEADER: &str = "10101010101010101011010000101011";
const FRAMELEN: usize = 131;
const DATLEN: usize = 128;

/// rs1729's crc16_re: CRC-16/0x8005 from 0xFFFF, the result bit-reversed.
fn crc16_re(b: &[u8]) -> u16 {
    let mut r = 0xFFFFu16;
    for &x in b {
        r ^= (x as u16) << 8;
        for _ in 0..8 {
            r = if r & 0x8000 != 0 { r << 1 ^ 0x8005 } else { r << 1 };
        }
    }
    r.reverse_bits()
}

/// atof: the number at the start of the text, 0 if none.
fn atof(s: &str) -> f64 {
    let s = s.trim_start();
    let n = s.char_indices().take_while(|(i, c)| c.is_ascii_digit() || *c == '.' || (*i == 0 && (*c == '-' || *c == '+'))).count();
    s[..n].parse().unwrap_or(0.0)
}

pub struct Mts01;

impl Frames for Mts01 {
    const BAUD: f64 = 1200.0;
    const HEADER: &'static str = RAW_HEADER;
    const LEN: usize = 32 + 8 * FRAMELEN;
    const BW: f64 = 4e3;
    // over 0.7 a polarity-flipped preamble (a one-symbol shift of 1010…) can pass for the header

    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>) {
        let f: Vec<u8> = soft[32..].chunks_exact(8).map(|c| c.iter().fold(0u8, |v, s| v << 1 | (*s > 0.0) as u8)).collect();
        let dat = &f[1..1 + DATLEN];
        if (f[1 + DATLEN] as u16 | (f[2 + DATLEN] as u16) << 8) != crc16_re(dat) {
            return;
        }
        let text: String = dat.iter().take_while(|b| **b != 0).map(|&b| b as char).collect();
        let fld: Vec<&str> = text.split(',').collect();
        let get = |n: usize| fld.get(n).copied().unwrap_or("");
        let dt = get(3).as_bytes();
        let num = |a: usize| std::str::from_utf8(dt.get(a..a + 2).unwrap_or(b"0")).ok().and_then(|s| s.parse::<i64>().ok()).unwrap_or(0);
        let r = atof(get(11));
        // rs1729's get_Temp: B = 3000 K, R0 = 15 at 0 °C (a guess, as in the source)
        let t = if r > 0.0 { 1.0 / (1.0 / 273.15 + (r / 15.0).ln() / 3000.0) - 273.15 } else { -273.15 };
        let fix = Fix {
            id: format!("MTS01-{}", get(0).chars().take(8).collect::<String>()),
            at: (dt.len() >= 12).then(|| utc_ms(num(0) + 2000, num(2), num(4), num(6), num(8), num(10) as f64)),
            frame: Some(atof(get(2)).trunc()),
            lat: Some(atof(get(5))),
            lon: Some(atof(get(6))),
            alt: Some(atof(get(7))),
            heading: Some(atof(get(8))),
            speed: Some(atof(get(9))),
            batt: Some(atof(get(4)).trunc() / 1000.0),
            temp: (t > -270.0).then_some(t),
            ..Default::default()
        };
        records(&fix, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::{chips, fsk_iq};
    use crate::{Meta, Node};

    fn frame(text: &str) -> Vec<u8> {
        let mut f = vec![0x80u8];
        let mut d = text.as_bytes().to_vec();
        d.resize(DATLEN, 0);
        f.extend(&d);
        f.extend(crc16_re(&d).to_le_bytes());
        let mut c = chips(RAW_HEADER);
        c.extend(f.iter().flat_map(|b| (0..8).rev().map(move |i| b >> i & 1)));
        c
    }

    #[test]
    fn radio_to_records() {
        let mut c = chips(&"10".repeat(40));
        for k in 0..3 {
            c.extend(frame(&format!("2306A1B2,1,{},26061511421{k},3712,-23.456789,-46.654321,12345.6,270.5,12.3,0,15.0,15.0,40", 100 + k)));
            c.extend(chips(&"10".repeat(40)));
        }
        let iq = fsk_iq(&c, 1200.0, 48000.0, 640.0, 300.0, 0.2);
        let mut node = Sonde::new(Mts01);
        node.push("in", &iq, Meta { rate: 48000.0, center: 403e6 });
        let recs = node.take();
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 3, "{recs:?}");
        let p = pos[2];
        assert_eq!(p["id"], "MTS01-2306A1B2");
        assert_eq!(p["lat"], -23.456789);
        assert_eq!(p["lon"], -46.654321);
        assert_eq!(p["alt_m"], 12345.6);
        assert_eq!(p["track"], 270.5);
        assert_eq!(p["speed"], 12.3);
        assert_eq!(p["at"], utc_ms(2026, 6, 15, 11, 42, 12.0));
        let t = recs.iter().rev().find(|r| r.0 == "tlm").unwrap();
        assert_eq!(t.1["values"]["batt"]["value"], 3.712);
        assert!(t.1["values"]["temp"]["value"].as_f64().unwrap().abs() < 1e-6, "R = R0 → 0 °C");
        assert_eq!(t.1["values"]["frame"]["value"], 102.0);
    }
}
