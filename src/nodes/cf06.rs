//! dec.cf06 (Changfeng / Aerospace Newsky CF-06-AH) and dec.gth6 (the "GTH" frame): one decoder, two kinds.
//!
//! Ported from rs1729's RS, demod/mod/cf06ht03mod.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same file ships in radiosonde_auto_rx (Project Horus, GPL-3.0). rs1729 names the
//! second frame "HT03G-1U (GTH3)" and outputs it as type "GTH"; radiosonde_auto_rx (auto_rx/autorx/sondehub.py,
//! decode.py, README) reports that type as the Changwang GTH-6 and decodes it with this file. Ported: the frame (2400
//! baud FSK, preamble and header 2D D4 63, 109 bytes LSB first), the CF-06 block (serial, GPS time of week, position,
//! velocity, CRC-16 of the first message, as auto_rx runs it: without the Reed-Solomon option) and the GTH block
//! (serial, UTC time of day, position as radians, velocity, temperature, humidity, pressure, CRC-16). Neither frame
//! carries a date: records have no `at` of their own.
use super::sonde::{records, Fix, Frames, Sonde};
use crate::{sonde_manifest, Kind};
use serde_json::Value;

pub const KIND_CF06: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.cf06",
        "CF-06 radiosondes",
        "Changfeng CF-06 weather balloons: serial, position, height, climb, speed",
        "[[400000000, 406000000]]",
        r#"["cf-06", "changfeng", "radiosonde", "china"]"#
    ),
    make: |_| Box::new(Sonde::new(Cf06 { gth: false })),
};

pub const KIND_GTH6: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.gth6",
        "GTH-6 radiosondes",
        "Changwang GTH-6 weather balloons: serial, position, height, climb, speed, temperature, humidity, pressure",
        "[[400000000, 406000000]]",
        r#"["gth-6", "changwang", "radiosonde", "china"]"#
    ),
    make: |_| Box::new(Sonde::new(Cf06 { gth: true })),
};

const RAW_HEADER: &str = concat!("01010101", "01010101", "01010101", "01010101", "01010101", "10110100", "00101011", "11000110");
const FRAME_LEN: usize = 109;
const OFS: usize = 5;

fn crc16(b: &[u8]) -> u16 {
    let mut r = 0u16;
    for &x in b {
        r ^= (x as u16) << 8;
        for _ in 0..8 {
            r = if r & 0x8000 != 0 { r << 1 ^ 0x1021 } else { r << 1 };
        }
    }
    r
}

fn crc16rev(b: &[u8]) -> u16 {
    let mut r = 0u16;
    for &x in b {
        r ^= x as u16;
        for _ in 0..8 {
            r = if r & 1 == 1 { r >> 1 ^ 0x8408 } else { r >> 1 };
        }
    }
    r
}

fn le(b: &[u8]) -> u32 {
    b.iter().rev().fold(0, |v, &x| v << 8 | x as u32)
}

/// North and east velocity → (speed, heading 0–360).
fn hv(vn: f64, ve: f64) -> (f64, f64) {
    (vn.hypot(ve), ve.atan2(vn).to_degrees().rem_euclid(360.0))
}

pub struct Cf06 {
    gth: bool,
}

impl Cf06 {
    fn cf06(f: &[u8]) -> Option<Fix> {
        let m = &f[OFS..];
        if (m[47] as u16) << 8 | m[48] as u16 != crc16(&m[7..47]) {
            return None;
        }
        let sn = m[7..11].iter().fold(0u32, |s, &b| s * 100 + (b % 100) as u32);
        let tow = le(&m[11..15]);
        let i4 = |p: usize| le(&m[p..p + 4]) as i32 as f64;
        let i2 = |p: usize| le(&m[p..p + 2]) as u16 as i16 as f64 / 100.0;
        let (speed, heading) = hv(i2(29), i2(27));
        let frame = (tow + 500) / 1000;
        (frame != 0 || sn != 0).then(|| Fix {
            id: format!("CF6-{sn:08}"),
            frame: Some(frame as f64),
            lon: Some(i4(15) / 1e7),
            lat: Some(i4(19) / 1e7),
            alt: Some(i4(23) / 1e3),
            speed: Some(speed),
            heading: Some(heading),
            climb: Some(-i2(31)),
            ..Default::default()
        })
    }

    fn gth(f: &[u8]) -> Option<Fix> {
        let m = &f[OFS..];
        if le(&m[100..102]) as u16 != crc16rev(&m[3..100]) {
            return None;
        }
        let sn = u32::from_be_bytes([m[7], m[8], m[9], m[10]]);
        let rad = |p: usize| f32::from_bits(le(&m[p..p + 4])) as f64 * 180.0 / std::f64::consts::PI;
        let i2 = |p: usize| le(&m[p..p + 2]) as u16 as i16 as f64 / 100.0;
        let (speed, heading) = hv(i2(28), i2(30));
        let frame = (m[97] as u32) << 8 | m[98] as u32;
        (frame != 0 || sn != 0).then(|| Fix {
            id: format!("GTH-{sn:08X}"),
            frame: Some(frame as f64),
            lon: Some(rad(16)),
            lat: Some(rad(20)),
            alt: Some(le(&m[24..28]) as i32 as f64 / 10.0),
            speed: Some(speed),
            heading: Some(heading),
            climb: Some(i2(32)),
            temp: Some(i2(84)),
            more: vec![("humidity", i2(88), "%"), ("pressure", le(&m[90..93]) as f64 / 100.0, "hPa")],
            ..Default::default()
        })
    }
}

impl Frames for Cf06 {
    const BAUD: f64 = 2400.0;
    const HEADER: &'static str = RAW_HEADER;
    const LEN: usize = 8 * FRAME_LEN;
    const BW: f64 = 12e3;

    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>) {
        let f: Vec<u8> = soft.chunks_exact(8).map(|c| c.iter().rev().fold(0u8, |v, s| v << 1 | (*s > 0.0) as u8)).collect();
        let cf06 = f[OFS + 5] == 0xAA && f[OFS + 6] == 0xAA;
        let fix = match (cf06, self.gth) {
            (true, false) => Self::cf06(&f),
            (false, true) => Self::gth(&f),
            _ => None,
        };
        if let Some(fix) = fix {
            records(&fix, out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::{chips, fsk_iq};
    use crate::{Meta, Node};

    fn air(f: &[u8]) -> Vec<u8> {
        let mut c = chips(&"01".repeat(40));
        c.extend(f.iter().flat_map(|b| (0..8).map(move |i| b >> i & 1)));
        c.extend(chips(&"01".repeat(40)));
        c
    }

    fn head() -> Vec<u8> {
        let mut f = vec![0xAAu8; 5];
        f.extend([0x2D, 0xD4, 0x63, 0x7F, 0xFF]);
        f.resize(FRAME_LEN, 0);
        f
    }

    fn cf06_frame() -> Vec<u8> {
        let mut f = head();
        let m = &mut f[OFS..];
        (m[5], m[6]) = (0xAA, 0xAA);
        m[7..11].copy_from_slice(&[21, 6, 7, 89]);
        m[11..15].copy_from_slice(&(3 * 86_400_000u32 + 11 * 3_600_000 + 42 * 60_000 + 12_345).to_le_bytes());
        m[15..19].copy_from_slice(&1_164_000_000i32.to_le_bytes());
        m[19..23].copy_from_slice(&399_000_000i32.to_le_bytes());
        m[23..27].copy_from_slice(&12_345_678i32.to_le_bytes());
        m[27..29].copy_from_slice(&(-1000i16).to_le_bytes()); // vE
        m[29..31].copy_from_slice(&0i16.to_le_bytes()); // vN
        m[31..33].copy_from_slice(&(-500i16).to_le_bytes()); // -vU
        let c = crc16(&m[7..47]);
        (m[47], m[48]) = ((c >> 8) as u8, c as u8);
        f
    }

    fn gth_frame() -> Vec<u8> {
        let mut f = head();
        let m = &mut f[OFS..];
        (m[5], m[6]) = (0xFF, 0xEE);
        m[7..11].copy_from_slice(&0x1A2B3C4Du32.to_be_bytes());
        m[16..20].copy_from_slice(&(116.4f32.to_radians()).to_le_bytes());
        m[20..24].copy_from_slice(&(39.9f32.to_radians()).to_le_bytes());
        m[24..28].copy_from_slice(&123_456i32.to_le_bytes());
        m[28..30].copy_from_slice(&1000i16.to_le_bytes()); // vN
        m[30..32].copy_from_slice(&0i16.to_le_bytes()); // vE
        m[32..34].copy_from_slice(&550i16.to_le_bytes()); // vU
        m[84..86].copy_from_slice(&(-4250i16).to_le_bytes());
        m[88..90].copy_from_slice(&3550i16.to_le_bytes());
        m[90..93].copy_from_slice(&[0x40, 0x0D, 0x03]); // 0x030D40: 2000.00 hPa
        (m[97], m[98]) = (0x01, 0x02);
        let c = crc16rev(&m[3..100]);
        m[100..102].copy_from_slice(&c.to_le_bytes());
        f
    }

    fn run(gth: bool) -> Vec<(String, Value)> {
        let c = [air(&cf06_frame()), air(&gth_frame())].concat();
        let iq = fsk_iq(&c, 2400.0, 48000.0, 2100.0, 500.0, 0.25);
        let mut node = Sonde::new(Cf06 { gth });
        node.push("in", &iq, Meta { rate: 48000.0, center: 404e6 });
        node.take()
    }

    #[test]
    fn cf06_frames() {
        let recs = run(false);
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 1, "{recs:?}");
        let p = pos[0];
        assert_eq!(p["id"], "CF6-21060789");
        assert_eq!(p["lon"], 116.4);
        assert_eq!(p["lat"], 39.9);
        assert_eq!(p["alt_m"], 12345.678);
        assert_eq!(p["speed"], 10.0);
        assert_eq!(p["track"], 270.0);
        assert!(p.get("at").is_none());
        let t = &recs.iter().find(|r| r.0 == "tlm").unwrap().1;
        assert_eq!(t["values"]["climb"]["value"], 5.0);
    }

    #[test]
    fn gth_frames() {
        let recs = run(true);
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 1, "{recs:?}");
        let p = pos[0];
        assert_eq!(p["id"], "GTH-1A2B3C4D");
        assert!((p["lon"].as_f64().unwrap() - 116.4).abs() < 1e-4 && (p["lat"].as_f64().unwrap() - 39.9).abs() < 1e-4);
        assert_eq!(p["alt_m"], 12345.6);
        assert_eq!(p["speed"], 10.0);
        assert_eq!(p["track"], 0.0);
        let t = &recs.iter().find(|r| r.0 == "tlm").unwrap().1;
        assert_eq!(t["values"]["climb"]["value"], 5.5);
        assert_eq!(t["values"]["temp"]["value"], -42.5);
        assert_eq!(t["values"]["humidity"]["value"], 35.5);
        assert_eq!(t["values"]["frame"]["value"], 258.0);
    }
}
