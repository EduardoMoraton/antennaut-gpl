//! dec.mrz: Meteo-Radiy MRZ-N1 / MP3-H1 ("MRZ-H1") radiosondes.
//!
//! Ported from rs1729's RS, demod/mod/mp3h1mod.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same file ships in radiosonde_auto_rx (Project Horus, GPL-3.0). Ported: the frame
//! (2400 baud Manchester, 51 bytes after the header), its CRC-16, both layouts (ECEF position and velocity, or
//! latitude/longitude), the time, the date and the two serial numbers from the configuration channels, and auto_rx's
//! output condition (CRC good, date and both serials known, time moving on). Not ported: the PTU calibration.
use super::sonde::{ecef_to_geo, ecef_vel, records, utc_ms, Fix, Frames, Sonde};
use crate::{sonde_manifest, Kind};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.mrz",
        "MRZ-H1 radiosondes",
        "Meteo-Radiy MRZ-H1 (MP3-H1) weather balloons: serial, position, height, climb, speed",
        "[[400000000, 406000000]]",
        r#"["mrz", "mrz-h1", "radiosonde", "sonde"]"#
    ),
    make: |_| Box::new(Sonde::new(Mrz::default())),
};

// preamble and header, Manchester (10 → 1, 01 → 0)
const RAW_HEADER: &str = "10011001100110011001100110011001100110101010";
const CRCLEN_ECEF: usize = 45;
const CRCLEN_LATLON: usize = 42;
const BITS: usize = (CRCLEN_ECEF + 6) * 8;
const BITS_OFS: usize = 8;

fn crc16rev(b: &[u8]) -> u16 {
    let mut r = 0xFFFFu16;
    for &x in b {
        r ^= x as u16;
        for _ in 0..8 {
            r = if r & 1 == 1 { r >> 1 ^ 0xA001 } else { r >> 1 };
        }
    }
    r
}

fn le(b: &[u8]) -> u32 {
    b.iter().rev().fold(0, |v, &x| v << 8 | x as u32)
}

#[derive(Default)]
pub struct Mrz {
    sn_c: u32,
    sn_d: u32,
    date: Option<(i64, i64, i64)>,
    last: f64,
}

impl Mrz {
    fn parse(&mut self, f: &[u8], out: &mut Vec<(String, Value)>) {
        let crclen = if le(&f[30..32]) == 0xFFFF { CRCLEN_LATLON } else { CRCLEN_ECEF };
        if le(&f[crclen + 3..crclen + 5]) as u16 != crc16rev(&f[3..3 + crclen]) {
            return;
        }
        let ofs = if crclen == CRCLEN_ECEF { 0 } else { -3isize };
        let at = |p: usize| (p as isize + ofs) as usize;
        let cfg = le(&f[at(44)..at(44) + 4]);
        match f[3] & 0xF {
            0xC => {
                if cfg != self.sn_c && self.sn_c > 0 {
                    (self.sn_d, self.date) = (0, None);
                }
                self.sn_c = cfg;
            }
            0xD => {
                if cfg != self.sn_d && self.sn_d > 0 {
                    (self.sn_c, self.date) = (0, None);
                }
                self.sn_d = cfg;
            }
            0xF => self.date = Some(((cfg % 100) as i64 + 2000, (cfg / 100 % 100) as i64, (cfg / 10000 % 100) as i64)),
            _ => {}
        }
        let (h, mi, s) = (f[4] as i64, f[5] as i64, f[6] as f64);
        let Some((y, mo, d)) = self.date.filter(|_| self.sn_c > 0 && self.sn_d > 0) else { return };
        let t = utc_ms(y, mo, d, h, mi, s);
        if t <= self.last {
            return;
        }
        let i4 = |p: usize| le(&f[p..p + 4]) as i32 as f64;
        let i2 = |p: usize| le(&f[p..p + 2]) as u16 as i16 as f64;
        let mut fix = Fix { id: format!("MRZ-{}-{}", self.sn_c, self.sn_d), at: Some(t), ..Default::default() };
        if ofs == 0 {
            let (lat, lon, alt) = ecef_to_geo(i4(8) / 100.0, i4(12) / 100.0, i4(16) / 100.0);
            let (vh, dir, vu) = ecef_vel(lat, lon, i2(20) / 100.0, i2(22) / 100.0, i2(24) / 100.0);
            (fix.lat, fix.lon, fix.alt, fix.speed, fix.heading, fix.climb) = (Some(lat), Some(lon), Some(alt), Some(vh), Some(dir), Some(vu));
            fix.sats = Some(f[26] as f64);
        } else {
            (fix.lat, fix.lon, fix.alt) = (Some(i4(7) * 1e-6), Some(i4(11) * 1e-6), Some(i4(15) * 1e-2));
            (fix.speed, fix.heading) = (Some(i2(19) / 100.0), Some(le(&f[21..23]) as f64 / 100.0));
            fix.sats = Some(f[23] as f64);
        }
        // rs1729's plausibility check (an all-zero ECEF position)
        if fix.alt.is_some_and(|a| !(-1000.0..=80000.0).contains(&a)) {
            return;
        }
        self.last = t;
        records(&fix, out);
    }
}

impl Frames for Mrz {
    const BAUD: f64 = 2399.0;
    const HEADER: &'static str = RAW_HEADER;
    const LEN: usize = 2 * BITS;
    const BW: f64 = 9e3;
    const THRES: f32 = 0.76;

    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>) {
        // rs1729's manchester1: 10 → 1
        let bits: Vec<u8> = crate::dsp::manchester(soft).iter().map(|s| (*s < 0.0) as u8).collect();
        let f: Vec<u8> = bits[BITS_OFS..].chunks_exact(8).map(|c| c.iter().fold(0, |v, &b| v << 1 | b)).collect();
        self.parse(&f, out);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::{chips, fsk_iq};
    use crate::{Meta, Node};

    fn geo_to_ecef(lat: f64, lon: f64, h: f64) -> (f64, f64, f64) {
        let (a, f) = (6378137.0f64, 1.0 / 298.257223563);
        let e2 = f * (2.0 - f);
        let (p, l) = (lat.to_radians(), lon.to_radians());
        let n = a / (1.0 - e2 * p.sin().powi(2)).sqrt();
        ((n + h) * p.cos() * l.cos(), (n + h) * p.cos() * l.sin(), (n * (1.0 - e2) + h) * p.sin())
    }

    /// One ECEF frame: configuration channel `sub`, its value, the time.
    fn frame(sub: u8, cfg: u32, sec: u8) -> Vec<u8> {
        let mut f = vec![0u8; 50];
        f[3] = 0x80 | sub;
        (f[4], f[5], f[6]) = (11, 42, sec);
        let (x, y, z) = geo_to_ecef(55.75, 37.62, 12345.0);
        for (k, v) in [x, y, z].iter().enumerate() {
            f[8 + 4 * k..12 + 4 * k].copy_from_slice(&((v * 100.0).round() as i32).to_le_bytes());
        }
        // 10 m/s north, 2 m/s up at (55.75, 37.62): back to ECEF
        let (p, l) = (55.75f64.to_radians(), 37.62f64.to_radians());
        let (vn, vu) = (10.0, 2.0);
        let v = [-p.sin() * l.cos() * vn + p.cos() * l.cos() * vu, -p.sin() * l.sin() * vn + p.cos() * l.sin() * vu, p.cos() * vn + p.sin() * vu];
        for (k, v) in v.iter().enumerate() {
            f[20 + 2 * k..22 + 2 * k].copy_from_slice(&((v * 100.0).round() as i16).to_le_bytes());
        }
        f[26] = 11;
        f[44..48].copy_from_slice(&cfg.to_le_bytes());
        let c = crc16rev(&f[3..3 + CRCLEN_ECEF]);
        f[48..50].copy_from_slice(&c.to_le_bytes());
        let mut bits: Vec<u8> = chips("1010101010101010101010").to_vec(); // the header's 22 bits (8 before byte 0)
        bits.truncate(BITS_OFS);
        bits.extend(f.iter().flat_map(|b| (0..8).rev().map(move |i| b >> i & 1)));
        assert_eq!(bits.len(), BITS);
        let mut c = chips(RAW_HEADER);
        for b in &bits[22..] {
            c.extend(if *b == 1 { [1, 0] } else { [0, 1] });
        }
        c
    }

    #[test]
    fn radio_to_records() {
        let mut c = chips(&"10".repeat(50));
        for (k, sub) in (0..16u8).chain(0..4).enumerate() {
            let cfg = match sub {
                0xC => 1234567,
                0xD => 890,
                0xF => 150626,
                _ => 0,
            };
            c.extend(frame(sub, cfg, k as u8));
            c.extend(chips(&"10".repeat(40)));
        }
        let iq = fsk_iq(&c, 2399.0, 96000.0, 2400.0, -600.0, 0.3);
        let mut node = Sonde::new(Mrz::default());
        let mut recs = vec![];
        for b in iq.chunks(9600) {
            node.push("in", b, Meta { rate: 96000.0, center: 403e6 });
            recs.extend(node.take());
        }
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 5, "{recs:?}");
        let p = pos[4];
        assert_eq!(p["id"], "MRZ-1234567-890");
        assert!((p["lat"].as_f64().unwrap() - 55.75).abs() < 1e-6 && (p["lon"].as_f64().unwrap() - 37.62).abs() < 1e-6);
        assert!((p["alt_m"].as_f64().unwrap() - 12345.0).abs() < 0.05);
        assert!((p["speed"].as_f64().unwrap() - 10.0).abs() < 0.02 && p["track"].as_f64().unwrap().min(360.0 - p["track"].as_f64().unwrap()) < 0.2);
        assert_eq!(p["at"], utc_ms(2026, 6, 15, 11, 42, 19.0));
        let t = recs.iter().rev().find(|r| r.0 == "tlm").unwrap();
        assert!((t.1["values"]["climb"]["value"].as_f64().unwrap() - 2.0).abs() < 0.02);
        assert_eq!(t.1["values"]["sats"]["value"], 11.0);
    }
}
