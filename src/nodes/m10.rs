//! dec.m10: Meteomodem M10 (Trimble and Gtop GPS) and M20 radiosondes.
//!
//! Ported from rs1729's RS, demod/mod/m10m20mod.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same decoder ships in radiosonde_auto_rx (Project Horus, GPL-3.0). Ported: the
//! frame (Manchester, differentially coded, header 0x64 / 0x45), its checksum (checkM10), the frame types (M10 0x9F,
//! M2K2 0x8F, M10+ Gtop 0xAF, M20 0x20), GPS time, position and velocity, the serial numbers and the battery voltage.
//! The M10 sends at 9615 baud and the M20 at 9600: where rs1729 switches its rate after a bad checksum, two framers run
//! side by side and the frame whose checksum holds wins. Not ported: the PTU sensors (temperature, humidity, pressure).
use super::sonde::{gps_ms, records, utc_ms, Fix};
use crate::dsp::{manchester, FmFront, Framer};
use crate::{sonde_manifest, Kind, Meta, Node};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.m10",
        "M10 / M20 radiosondes",
        "Meteomodem M10 and M20 weather balloons: serial, position, height, climb, speed, battery",
        "[[400000000, 406000000]]",
        r#"["m10", "m20", "meteomodem", "radiosonde", "sonde"]"#
    ),
    make: |_| Box::new(M10::default()),
};

const RAW_HEADER: &str = "10011001100110010100110010011001";
const BAUDS: [f64; 2] = [9615.0, 9600.0];
const BW: f64 = 24e3;
const FRAME_LEN: usize = 101;
const AUX_LEN: usize = 64;
const LEN: usize = 32 + (FRAME_LEN + AUX_LEN) * 16;

#[derive(Default)]
pub struct M10 {
    rate: f64,
    fm: Option<FmFront>,
    fr: Vec<Framer>,
    f: Vec<f32>,
    frames: Vec<Vec<f32>>,
    last: Vec<u8>,
    out: Vec<(String, Value)>,
}

impl Node for M10 {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.fm.is_none() {
            if meta.rate < BW {
                return;
            }
            self.rate = meta.rate;
            let fm = FmFront::new(meta.rate, (8.0 * BAUDS[0]).max(BW * 1.25), BW);
            self.fr = BAUDS.iter().map(|b| Framer::new(fm.rate / b, RAW_HEADER, LEN, 0.76)).collect();
            self.fm = Some(fm);
        }
        let Some(fm) = self.fm.as_mut() else { return };
        self.f.clear();
        fm.run(x, &mut self.f);
        for fr in self.fr.iter_mut() {
            fr.push(&self.f, &mut self.frames);
        }
        for s in std::mem::take(&mut self.frames) {
            let b = bytes(&s[32..]);
            if let Some(fix) = frame(&b) {
                // both framers can catch a frame: the same frame once
                let n = (b[0] as usize + 1).min(b.len());
                if b[..n] != self.last[..] {
                    records(&fix, &mut self.out);
                    self.last = b[..n].to_vec();
                }
            }
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

/// Soft symbols after the header → frame bytes: Manchester (01 → 1), then a 1 where two bits repeat (rs1729's
/// `0x31 ^ (bit0 ^ bit)`, whose first bit always comes out 0), big-endian bytes.
fn bytes(s: &[f32]) -> Vec<u8> {
    let b: Vec<u8> = manchester(s).iter().map(|v| (*v >= 0.0) as u8).collect();
    let d: Vec<u8> = (0..b.len()).map(|k| if k == 0 { 0 } else { 1 ^ b[k] ^ b[k - 1] }).collect();
    d.chunks_exact(8).map(|c| c.iter().fold(0, |v, &x| v << 1 | x)).collect()
}

fn update_check(c: u16, b: u8) -> u16 {
    let c = c as u32;
    let c1 = c & 0xFF;
    let mut b = (b >> 1 | (b & 1) << 7) as u32;
    b ^= (b >> 2) & 0xFF;
    let t6 = (c & 1) ^ ((c >> 2) & 1) ^ ((c >> 4) & 1);
    let t7 = ((c >> 1) & 1) ^ ((c >> 3) & 1) ^ ((c >> 5) & 1);
    let t = (c & 0x3F) | t6 << 6 | t7 << 7;
    let mut s = (c >> 7) & 0xFF;
    s ^= (s >> 2) & 0xFF;
    ((c1 << 8) | (b ^ t ^ s)) as u16
}

fn check(msg: &[u8]) -> u16 {
    msg.iter().fold(0, |c, &b| update_check(c, b))
}

fn be(b: &[u8]) -> u32 {
    b.iter().fold(0, |v, &x| v << 8 | x as u32)
}

fn i16be(b: &[u8]) -> f64 {
    i16::from_be_bytes([b[0], b[1]]) as f64
}

/// One frame → its fix, if its checksum holds and its GPS time is sane (rs1729's print_frame and print_pos, with
/// auto_rx's JSON condition).
fn frame(b: &[u8]) -> Option<Fix> {
    let typ = b[1];
    let m20 = typ == 0x20;
    let std = if m20 { 0x45 } else { 0x64 };
    let flen = (b[0] as usize).min(std + AUX_LEN);
    if flen < 0x24 || flen + 1 > b.len() {
        return None;
    }
    let pc = flen - 1;
    if be(&b[pc..pc + 2]) as u16 != check(&b[..pc]) || typ == 0x49 {
        return None;
    }
    let mut f = Fix::default();
    if typ == 0xAF {
        // M10+ with a Gtop receiver: UTC date and time, position in 1e-6°
        let (t, d) = (be(&b[0x15..0x18]) as i64, be(&b[0x18..0x1B]) as i64);
        f.at = Some(utc_ms(2000 + d % 100, (d % 10000) / 100, d / 10000, t / 10000, (t % 10000) / 100, (t % 100) as f64));
        f.lat = Some(be(&b[0x04..0x08]) as i32 as f64 / 1e6);
        f.lon = Some(be(&b[0x08..0x0C]) as i32 as f64 / 1e6);
        f.alt = Some(((be(&b[0x0C..0x0F]) << 8) as i32 >> 8) as f64 / 1e2);
        (f.speed, f.heading, f.climb) = vel(i16be(&b[0x0F..]) / 1e2, i16be(&b[0x11..]) / 1e2, i16be(&b[0x13..]) / 1e2);
        f.frame = Some(b[0x62] as f64);
    } else {
        let (tow_ms, week) = if m20 { (be(&b[0x0F..0x12]) as f64 * 1000.0, be(&b[0x1A..0x1C])) } else { (be(&b[0x0A..0x0E]) as f64, be(&b[0x20..0x22])) };
        if tow_ms / 1000.0 >= 7.0 * 86400.0 || week > 4000 {
            return None;
        }
        let week = if week < 1304 { week + 1024 } else { week } as i64;
        let gps = week as f64 * 604800.0 + tow_ms / 1000.0;
        f.frame = Some((gps + 0.5).floor());
        if m20 {
            f.at = Some(gps_ms(week, tow_ms / 1000.0));
            f.lat = Some(be(&b[0x1C..0x20]) as i32 as f64 / 1e6);
            f.lon = Some(be(&b[0x20..0x24]) as i32 as f64 / 1e6);
            f.alt = Some(be(&b[0x08..0x0B]) as f64 / 100.0);
            (f.speed, f.heading, f.climb) = vel(i16be(&b[0x0B..]) / 100.0, i16be(&b[0x0D..]) / 100.0, i16be(&b[0x18..]) / 100.0);
        } else {
            // the M10 states GPS − UTC; the JSON's UTC time subtracts it
            let utc_ofs = if typ == 0x9F { b[0x1F] as f64 } else { 0.0 };
            f.at = Some(utc_ms(1980, 1, 6, 0, 0, 0.0) + (gps - utc_ofs) * 1000.0);
            let deg = (1u64 << 30) as f64 / 90.0;
            f.lat = Some(be(&b[0x0E..0x12]) as i32 as f64 / deg);
            f.lon = Some(be(&b[0x12..0x16]) as i32 as f64 / deg);
            f.alt = Some(be(&b[0x16..0x1A]) as i32 as f64 / 1000.0);
            (f.speed, f.heading, f.climb) = vel(i16be(&b[0x04..]) / 200.0, i16be(&b[0x06..]) / 200.0, i16be(&b[0x08..]) / 200.0);
            if typ == 0x9F {
                f.sats = Some(b[0x1E] as f64);
            }
        }
    }
    if m20 {
        let sn = (b[0x14] as u32) << 16 | (b[0x13] as u32) << 8 | b[0x12] as u32;
        let ym = sn & 0x7F;
        f.id = if sn == 0 {
            let diff = (f.frame.unwrap_or(0.0) as u32).wrapping_sub(b[0x15] as u32) as u8;
            format!("M20-000-0-00000-{diff:03}")
        } else {
            format!("M20-{}{:02}-{}-{}{:04}", ym / 12, ym % 12 + 1, ((sn >> 7) & 7) + 1, (sn >> 23) & 1, (sn >> 10) & 0x1FFF)
        };
        f.batt = Some(b[0x26] as f64 * 3.3 / 255.0);
    } else {
        let r = &b[0x5D..0x62];
        let w = r[3] as u32 | (r[4] as u32) << 8;
        f.id = format!("M10-{:X}{:02}-{:X}-{}{:04}", r[2] >> 4, r[2] & 0xF, r[0] & 0xF, (w >> 13) & 7, w & 0x1FFF);
        f.batt = Some(2.709 * (b[0x46] as u32 * 256 + b[0x45] as u32) as f64 * 2.5 / 1023.0);
    }
    Some(f)
}

/// East, north, up → speed, heading (° from north), climb.
fn vel(e: f64, n: f64, u: f64) -> (Option<f64>, Option<f64>, Option<f64>) {
    (Some(e.hypot(n)), Some(e.atan2(n).to_degrees().rem_euclid(360.0)), Some(u))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::{chips, fsk_iq};

    /// The transmitter side of bytes(): frame bytes → differential bits → Manchester chips after the header.
    fn modulate(frames: &[Vec<u8>], gap: usize) -> Vec<u8> {
        let mut c = chips(&"10".repeat(60));
        for fb in frames {
            c.extend(chips(RAW_HEADER));
            let mut prev = 0u8;
            for (k, bit) in fb.iter().flat_map(|y| (0..8).rev().map(move |i| (y >> i) & 1)).enumerate() {
                let b = if k == 0 { 0 } else { prev ^ bit ^ 1 };
                c.extend(if b == 1 { [0, 1] } else { [1, 0] });
                prev = b;
            }
            c.extend(chips(&"10".repeat(gap)));
        }
        c
    }

    fn put(b: &mut [u8], at: usize, v: i64, n: usize) {
        for i in 0..n {
            b[at + i] = (v >> (8 * (n - 1 - i))) as u8;
        }
    }

    fn m10_frame() -> Vec<u8> {
        let mut b = vec![0u8; FRAME_LEN];
        (b[0], b[1], b[2]) = (0x64, 0x9F, 0x20);
        put(&mut b, 0x04, 1000, 2); // vE 5 m/s
        put(&mut b, 0x06, 0, 2);
        put(&mut b, 0x08, -1000, 2); // vU −5 m/s
        put(&mut b, 0x0A, 3 * 86400_000 + 12 * 3600_000 + 34 * 60_000 + 56_000, 4); // Wed 12:34:56
        put(&mut b, 0x0E, (48.5 * (1u64 << 30) as f64 / 90.0) as i64, 4);
        put(&mut b, 0x12, (2.25 * (1u64 << 30) as f64 / 90.0) as i64, 4);
        put(&mut b, 0x16, 15_432_100, 4);
        (b[0x1E], b[0x1F]) = (11, 18);
        put(&mut b, 0x20, 2330, 2);
        (b[0x45], b[0x46]) = (0x00, 0x02); // 512 → 3.39 V
        b[0x5D..0x62].copy_from_slice(&[0x02, 0x00, 0x91, 0x39, 0x30]);
        let cs = check(&b[..0x63]);
        put(&mut b, 0x63, cs as i64, 2);
        b
    }

    fn m20_frame() -> Vec<u8> {
        let mut b = vec![0u8; 0x46];
        (b[0], b[1]) = (0x45, 0x20);
        put(&mut b, 0x08, 2_345_678, 3);
        put(&mut b, 0x0B, -300, 2);
        put(&mut b, 0x0D, -400, 2);
        put(&mut b, 0x0F, 86400 + 3600, 3); // Mon 01:00:00
        (b[0x12], b[0x13], b[0x14]) = (0xAB, 0x0C, 0x80); // y 3, m 8, k 2, bit 1, n 3 → "308-2-10003"
        put(&mut b, 0x18, 250, 2);
        put(&mut b, 0x1A, 2330, 2);
        put(&mut b, 0x1C, -33_456_789, 4);
        put(&mut b, 0x20, 151_234_567, 4);
        b[0x26] = 200;
        let cs = check(&b[..0x44]);
        put(&mut b, 0x44, cs as i64, 2);
        b
    }

    fn run(c: &[u8], baud: f64) -> Vec<(String, Value)> {
        let iq = fsk_iq(c, baud, 96000.0, 4000.0, 1200.0, 0.3);
        let mut n = M10::default();
        let mut recs = vec![];
        for b in iq.chunks(4800) {
            n.push("in", b, Meta { rate: 96000.0, center: 404e6 });
            recs.extend(n.take());
        }
        recs
    }

    #[test]
    fn m10_radio_to_records() {
        let f = m10_frame();
        let frames: Vec<Vec<u8>> = (0..3).map(|k| {
            let mut g = f.clone();
            g[0x62] = k;
            let cs = check(&g[..0x63]);
            put(&mut g, 0x63, cs as i64, 2);
            g
        }).collect();
        let recs = run(&modulate(&frames, 1000), 9615.0);
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 3, "{recs:?}");
        let p = pos[0];
        assert_eq!(p["id"], "M10-901-2-14153");
        assert!((p["lat"].as_f64().unwrap() - 48.5).abs() < 1e-6 && (p["lon"].as_f64().unwrap() - 2.25).abs() < 1e-6);
        assert_eq!(p["alt_m"], 15432.1);
        assert_eq!(p["track"], 90.0);
        assert_eq!(p["at"], utc_ms(1980, 1, 6, 0, 0, 0.0) + (2330.0 * 604800.0 + 3.0 * 86400.0 + 45296.0 - 18.0) * 1000.0);
        let t = &recs.iter().find(|r| r.0 == "tlm").unwrap().1["values"];
        assert_eq!(t["climb"]["value"], -5.0);
        assert_eq!(t["sats"]["value"], 11.0);
        assert!((t["batt"]["value"].as_f64().unwrap() - 3.39).abs() < 0.01);
    }

    #[test]
    fn m20_radio_to_records() {
        let recs = run(&modulate(&[m20_frame(), m20_frame()], 1000), 9600.0);
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 1, "a repeated frame comes once: {recs:?}");
        let p = pos[0];
        assert_eq!(p["id"], "M20-308-2-10003");
        assert_eq!(p["lat"], -33.456789);
        assert_eq!(p["lon"], 151.234567);
        assert_eq!(p["alt_m"], 23456.78);
        assert_eq!(p["speed"], 5.0);
        assert_eq!(p["at"], gps_ms(2330, 90000.0));
    }

    #[test]
    fn a_broken_checksum_gives_nothing() {
        let mut f = m10_frame();
        f[0x30] ^= 4;
        assert!(frame(&f).is_none());
        assert!(frame(&m10_frame()).is_some());
    }
}
