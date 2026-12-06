//! dec.meisei: Meisei iMS-100 and RS-11G radiosondes.
//!
//! Ported from rs1729's RS, demod/mod/meisei100mod.c and the BCH part of demod/mod/bch_ecc_mod.c
//! (https://github.com/rs1729/RS, author zilog80), licensed under the GNU General Public License v3.0; the same files
//! ship in radiosonde_auto_rx (Project Horus, GPL-3.0). Ported: the frame (2400 baud biphase-S, header 0x049DCE, two
//! subframes of six BCH(63,51)-shortened-to-(46,34) blocks, each 16+1+16+1 bits with odd parity), the BCH correction of
//! up to two bit errors per block (done here by syndrome table, the same bounded-distance decoding as rs1729's
//! rs_decode_bch_gf2t2), iMS-100 and RS-11G told apart by their 0x30xx word, the serial number and frequency from the
//! configuration floats, GPS position, velocity, date and time, and the iMS-100 GPS checksum. Not ported: the PTU
//! (temperature and humidity) calibration.
use super::sonde::{records, utc_ms, Fix, Frames, Sonde};
use crate::{sonde_manifest, Kind};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.meisei",
        "Meisei radiosondes",
        "Meisei iMS-100 and RS-11G weather balloons: serial, position, height, climb, speed",
        "[[400000000, 406000000]]",
        r#"["meisei", "ims-100", "rs-11g", "radiosonde", "japan"]"#
    ),
    make: |_| Box::new(Sonde::new(Meisei::default())),
};

// 0x049DCE as biphase-S symbols
const RAW_HEADER: &str = "101010101011010100101011001101001100101011001101";
const HEADER_BITS: u32 = 0x049DCE;
const HEADLEN: usize = 24;
const SUB: usize = 300; // bits per subframe
const G: u64 = 0x1539; // x^12+x^10+x^8+x^5+x^4+x^3+1
// ims100 reference year (rs1729's default --year): the one-digit year maps to 2020–2029
const REF_YR: i64 = 2024;

/// The remainder of a codeword (bit i = coefficient of x^i) mod g(x): its syndrome.
fn rem(mut c: u64) -> u16 {
    for d in (12..46).rev() {
        if c >> d & 1 == 1 {
            c ^= G << (d - 12);
        }
    }
    c as u16
}

/// Syndrome → the 0, 1 or 2 bit error pattern that gives it (a (46,34) BCH code with t = 2: they are all distinct).
fn table() -> Vec<Option<u64>> {
    let mut t = vec![None; 4096];
    t[0] = Some(0);
    for i in 0..46 {
        t[rem(1 << i) as usize] = Some(1u64 << i);
        for j in i + 1..46 {
            t[rem(1 << i | 1 << j) as usize] = Some(1u64 << i | 1 << j);
        }
    }
    t
}

fn val(b: &[u8]) -> u32 {
    b.iter().fold(0, |v, &x| v << 1 | x as u32)
}

/// Word j (0–11) of a subframe: 16 bits, two per block, after the 24-bit header.
fn w(sf: &[u8], j: usize) -> u32 {
    val(&sf[HEADLEN + 46 * (j / 2) + 17 * (j % 2)..][..16])
}

/// rs1729's f32e2: the RS-11G's float with a two-bit-wider exponent.
fn f32e2(num: u32) -> f32 {
    let v = (num & 0x800000) << 8 | (num >> 1) & 0x7F800000 | num & 0x7FFFFF;
    f32::from_bits(v) / 4.0
}

fn est_year(y: i64) -> i64 {
    let roll = REF_YR - 2004;
    let off = (roll / 10) * 10;
    let mut y = y % 10 + off;
    if y < roll {
        y += 10;
    }
    2000 + y
}

pub struct Meisei {
    tab: Vec<Option<u64>>,
    ims: bool,
    sn: Option<f32>,
    counter: u32,
    // iMS-100
    frm0: Option<u32>,
    vv: Option<f64>,
    // RS-11G
    frnr: u32,
    date: (i64, i64, i64),
    time: (i64, i64, f64),
    lat: f64,
    lon: f64,
    alt: f64,
    vh: f64,
    vd: f64,
    vu: f64,
}

impl Default for Meisei {
    fn default() -> Self {
        Meisei { tab: table(), ims: true, sn: None, counter: 0, frm0: None, vv: None, frnr: 0, date: (0, 0, 0), time: (0, 0, 0.0), lat: 0.0, lon: 0.0, alt: 0.0, vh: 0.0, vd: 0.0, vu: 0.0 }
    }
}

impl Meisei {
    /// BCH and parity of a subframe's six blocks, in place; per block: errors corrected (0–2) or None.
    fn ecc(&self, sf: &mut [u8]) -> [Option<u32>; 6] {
        let mut out = [None; 6];
        for (b, o) in out.iter_mut().enumerate() {
            let blk = &mut sf[HEADLEN + 46 * b..][..46];
            let cw = blk.iter().enumerate().fold(0u64, |c, (j, &x)| c | (x as u64) << (45 - j));
            let Some(e) = self.tab[rem(cw) as usize] else { continue };
            let cw = cw ^ e;
            let bit = |i: usize| (cw >> i & 1) as u8;
            let par = |a: usize| 1 ^ (a..a + 16).fold(0, |p, i| p ^ bit(i));
            if bit(12) != par(13) || bit(29) != par(30) {
                continue;
            }
            for (j, x) in blk.iter_mut().enumerate() {
                *x = bit(45 - j);
            }
            *o = Some(e.count_ones());
        }
        out
    }

    fn id(&self, pre: &str) -> Option<String> {
        self.sn.filter(|s| *s > 0.0 && *s < 1e9).map(|s| format!("{pre}-{s:.0}"))
    }

    fn emit(&self, id: String, vv: Option<f64>, out: &mut Vec<(String, Value)>) {
        let ((y, mo, d), (h, mi, s)) = (self.date, self.time);
        let fix = Fix {
            id,
            at: (1..=12).contains(&mo).then(|| utc_ms(y, mo, d, h, mi, s)),
            frame: Some(self.frnr as f64),
            lat: Some(self.lat),
            lon: Some(self.lon),
            alt: Some(self.alt),
            speed: Some(self.vh),
            heading: Some(self.vd),
            climb: vv,
            ..Default::default()
        };
        records(&fix, out);
    }

    /// `err0`: blocks of subframe 0 that failed; `err_frm`: of both (rs1729 counts them across the frame).
    #[allow(clippy::too_many_arguments)]
    fn ims100(&mut self, sf0: &[u8], sf1: &[u8], e0: &[Option<u32>; 6], err0: usize, err_frm: usize, gps_err: bool, out: &mut Vec<(String, Value)>) {
        let c = self.counter;
        if err0 == 0 && e0[0].is_some_and(|e| e < 2) && e0[1].is_some_and(|e| e < 2) && c % 16 == 0 {
            self.sn = Some(f32::from_bits(w(sf0, 3) << 16 | w(sf0, 2)));
        }
        if c % 2 == 0 {
            self.frnr = c;
            self.time = (val(&sf0[HEADLEN + 5 * 46 + 17..][..8]) as i64, val(&sf0[HEADLEN + 5 * 46 + 25..][..8]) as i64, w(sf0, 10) as f64 / 1000.0);
            let dat2 = w(sf1, 0) as i64;
            self.date = (est_year(dat2 % 10), (dat2 / 10) % 100, dat2 / 1000);
            let nmea = |v: u32| {
                let x = v as i32 as f64 / 1e6;
                x.trunc() + x.fract() * 100.0 / 60.0
            };
            self.lat = nmea(w(sf1, 1) << 16 | w(sf1, 2));
            self.lon = nmea(w(sf1, 3) << 16 | w(sf1, 4));
            self.alt = (w(sf1, 5) << 8 | val(&sf1[HEADLEN + 46 * 3..][..8])) as f64 / 1e2;
            self.vd = w(sf1, 9) as f64 / 1e2;
            self.vh = w(sf1, 10) as f64 / 1.94384e2;
            self.frm0 = (err_frm == 0 && !gps_err).then_some(c);
        } else {
            let vu = w(sf1, 1) as u16 as i16;
            let ok1 = err_frm == 0 && !gps_err;
            self.vv = (ok1 && vu != 0).then_some(vu as f64 / 1.94384e1);
            if let (Some(c0), Some(id)) = (self.frm0.take(), self.id("IMS100")) {
                self.emit(id, self.vv.filter(|_| c0 + 1 == c), out);
            }
        }
    }

    fn rs11g(&mut self, sf: usize, bits: &[u8], err_blks: usize, out: &mut Vec<(String, Value)>) {
        let c = self.counter;
        if sf == 0 {
            if err_blks == 0 && c % 16 == 0 {
                let sw = |x: u32| (x & 0xFF00) >> 8 | (x & 0xFF) << 8;
                self.sn = Some(f32e2(sw(w(bits, 3)) << 16 | sw(w(bits, 2))));
            }
            if c % 2 == 1 && err_blks == 0 {
                let b = &bits[HEADLEN + 5 * 46..];
                let ms = val(&b[8..16]) << 8 | val(&b[..8]);
                self.time = (val(&b[17..25]) as i64, val(&b[25..33]) as i64, ms as f64 / 1000.0);
                if c.wrapping_sub(self.frnr) == 1 {
                    if let Some(id) = self.id("RS11G") {
                        self.emit(id, Some(self.vu), out);
                    }
                }
            }
        } else if c % 2 == 0 && err_blks == 0 {
            let b = &bits[HEADLEN + 5 * 46..];
            self.frnr = c;
            self.date = (val(&b[8..16]) as i64 + 0x700, val(&b[17..25]) as i64, val(&b[25..33]) as i64);
            self.lat = (w(bits, 1) << 16 | w(bits, 2)) as i32 as f64 / 1e7;
            self.lon = (w(bits, 3) << 16 | w(bits, 4)) as i32 as f64 / 1e7;
            self.alt = (w(bits, 5) << 16 | w(bits, 6)) as i32 as f64 / 1e2;
            self.vh = w(bits, 7) as f64 / 1e2;
            self.vd = w(bits, 8) as f64 / 1e2;
            self.vu = w(bits, 9) as u16 as i16 as f64 / 1e2;
        }
    }
}

impl Frames for Meisei {
    const BAUD: f64 = 2400.0;
    const HEADER: &'static str = RAW_HEADER;
    const LEN: usize = 2 * 2 * SUB;
    const BW: f64 = 16e3;

    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>) {
        let raw: Vec<bool> = soft.iter().map(|s| *s > 0.0).collect();
        let mut bits: Vec<u8> = (0..HEADLEN).rev().map(|i| (HEADER_BITS >> i & 1) as u8).collect();
        bits.extend(raw[2 * HEADLEN..].chunks_exact(2).map(|p| (p[0] == p[1]) as u8));
        let (sf0, sf1) = bits.split_at_mut(SUB);
        let e0 = self.ecc(sf0);
        let e1 = self.ecc(sf1);
        let fails = |e: &[Option<u32>]| e.iter().filter(|x| x.is_none()).count();
        let blks = |e: &[Option<u32>]| e.iter().filter(|x| *x != &Some(0)).count();
        let ims = w(sf0, 7) & 0xFF >= 0xC0;
        if fails(&e0) == 0 && ims != self.ims {
            *self = Meisei { tab: std::mem::take(&mut self.tab), ims, ..Default::default() };
        }
        self.counter = w(sf0, 0);
        if self.ims {
            let sum = (w(sf0, 10) + w(sf0, 11) + (0..11).map(|j| w(sf1, j)).sum::<u32>()) & 0xFFFF;
            self.ims100(sf0, sf1, &e0, fails(&e0), fails(&e0) + fails(&e1), sum != w(sf1, 11), out);
        } else {
            self.rs11g(0, sf0, blks(&e0), out);
            self.rs11g(1, sf1, blks(&e0) + blks(&e1), out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::{chips, fsk_iq};
    use crate::{Meta, Node};

    fn bits(v: u64, n: usize) -> Vec<u8> {
        (0..n).rev().map(|i| ((v >> i) & 1) as u8).collect()
    }

    /// The transmitter side of ecc(): 12 words → six blocks (16 + odd parity + 16 + odd parity + 12 BCH bits).
    fn subframe(hdr: u32, words: &[u32; 12]) -> Vec<u8> {
        let mut out = bits(hdr as u64, HEADLEN);
        for b in 0..6 {
            let mut m = vec![];
            for k in 0..2 {
                let wb = bits(words[2 * b + k] as u64, 16);
                let ones = wb.iter().filter(|x| **x == 1).count();
                m.extend(wb);
                m.push((ones % 2 == 0) as u8);
            }
            let cw = m.iter().enumerate().fold(0u64, |c, (j, &x)| c | (x as u64) << (45 - j));
            let cw = cw | rem(cw) as u64;
            out.extend((0..46).map(|j| (cw >> (45 - j) & 1) as u8));
        }
        out
    }

    /// Biphase-S: a transition at every bit start, another mid-bit for a 0.
    fn biphase(b: &[u8], mut l: u8) -> Vec<u8> {
        let mut c = vec![];
        for &x in b {
            l ^= 1;
            c.push(l);
            if x == 0 {
                l ^= 1;
            }
            c.push(l);
        }
        c
    }

    fn frame(sf0: [u32; 12], sf1: [u32; 12]) -> Vec<u8> {
        let b = [subframe(HEADER_BITS, &sf0), subframe(0xFB6230, &sf1)].concat();
        [chips(RAW_HEADER), biphase(&b[HEADLEN..], 1)].concat()
    }

    /// An iMS-100, serial 12345678, over Tokyo, 2026-06-15 11:42:12.345, frames 32–35.
    fn ims100() -> Vec<u8> {
        let sn = 12345678f32.to_bits();
        let (lat, lon) = (35_401_234u32, 139_452_100u32); // NMEA DDMM.mmmm ×1e4
        let alt = 1_234_567u32; // cm
        let mut c = chips(&"10".repeat(60));
        for cnt in 32..36u32 {
            let mut s0 = [0u32; 12];
            s0[0] = cnt;
            s0[7] = if cnt % 2 == 0 { 0x30C1 } else { 0x31C1 };
            let mut s1 = [0u32; 12];
            if cnt % 2 == 0 {
                (s0[2], s0[3]) = (sn & 0xFFFF, sn >> 16);
                s0[10] = 12_345;
                s0[11] = 11 << 8 | 42;
                s1[0] = 15 * 1000 + 6 * 10 + 6;
                (s1[1], s1[2], s1[3], s1[4]) = (lat >> 16, lat & 0xFFFF, lon >> 16, lon & 0xFFFF);
                (s1[5], s1[6]) = (alt >> 8, (alt & 0xFF) << 8);
                s1[9] = 27_050;
                s1[10] = (12.0f64 * 1.94384e2).round() as u32;
            } else {
                s1[1] = (-5i16 * 19) as u16 as u32;
            }
            s1[11] = (s0[10] + s0[11] + s1[..11].iter().sum::<u32>()) & 0xFFFF;
            c.extend(frame(s0, s1));
        }
        c.extend(chips(&"10".repeat(60)));
        c
    }

    #[test]
    fn bch_corrects_two_and_refuses_three() {
        let m = Meisei::default();
        let mut sf = subframe(HEADER_BITS, &[0xBEEF, 0x1234, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16]);
        let good = sf.clone();
        for i in [HEADLEN + 3, HEADLEN + 40, HEADLEN + 46 + 5] {
            sf[i] ^= 1;
        }
        let e = m.ecc(&mut sf);
        assert_eq!(e, [Some(2), Some(1), Some(0), Some(0), Some(0), Some(0)]);
        assert_eq!(sf, good);
        for i in [HEADLEN + 1, HEADLEN + 2, HEADLEN + 30] {
            sf[i] ^= 1;
        }
        assert_eq!(m.ecc(&mut sf)[0], None);
    }

    #[test]
    fn radio_to_records() {
        let iq = fsk_iq(&ims100(), 2400.0, 96000.0, 2800.0, 900.0, 0.3);
        let mut node = Sonde::new(Meisei::default());
        let mut recs = vec![];
        for b in iq.chunks(9600) {
            node.push("in", b, Meta { rate: 96000.0, center: 403e6 });
            recs.extend(node.take());
        }
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 2, "{recs:?}");
        let p = pos[1];
        assert_eq!(p["id"], "IMS100-12345678");
        assert!((p["lat"].as_f64().unwrap() - (35.0 + 40.1234 / 60.0)).abs() < 1e-9);
        assert!((p["lon"].as_f64().unwrap() - (139.0 + 45.21 / 60.0)).abs() < 1e-9);
        assert_eq!(p["alt_m"], 12345.67);
        assert_eq!(p["track"], 270.5);
        assert!((p["speed"].as_f64().unwrap() - 12.0).abs() < 5e-3);
        assert_eq!(p["at"], utc_ms(2026, 6, 15, 11, 42, 12.345));
        let t = recs.iter().rev().find(|r| r.0 == "tlm").unwrap();
        assert!((t.1["values"]["climb"]["value"].as_f64().unwrap() + 95.0 / 19.4384).abs() < 1e-9);
        assert_eq!(t.1["values"]["frame"]["value"], 34.0);
    }

    #[test]
    fn rs11g_frames() {
        let v = (23456.0f32 * 4.0).to_bits();
        let num = (v >> 23 & 0xFF) << 24 | (v >> 31) << 23 | v & 0x7FFFFF;
        let sw = |x: u32| (x & 0xFF00) >> 8 | (x & 0xFF) << 8;
        let (lat, lon, alt) = (-345_678_901i32 as u32, 1_234_567_890u32, 1_500_000u32);
        let mut c = chips(&"10".repeat(60));
        for cnt in [48u32, 49] {
            let (mut s0, mut s1) = ([0u32; 12], [0u32; 12]);
            s0[0] = cnt;
            s0[7] = 0x30A2;
            if cnt == 48 {
                (s0[2], s0[3]) = (sw(num & 0xFFFF), sw(num >> 16));
                (s1[1], s1[2], s1[3], s1[4], s1[5], s1[6]) = (lat >> 16, lat & 0xFFFF, lon >> 16, lon & 0xFFFF, alt >> 16, alt & 0xFFFF);
                (s1[7], s1[8], s1[9]) = (1234, 9000, (-250i16) as u16 as u32);
                (s1[10], s1[11]) = (2026 - 0x700, 6 << 8 | 15);
            } else {
                let ms = 7_250u32;
                (s0[10], s0[11]) = ((ms & 0xFF) << 8 | ms >> 8, 23 << 8 | 59);
            }
            c.extend(frame(s0, s1));
        }
        c.extend(chips(&"10".repeat(60)));
        let iq = fsk_iq(&c, 2400.0, 48000.0, 2800.0, 0.0, 0.2);
        let mut node = Sonde::new(Meisei::default());
        node.push("in", &iq, Meta { rate: 48000.0, center: 403e6 });
        let recs = node.take();
        let p = &recs.iter().find(|r| r.0 == "pos").expect("a position").1;
        assert_eq!(p["id"], "RS11G-23456");
        assert_eq!(p["lat"], -34.5678901);
        assert_eq!(p["lon"], 123.456789);
        assert_eq!(p["alt_m"], 15000.0);
        assert_eq!(p["speed"], 12.34);
        assert_eq!(p["track"], 90.0);
        assert_eq!(p["at"], utc_ms(2026, 6, 15, 23, 59, 7.25));
    }
}
