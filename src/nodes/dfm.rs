//! dec.dfm: Graw DFM-06, DFM-09 and DFM-17 radiosondes.
//!
//! Ported from rs1729's RS, demod/mod/dfm09mod.c (https://github.com/rs1729/RS, author zilog80), licensed under the
//! GNU General Public License v3.0; the same file ships in radiosonde_auto_rx (Project Horus, GPL-3.0). Ported: the
//! frame (2500 baud Manchester, header 0x45CF), the interleaved Hamming(8,4) blocks with rs1729's soft decision for two
//! bit errors, the GPS packets (position modes 2, 3 and 4), the date, the serial number from the configuration channels
//! (DFM-06 and DFM-09/17 styles) and the battery voltage. Not ported: the PTU sensor calibration (temperature) and xdata.
use super::sonde::{records, utc_ms, Fix, Frames, Sonde};
use crate::{sonde_manifest, Kind};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.dfm",
        "DFM radiosondes",
        "Graw DFM-06, DFM-09 and DFM-17 weather balloons: serial, position, height, climb, speed",
        "[[400000000, 406000000]]",
        r#"["dfm", "dfm-09", "dfm-17", "graw", "radiosonde", "sonde"]"#
    ),
    make: |_| Box::new(Sonde::new(Dfm::default())),
};

// Manchester 01 → 1, 10 → 0: "0100010111001111" (0x45CF)
const RAW_HEADER: &str = "10011010100110010101101001010101";
const BITS: usize = 280;
const CONF: usize = 16;
const DAT1: usize = 16 + 56;
const DAT2: usize = 16 + 160;

const G: [[u8; 4]; 8] = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1], [0, 1, 1, 1], [1, 0, 1, 1], [1, 1, 0, 1], [1, 1, 1, 0]];
const H: [[u8; 8]; 4] = [[0, 1, 1, 1, 1, 0, 0, 0], [1, 0, 1, 1, 0, 1, 0, 0], [1, 1, 0, 1, 0, 0, 1, 0], [1, 1, 1, 0, 0, 0, 0, 1]];
const HE: [u8; 8] = [0x7, 0xB, 0xD, 0xE, 0x8, 0x4, 0x2, 0x1];

fn gencode(nib: u8) -> [u8; 8] {
    let m = [(nib >> 3) & 1, (nib >> 2) & 1, (nib >> 1) & 1, nib & 1];
    let mut c = [0; 8];
    for i in 0..8 {
        for j in 0..4 {
            c[i] ^= G[i][j] & m[j];
        }
    }
    c
}

fn val(b: &[u8]) -> u32 {
    b.iter().fold(0, |v, &x| v << 1 | x as u32)
}

/// One codeword (hard bits, soft values): 0 clean, k>0 bit k-1 corrected, -1 more errors (then the dist-2 codeword
/// that best matches the soft values, as rs1729's ecc 2).
fn check(hb: &mut [u8], sb: &[f32]) -> i32 {
    let mut syn = 0u8;
    for row in H {
        syn = syn << 1 | (0..8).fold(0, |s, j| s ^ (row[j] & hb[j]));
    }
    if syn == 0 {
        return 0;
    }
    if let Some(j) = HE.iter().position(|&h| h == syn) {
        hb[j] ^= 1;
        return j as i32 + 1;
    }
    let mut best: Option<([u8; 8], f32)> = None;
    for n in 0..16 {
        let c = gencode(n);
        if (0..8).filter(|&i| c[i] != hb[i]).count() == 2 {
            let s: f32 = (0..8).map(|i| (2.0 * c[i] as f32 - 1.0) * sb[i]).sum();
            if best.is_none_or(|b| s >= b.1) {
                best = Some((c, s));
            }
        }
    }
    if let Some((c, _)) = best {
        hb.copy_from_slice(&c);
    }
    -1
}

/// A block of `l` interleaved codewords → its 4·l data bits and its error code (rs1729's hamming(): a bit per corrected
/// codeword, negative if one had more errors).
fn block(hb: &[u8], sb: &[f32], l: usize) -> (Vec<u8>, i32) {
    let (mut h, mut s) = (vec![0u8; 8 * l], vec![0f32; 8 * l]);
    for j in 0..8 {
        for i in 0..l {
            h[8 * i + j] = hb[l * j + i];
            s[8 * i + j] = sb[l * j + i];
        }
    }
    let (mut out, mut ret) = (Vec::with_capacity(4 * l), 0i32);
    for i in 0..l {
        let e = check(&mut h[8 * i..8 * i + 8], &s[8 * i..8 * i + 8]);
        if e > 0 {
            ret |= 1 << i;
        }
        if e < 0 {
            ret |= e;
        }
        out.extend_from_slice(&h[8 * i..8 * i + 4]);
    }
    (out, ret)
}

#[derive(Default)]
struct Snc {
    max_ch: u8,
    nul_ch: u8,
    sn_ch: u8,
    ch_x_bit: u8,
    sn_x: u32,
    ch_x: [u32; 2],
}

#[derive(Default)]
pub struct Dfm {
    frames: f32,
    pck: [(i32, f32); 9],
    cfgchk: [bool; 9],
    snc: Snc,
    sonde_typ: u8,
    sn6: u32,
    sn: Option<String>,
    ptu_out: u8,
    posmode: i32,
    frnr: u32,
    sek: f64,
    date: (i64, i64, i64, i64, i64),
    lat: f64,
    lon: f64,
    alt: f64,
    hv: f64,
    dir: f64,
    vv: f64,
    nsv: u32,
    nprn: u32,
    batt: Option<f64>,
}

impl Dfm {
    fn conf(&mut self, b: &[u8], ec: i32) {
        let id = val(&b[..4]) as u8;
        if id > 4 && val(&b[8..28]) == 0 {
            self.snc.nul_ch = val(&b[..8]) as u8;
        }
        let dfm6 = (self.snc.nul_ch & 0xF0) == 0x50 && (self.snc.nul_ch & 0x0F) != 0;
        if dfm6 {
            self.ptu_out = 6;
        }
        if dfm6 && self.sonde_typ & 0xF > 6 {
            self.sonde_typ = 0;
            self.snc.max_ch = id;
            self.cfgchk = [false; 9];
        }
        if id > 5 && id > self.snc.max_ch && ec == 0 && val(&b[4..8]) == 0xC {
            self.snc.max_ch = id;
        }
        if id > 5 && (id == (self.snc.nul_ch >> 4) + 1 || id == self.snc.max_ch) {
            let sn2 = val(&b[..8]) as u8;
            let ch = sn2 >> 4;
            if self.snc.nul_ch & 0x58 == 0x58 {
                let sn6 = val(&b[4..28]);
                if sn6 == self.sn6 && sn6 != 0 {
                    self.sonde_typ = 0x10 | ch;
                    self.ptu_out = 6;
                    self.sn = Some(format!("{sn6:X}"));
                } else {
                    self.sonde_typ = 0;
                    self.cfgchk = [false; 9];
                }
                self.sn6 = sn6;
            } else if sn2 & 0xF == 0xC || sn2 & 0xF == 0 {
                let v = val(&b[8..28]);
                let hl = (v & 0xF) as usize;
                if hl < 2 {
                    if self.snc.sn_ch != ch {
                        (self.snc.ch_x_bit, self.snc.ch_x) = (0, [0, 0]);
                        self.cfgchk = [false; 9];
                    }
                    self.snc.sn_ch = ch;
                    self.snc.ch_x[hl] = (v >> 4) & 0xFFFF;
                    self.snc.ch_x_bit |= 1 << hl;
                    if self.snc.ch_x_bit == 3 {
                        let sn = self.snc.ch_x[0] << 16 | self.snc.ch_x[1];
                        if sn == self.snc.sn_x || self.snc.sn_x == 0 {
                            self.sonde_typ = 0x10 | ch;
                            self.ptu_out = if (0xA..=0xD).contains(&ch) { ch } else { 0 };
                            if self.sn6 == 0 || ch >= 0xA {
                                self.sn = Some(sn.to_string());
                            }
                        } else {
                            self.sonde_typ = 0;
                            self.cfgchk = [false; 9];
                        }
                        self.snc.sn_x = sn;
                        self.snc.ch_x_bit = 0;
                    }
                }
            }
        }
        if id <= 8 && ec == 0 {
            self.cfgchk[id as usize] = true;
            let need = match self.ptu_out {
                0..=4 => 0,
                5 | 6 => 6,
                7 => 8,
                _ => 9,
            };
            // DFM-09/17 (STM32): battery voltage on channel 5 (7 for the P sensors, which need channels 0–8)
            let ofs = if self.ptu_out >= 0xD { 2 } else { 0 };
            if need > 0 && self.cfgchk[..need].iter().all(|c| *c) && self.ptu_out >= 0xA && id == 5 + ofs {
                self.batt = Some(val(&b[8..24]) as f64 / 1000.0);
            }
        }
    }

    /// A GPS packet; its id (0–8).
    fn dat(&mut self, b: &[u8], ec: i32) -> u32 {
        let id = val(&b[48..52]);
        if id > 8 {
            return id;
        }
        let ecn = if ec > 0 { (ec as u32).count_ones() as i32 } else { ec };
        self.pck[id as usize] = (if ecn > 4 { -2 } else { ecn }, self.frames);
        let (i32v, i16v, u16v) = (|o: usize| val(&b[o..o + 32]) as i32 as f64, |o: usize| val(&b[o..o + 16]) as i16 as f64, |o: usize| val(&b[o..o + 16]) as f64);
        if id == 0 {
            let mode = val(&b[16..24]) as i32;
            self.posmode = if mode > 1 && mode < 5 { mode } else { -1 };
            self.frnr = val(&b[24..32]);
        }
        if self.posmode <= 2 {
            match id {
                1 => {
                    self.nprn = val(&b[..32]).count_ones();
                    self.sek = u16v(32) / 1000.0;
                }
                2 => (self.lat, self.hv) = (i32v(0) / 1e7, i16v(32) / 1e2),
                3 => (self.lon, self.dir) = (i32v(0) / 1e7, u16v(32) / 1e2),
                4 => (self.alt, self.vv) = (i32v(0) / 1e2, i16v(32) / 1e2),
                _ => {}
            }
        } else {
            match id {
                0 => (self.sek, self.hv) = (u16v(0) / 1000.0, i16v(32) / 1e2),
                1 => (self.lat, self.dir) = (i32v(0) / 1e7, u16v(32) / 1e2),
                2 => (self.lon, self.vv) = (i32v(0) / 1e7, i16v(32) / 1e2),
                3 => self.alt = i32v(0) / 1e2,
                _ => {}
            }
        }
        if id == 8 {
            self.date = (val(&b[..12]) as i64, val(&b[12..16]) as i64, val(&b[16..21]) as i64, val(&b[21..26]) as i64, val(&b[26..32]) as i64);
            self.nsv = val(&b[32..40]);
        }
        id
    }

    /// rs1729's print_gpx with auto_rx's JSON condition: packets 0–4 and 8 fresh and clean; and a known serial.
    fn emit(&mut self, out: &mut Vec<(String, Value)>) {
        let t8 = self.pck[8].1;
        let fresh = [0, 1, 2, 3, 4, 8].iter().all(|&i| self.pck[i].0 >= 0 && t8 - self.pck[i].1 < 6.0);
        let (y, mo, d, h, mi) = self.date;
        if fresh && self.sek < 60.0 && (1..=12).contains(&mo) {
            if let Some(sn) = &self.sn {
                let sats = if self.nsv == 0 { self.nprn } else { self.nsv };
                let fix = Fix {
                    id: format!("DFM-{sn}"),
                    at: Some(utc_ms(y, mo, d, h, mi, self.sek)),
                    frame: Some(self.frnr as f64),
                    lat: Some(self.lat),
                    lon: Some(self.lon),
                    alt: Some(self.alt),
                    climb: Some(self.vv),
                    speed: Some(self.hv),
                    heading: Some(self.dir),
                    sats: Some(sats as f64),
                    batt: self.batt,
                    ..Default::default()
                };
                records(&fix, out);
            }
        }
        for p in self.pck.iter_mut() {
            p.0 = -1;
        }
    }
}

impl Frames for Dfm {
    const BAUD: f64 = 2500.0;
    const HEADER: &'static str = RAW_HEADER;
    const LEN: usize = 2 * BITS;
    const BW: f64 = 12e3;
    const THRES: f32 = 0.65;

    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>) {
        self.frames += 1.0;
        let sb = crate::dsp::manchester(soft);
        let hb: Vec<u8> = sb.iter().map(|s| (*s >= 0.0) as u8).collect();
        let (c, e0) = block(&hb[CONF..], &sb[CONF..], 7);
        let (d1, e1) = block(&hb[DAT1..], &sb[DAT1..], 13);
        let (d2, e2) = block(&hb[DAT2..], &sb[DAT2..], 13);
        // rs1729 ecc 2 passes every block on; a block with an uncorrectable codeword is marked (ec < 0) and not used
        if e0 >= 0 {
            self.conf(&c, e0);
        }
        for (d, e) in [(d1, e1), (d2, e2)] {
            if e >= 0 && self.dat(&d, e) == 8 {
                self.emit(out);
            }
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

    /// The transmitter side of block(): nibbles → Hamming codewords → interleaved bits.
    fn enc(nibs: &[u8]) -> Vec<u8> {
        let l = nibs.len();
        let code: Vec<[u8; 8]> = nibs.iter().map(|&n| gencode(n)).collect();
        let mut s = vec![0; 8 * l];
        for j in 0..8 {
            for i in 0..l {
                s[l * j + i] = code[i][j];
            }
        }
        s
    }

    fn nibs(b: &[u8]) -> Vec<u8> {
        b.chunks(4).map(|c| val(c) as u8).collect()
    }

    /// A DFM-09 sending serial 21046085 (0x0141_2345), a fix over Lindenberg, mode 2.
    fn transmitter(n: usize) -> Vec<u8> {
        let mut dat: Vec<Vec<u8>> = vec![];
        for id in 0..9u64 {
            let mut b = match id {
                0 => [bits(0, 16), bits(2, 8), bits(77, 8), bits(0, 16)].concat(),
                1 => [bits(0x0000_F00F, 32), bits(12_345, 16)].concat(),
                2 => [bits(522_100_000, 32), bits(1234, 16)].concat(),
                3 => [bits(141_200_000, 32), bits(27_000, 16)].concat(),
                4 => [bits(1_234_567, 32), bits((-512i16) as u16 as u64, 16)].concat(),
                8 => [bits(2024, 12), bits(6, 4), bits(15, 5), bits(11, 5), bits(42, 6), bits(9, 8), bits(0, 8)].concat(),
                _ => bits(0x1111_1111_1111, 48),
            };
            b.extend(bits(id, 4));
            dat.push(b);
        }
        let conf = |k: usize| -> Vec<u8> {
            let ch = k % 12;
            match ch {
                0..=9 => [bits(ch as u64, 4), bits(0x3_0000 + k as u64, 24)].concat(),
                10 => [bits(0xAC, 8), bits(0x0141 << 4, 20)].concat(),
                _ => [bits(0xAC, 8), bits(0x2345 << 4 | 1, 20)].concat(),
            }
        };
        let mut c = chips(&"10".repeat(40));
        for k in 0..n {
            let fb = [bits(0x45CF, 16), enc(&nibs(&conf(k))), enc(&nibs(&dat[(2 * k) % 9])), enc(&nibs(&dat[(2 * k + 1) % 9]))].concat();
            assert_eq!(fb.len(), BITS);
            for b in fb {
                c.extend(if b == 1 { [0, 1] } else { [1, 0] });
            }
        }
        c
    }

    #[test]
    fn hamming_corrects_one_and_picks_two() {
        let mut c = gencode(0xB);
        let sb: Vec<f32> = c.iter().map(|&b| if b == 1 { 1.0 } else { -1.0 }).collect();
        c[2] ^= 1;
        assert_eq!(check(&mut c, &sb), 3);
        assert_eq!(c, gencode(0xB));
        c[1] ^= 1;
        c[6] ^= 1;
        let mut soft = sb.clone();
        (soft[1], soft[6]) = (soft[1] * 0.1, soft[6] * 0.1);
        assert_eq!(check(&mut c, &soft), -1);
        assert_eq!(c, gencode(0xB));
    }

    #[test]
    fn radio_to_records() {
        let iq = fsk_iq(&transmitter(60), 2500.0, 96000.0, 3000.0, -1500.0, 0.35);
        let mut node = Sonde::new(Dfm::default());
        let mut recs = vec![];
        for b in iq.chunks(9600) {
            node.push("in", b, Meta { rate: 96000.0, center: 403e6 });
            recs.extend(node.take());
        }
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert!(pos.len() >= 8, "{} positions of {} records", pos.len(), recs.len());
        let p = pos.last().unwrap();
        assert_eq!(p["id"], "DFM-21046085");
        assert_eq!(p["lat"], 52.21);
        assert_eq!(p["lon"], 14.12);
        assert_eq!(p["alt_m"], 12345.67);
        assert_eq!(p["speed"], 12.34);
        assert_eq!(p["track"], 270.0);
        assert_eq!(p["at"], utc_ms(2024, 6, 15, 11, 42, 12.345));
        let t = recs.iter().rev().find(|r| r.0 == "tlm").unwrap();
        assert_eq!(t.1["values"]["climb"]["value"], -5.12);
        assert_eq!(t.1["values"]["sats"]["value"], 9.0);
        assert_eq!(t.1["values"]["frame"]["value"], 77.0);
    }
}
