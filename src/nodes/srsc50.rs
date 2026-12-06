//! dec.srsc50: Meteolabor SRS-C50 radiosondes.
//!
//! Ported from rs1729's RS, c34/c50dft.c and c34/c50iq.c (+ c34/c50.txt) (https://github.com/rs1729/RS, author
//! zilog80), licensed under the GNU General Public License v3.0; c50iq.c also ships in radiosonde_auto_rx (Project Horus,
//! GPL-3.0). Ported: the AFSK (2400 baud on FM, 3000 Hz = 1, 4800 Hz = 0; here a one-bit sliding DFT at each tone, where
//! rs1729 takes a Hann-windowed DFT), the 9-byte 8N1 packets (00 FF, id, a 32-bit value, a Fletcher-16 check), the date,
//! time, NMEA-style latitude and longitude, altitude, serial number, temperature and humidity packets, c50iq's output
//! condition (date, time, position all checked within the last second) and its plausibility limits. Not ported: c50iq's
//! XOR-masked position variant (--xor-auto, marked TODO in the source).
use super::sonde::{records, utc_ms, Fix};
use crate::dsp::{FmFront, Framer};
use crate::{sonde_manifest, Kind, Meta, Node};
use serde_json::Value;

pub const KIND: Kind = Kind {
    manifest: sonde_manifest!(
        "dec.srsc50",
        "SRS-C50 radiosondes",
        "Meteolabor SRS-C50 weather balloons: serial, position, height, temperature, humidity",
        "[[400000000, 406000000]]",
        r#"["srs-c50", "meteolabor", "radiosonde", "switzerland"]"#
    ),
    make: |_| Box::new(C50::default()),
};

// 0x00 0xFF as 8N1
const HEADER: &str = "00000000010111111111";
const BAUD: f64 = 2400.0;
const BW: f64 = 16e3;
// about a second of packets (90 bits at 2400 baud): c50iq's "within one second"
// shortcut: counted in packets heard, not samples; a long fade stretches it, upgrade if stale fixes show up
const FRESH: u64 = 27;

/// fletcher-16 as rs1729's check2
fn check2(b: &[u8]) -> u16 {
    let n = b.len();
    let s1 = b.iter().fold(0u32, |s, &x| s + x as u32) & 0xFF;
    let s2 = !b.iter().enumerate().fold(0u32, |s, (i, &x)| s + (n - i) as u32 * x as u32) & 0xFF;
    (s1 << 8 | s2) as u16
}

fn nmea(ll: i32) -> f64 {
    let deg = ll / 10_000_000;
    deg as f64 + (ll - deg * 10_000_000) as f64 / 1e5 / 60.0
}

/// |DFT at 3000 Hz| − |DFT at 4800 Hz| over the last bit: positive for a 1.
struct Tones {
    w: [f64; 2],
    ph: [f64; 2],
    buf: Vec<[f64; 4]>,
    at: usize,
    sum: [f64; 4],
}

impl Tones {
    fn new(rate: f64) -> Self {
        let l = (rate / BAUD).round() as usize;
        Tones { w: [3000.0, 4800.0].map(|f| 2.0 * std::f64::consts::PI * f / rate), ph: [0.0; 2], buf: vec![[0.0; 4]; l], at: 0, sum: [0.0; 4] }
    }
    fn run(&mut self, x: &[f32], out: &mut Vec<f32>) {
        for &v in x {
            let p = [v as f64 * self.ph[0].cos(), -v as f64 * self.ph[0].sin(), v as f64 * self.ph[1].cos(), -v as f64 * self.ph[1].sin()];
            for k in 0..2 {
                self.ph[k] = (self.ph[k] + self.w[k]) % (2.0 * std::f64::consts::PI);
            }
            let old = std::mem::replace(&mut self.buf[self.at], p);
            self.at = (self.at + 1) % self.buf.len();
            for k in 0..4 {
                self.sum[k] += p[k] - old[k];
            }
            out.push((self.sum[0].hypot(self.sum[1]) - self.sum[2].hypot(self.sum[3])) as f32);
        }
    }
}

#[derive(Default)]
struct State {
    n: u64,
    sn: Option<u32>,
    date: (i64, i64, i64, u64),
    time: (i64, i64, i64, u64),
    lat: (f64, u64),
    lon: (f64, u64),
    temp: (f64, u64),
    rh: (f64, u64),
}

impl State {
    /// One packet (9 bytes).
    fn packet(&mut self, b: &[u8], out: &mut Vec<(String, Value)>) {
        self.n += 1;
        if (b[7] as u16) << 8 | b[8] as u16 != check2(&b[2..7]) {
            return;
        }
        let v = u32::from_be_bytes([b[3], b[4], b[5], b[6]]);
        let n = self.n;
        match b[2] {
            0x14 => self.date = (2000 + (v % 100) as i64, (v % 10000 / 100) as i64, (v / 10000) as i64, n),
            0x15 => self.time = ((v / 10000) as i64, (v % 10000 / 100) as i64, (v % 100) as i64, n),
            0x16 => self.lat = (nmea(v as i32), n),
            0x17 => self.lon = (nmea(v as i32), n),
            0x64 => self.sn = Some(v),
            0x03 => self.temp = (f32::from_bits(v) as f64, n),
            0x10 => self.rh = (f32::from_bits(v) as f64, n),
            0x18 => {
                let alt = v as i32 as f64 / 10.0;
                let fresh = |t: u64| t > 0 && n - t < FRESH;
                let ((y, mo, d, td), (h, mi, s, tt)) = (self.date, self.time);
                if !(fresh(td) && fresh(tt) && fresh(self.lat.1) && fresh(self.lon.1)) || !(-100.0..=50000.0).contains(&alt) || !(-90.0..=90.0).contains(&self.lat.0) {
                    return;
                }
                let Some(sn) = self.sn else { return };
                let fix = Fix {
                    id: format!("C50-{sn}"),
                    at: Some(utc_ms(y, mo, d, h, mi, s as f64)),
                    lat: Some(self.lat.0),
                    lon: Some(self.lon.0),
                    alt: Some(alt),
                    temp: (fresh(self.temp.1) && (-273.0..=100.0).contains(&self.temp.0)).then_some(self.temp.0),
                    more: if fresh(self.rh.1) && (-0.4..=110.0).contains(&self.rh.0) { vec![("humidity", self.rh.0, "%")] } else { vec![] },
                    ..Default::default()
                };
                records(&fix, out);
            }
            _ => {}
        }
    }
}

#[derive(Default)]
pub struct C50 {
    rate: f64,
    fm: Option<FmFront>,
    tones: Option<Tones>,
    fr: Option<Framer>,
    st: State,
    f: Vec<f32>,
    t: Vec<f32>,
    frames: Vec<Vec<f32>>,
    out: Vec<(String, Value)>,
}

impl Node for C50 {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.fm.is_none() {
            if meta.rate < BW {
                return;
            }
            self.rate = meta.rate;
            let fm = FmFront::new(meta.rate, 48000.0, BW);
            self.tones = Some(Tones::new(fm.rate));
            // a run of 1s then the header's 0s matches the header inverted (|c| ≈ 0.8) a half header before its peak
            self.fr = Some(Framer::new(fm.rate / BAUD, HEADER, 90, 0.8));
            self.fm = Some(fm);
        }
        let (Some(fm), Some(tn), Some(fr)) = (self.fm.as_mut(), self.tones.as_mut(), self.fr.as_mut()) else { return };
        self.f.clear();
        self.t.clear();
        fm.run(x, &mut self.f);
        tn.run(&self.f, &mut self.t);
        fr.push(&self.t, &mut self.frames);
        for s in self.frames.drain(..) {
            let bits: Vec<u8> = s.iter().map(|v| (*v > 0.0) as u8).collect();
            let b: Vec<u8> = bits.chunks_exact(10).map(|c| c[1..9].iter().rev().fold(0u8, |v, &x| v << 1 | x)).collect();
            self.st.packet(&b, &mut self.out);
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    fn packet(id: u8, v: u32) -> Vec<u8> {
        let mut b = vec![0x00, 0xFF, id];
        b.extend(v.to_be_bytes());
        let c = check2(&b[2..7]);
        b.extend([(c >> 8) as u8, c as u8]);
        b.iter().flat_map(|x| std::iter::once(0).chain((0..8).map(move |i| x >> i & 1)).chain(std::iter::once(1))).collect()
    }

    /// AFSK on FM: bits → tones → IQ, with noise.
    fn afsk_iq(bits: &[u8], rate: f64, dev: f64) -> Vec<f32> {
        let sps = rate / BAUD;
        let n = (bits.len() as f64 * sps) as usize;
        let (mut a, mut p, mut out, mut rng) = (0.0f64, 0.0f64, vec![], Rng(7));
        for i in 0..n {
            let f = if bits[(i as f64 / sps) as usize] == 1 { 3000.0 } else { 4800.0 };
            a += 2.0 * std::f64::consts::PI * f / rate;
            p += 2.0 * std::f64::consts::PI * dev * a.sin() / rate;
            out.push(p.cos() as f32 + 0.2 * rng.gauss());
            out.push(p.sin() as f32 + 0.2 * rng.gauss());
        }
        out
    }

    #[test]
    fn radio_to_records() {
        let mut bits = vec![1u8; 60];
        for _ in 0..2 {
            for (id, v) in [(0x64, 4321), (0x14, 150626), (0x15, 114212), (0x16, 465659787), (0x17, 64311199), (0x18, 206126), (0x03, (-41.5f32).to_bits()), (0x10, 23.0f32.to_bits())] {
                bits.extend(packet(id, v));
                bits.extend([1, 1, 1]);
            }
        }
        bits.extend([1u8; 60]);
        let iq = afsk_iq(&bits, 48000.0, 3000.0);
        let mut node = C50::default();
        node.push("in", &iq, Meta { rate: 48000.0, center: 403e6 });
        let recs = node.take();
        let pos: Vec<&Value> = recs.iter().filter(|r| r.0 == "pos").map(|r| &r.1).collect();
        assert_eq!(pos.len(), 2, "{recs:?}");
        let p = pos[1];
        assert_eq!(p["id"], "C50-4321");
        assert!((p["lat"].as_f64().unwrap() - (46.0 + 56.59787 / 60.0)).abs() < 1e-9);
        assert!((p["lon"].as_f64().unwrap() - (6.0 + 43.11199 / 60.0)).abs() < 1e-9);
        assert_eq!(p["alt_m"], 20612.6);
        assert_eq!(p["at"], utc_ms(2026, 6, 15, 11, 42, 12.0));
        let t = recs.iter().rev().find(|r| r.0 == "tlm").unwrap();
        assert_eq!(t.1["values"]["temp"]["value"], -41.5);
        assert_eq!(t.1["values"]["humidity"]["value"], 23.0);
    }
}
