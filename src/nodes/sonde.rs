//! What the radiosonde decoders share: the node around the receive chain (crate::dsp, after rs1729's demod_mod.c) and
//! the records Antennaut's radiosonde decoders give (a `tlm` telemetry record per frame, a `pos` position once there is
//! a fix), so its tables and map show these sondes like its own RS41.
use crate::dsp::{FmFront, Framer};
use crate::{Meta, Node};
use serde_json::{json, Value};

/// One decoded frame.
#[derive(Default, Debug, Clone)]
pub struct Fix {
    pub id: String,
    /// ms since the epoch (UTC) when the frame says; else the host stamps the time it arrived.
    pub at: Option<f64>,
    pub frame: Option<f64>,
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    pub alt: Option<f64>,
    pub climb: Option<f64>,
    pub speed: Option<f64>,
    pub heading: Option<f64>,
    pub sats: Option<f64>,
    pub batt: Option<f64>,
    pub temp: Option<f64>,
    /// Other values: (key, value, unit).
    pub more: Vec<(&'static str, f64, &'static str)>,
}

fn v(value: f64, unit: &str) -> Value {
    json!({ "value": value, "unit": unit })
}

/// The frame → its telemetry record and, with a fix, its position (dec.rs41's shapes).
pub fn records(f: &Fix, out: &mut Vec<(String, Value)>) {
    let mut vals = json!({});
    let opt = [
        ("frame", f.frame, ""),
        ("lat", f.lat, "°"),
        ("lon", f.lon, "°"),
        ("alt", f.alt, "m"),
        ("climb", f.climb, "m/s"),
        ("speed", f.speed, "m/s"),
        ("heading", f.heading, "°"),
        ("sats", f.sats, ""),
        ("batt", f.batt, "V"),
        ("temp", f.temp, "°C"),
    ];
    for (k, x, u) in opt {
        if let Some(x) = x.filter(|x| x.is_finite()) {
            vals[k] = v(x, u);
        }
    }
    for (k, x, u) in &f.more {
        vals[*k] = v(*x, u);
    }
    let mut tlm = json!({ "id": f.id, "values": vals });
    if let Some(t) = f.at {
        tlm["at"] = json!(t);
    }
    out.push(("tlm".into(), tlm));
    if let (Some(lat), Some(lon)) = (f.lat, f.lon) {
        let mut p = json!({ "id": f.id, "kind": "sonde", "lat": lat, "lon": lon, "alt_m": f.alt, "track": f.heading, "speed": f.speed, "label": f.id, "icon": "sonde" });
        if let Some(t) = f.at {
            p["at"] = json!(t);
        }
        out.push(("pos".into(), p));
    }
}

/// ms since the epoch of a UTC date and time.
pub fn utc_ms(y: i64, mo: i64, d: i64, h: i64, mi: i64, s: f64) -> f64 {
    // days from civil (Howard Hinnant)
    let y = if mo <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (mo + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146097 + doe - 719468;
    ((days * 86400 + h * 3600 + mi * 60) as f64 + s) * 1000.0
}

/// ms since the epoch (UTC) of a GPS week and time of week (s), with the leap seconds since 1980 (18 since 2017).
pub fn gps_ms(week: i64, tow: f64) -> f64 {
    utc_ms(1980, 1, 6, 0, 0, 0.0) + (week as f64 * 604800.0 + tow - 18.0) * 1000.0
}

/// ECEF (m) → latitude, longitude (°), height over the WGS84 ellipsoid (m).
pub fn ecef_to_geo(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let (a, f) = (6378137.0f64, 1.0 / 298.257223563);
    let b = a * (1.0 - f);
    let e2 = 1.0 - (b * b) / (a * a);
    let ep2 = (a * a) / (b * b) - 1.0;
    let p = (x * x + y * y).sqrt();
    let th = (z * a).atan2(p * b);
    let lat = (z + ep2 * b * th.sin().powi(3)).atan2(p - e2 * a * th.cos().powi(3));
    let lon = y.atan2(x);
    let n = a / (1.0 - e2 * lat.sin().powi(2)).sqrt();
    (lat.to_degrees(), lon.to_degrees(), p * lat.cos() + z * lat.sin() - a * a / n)
}

/// ECEF velocity → (horizontal speed m/s, heading °, climb m/s) at (lat, lon) in degrees.
pub fn ecef_vel(lat: f64, lon: f64, vx: f64, vy: f64, vz: f64) -> (f64, f64, f64) {
    let (p, l) = (lat.to_radians(), lon.to_radians());
    let ve = -l.sin() * vx + l.cos() * vy;
    let vn = -p.sin() * l.cos() * vx - p.sin() * l.sin() * vy + p.cos() * vz;
    let vu = p.cos() * l.cos() * vx + p.cos() * l.sin() * vy + p.sin() * vz;
    (ve.hypot(vn), ve.atan2(vn).to_degrees().rem_euclid(360.0), vu)
}

/// A sonde's frame layout for the shared receive chain.
pub trait Frames: 'static {
    /// Symbols (chips) per second, as the header string counts them.
    const BAUD: f64;
    /// The frame header, '0'/'1' per symbol.
    const HEADER: &'static str;
    /// Symbols per frame from the header's start.
    const LEN: usize;
    /// IF low-pass bandwidth (Hz).
    const BW: f64;
    const THRES: f32 = 0.7;
    /// One frame's soft symbols (header first) → records.
    fn frame(&mut self, soft: &[f32], out: &mut Vec<(String, Value)>);
}

/// The node: IQ in (`in`), the sonde at the centre (a few kHz off is fine) → `tlm` and `pos`.
pub struct Sonde<D: Frames> {
    rate: f64,
    fm: Option<FmFront>,
    fr: Option<Framer>,
    f: Vec<f32>,
    frames: Vec<Vec<f32>>,
    out: Vec<(String, Value)>,
    pub d: D,
}

impl<D: Frames> Sonde<D> {
    pub fn new(d: D) -> Self {
        Sonde { rate: 0.0, fm: None, fr: None, f: vec![], frames: vec![], out: vec![], d }
    }
}

impl<D: Frames> Node for Sonde<D> {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate || self.fm.is_none() {
            if meta.rate < D::BW {
                return;
            }
            self.rate = meta.rate;
            let fm = FmFront::new(meta.rate, (8.0 * D::BAUD).max(D::BW * 1.25), D::BW);
            self.fr = Some(Framer::new(fm.rate / D::BAUD, D::HEADER, D::LEN, D::THRES));
            self.fm = Some(fm);
        }
        let (Some(fm), Some(fr)) = (self.fm.as_mut(), self.fr.as_mut()) else { return };
        self.f.clear();
        fm.run(x, &mut self.f);
        fr.push(&self.f, &mut self.frames);
        for s in self.frames.drain(..) {
            self.d.frame(&s, &mut self.out);
        }
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

/// The manifest every sonde decoder shares, as Antennaut's stub for the kind had it (ports and requires), now `host`.
#[macro_export]
macro_rules! sonde_manifest {
    ($kind:literal, $name:literal, $help:literal, $hz:literal, $aliases:literal) => {
        concat!(
            r#"{"kind": ""#, $kind, r#"", "v": 1, "family": "Operador", "category": "Decoder: Weather and science", "name": ""#, $name,
            r#"", "help": ""#, $help, r#"", "icon": "cloud-sun", "impl": "host", "inputs": [{"id": "in", "type": "iq"}], "outputs": [{"id": "tlm", "type": "telemetry"}, {"id": "pos", "type": "position"}], "params": [], "requires": {"hz": "#,
            $hz, r#", "rate_min": 48000, "tx": "never"}, "cost": "light", "aliases": "#, $aliases, "}"
        )
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn times_and_coordinates() {
        assert_eq!(utc_ms(1970, 1, 1, 0, 0, 0.0), 0.0);
        assert_eq!(utc_ms(2024, 3, 1, 12, 30, 15.5), 1709296215500.0);
        assert_eq!(gps_ms(2300, 0.0), utc_ms(2024, 2, 4, 0, 0, 0.0) - 18000.0);
        let (lat, lon, h) = ecef_to_geo(6378137.0 + 100.0, 0.0, 0.0);
        assert!(lat.abs() < 1e-9 && lon.abs() < 1e-9 && (h - 100.0).abs() < 1e-6, "{lat} {lon} {h}");
        let (lat, _, h) = ecef_to_geo(0.0, 1e-3, 6356752.314245 + 50.0);
        assert!((lat - 90.0).abs() < 1e-6 && (h - 50.0).abs() < 1e-3, "{lat} {h}");
        let (s, hd, c) = ecef_vel(0.0, 0.0, 0.0, 10.0, 0.0); // east at the equator, Greenwich
        assert!((s - 10.0).abs() < 1e-9 && (hd - 90.0).abs() < 1e-9 && c.abs() < 1e-9);
    }
}
