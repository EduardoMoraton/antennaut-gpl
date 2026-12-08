//! WSJT-X's 77-bit messages (FST4, MSK144, Q65, SuperFox's callers): unpack77, unpack28, unpacktext77, to_grid4/6,
//! to_grid, callok and the callsign hashes (ihashcall, save_hash_call, hash10/12/22) of lib/77bit/packjt77.f90.
//!
//! WSJT-X: Copyright (C) 2001-2024 Joseph H Taylor, Jr, K1JT, and the WSJT Development Group. This program is free
//! software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by
//! the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
//!
//! The hash table keeps the 1000 most recent "from" callsigns per decoder, as packjt77's calls22; there is no "my call"
//! (Antennaut only listens).
use serde_json::{json, Value};

pub const NTOKENS: u64 = 2063592;
pub const MAX22: u64 = 4194304;
const MAXGRID4: u64 = 32400;
const C38: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
const C42: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?";
const A2: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const C4: &[u8] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ";
pub const CSEC: [&str; 86] = [
    "AB", "AK", "AL", "AR", "AZ", "BC", "CO", "CT", "DE", "EB", "EMA", "ENY", "EPA", "EWA", "GA", "GH", "IA", "ID", "IL", "IN", "KS", "KY", "LA",
    "LAX", "NS", "MB", "MDC", "ME", "MI", "MN", "MO", "MS", "MT", "NC", "ND", "NE", "NFL", "NH", "NL", "NLI", "NM", "NNJ", "NNY", "TER", "NTX",
    "NV", "OH", "OK", "ONE", "ONN", "ONS", "OR", "ORG", "PAC", "PR", "QC", "RI", "SB", "SC", "SCV", "SD", "SDG", "SF", "SFL", "SJV", "SK", "SNJ",
    "STX", "SV", "TN", "UT", "VA", "VI", "VT", "WCF", "WI", "WMA", "WNY", "WPA", "WTX", "WV", "WWA", "WY", "DX", "PE", "NB",
];
const CMULT: [&str; 72] = [
    "AL", "AK", "AZ", "AR", "CA", "CO", "CT", "DE", "FL", "GA", "HI", "ID", "IL", "IN", "IA", "KS", "KY", "LA", "ME", "MD", "MA", "MI", "MN", "MS",
    "MO", "MT", "NE", "NV", "NH", "NJ", "NM", "NY", "NC", "ND", "OH", "OK", "OR", "PA", "RI", "SC", "SD", "TN", "TX", "UT", "VT", "VA", "WA", "WV",
    "WI", "WY", "NB", "NS", "QC", "ON", "MB", "SK", "AB", "BC", "NWT", "NF", "LB", "NU", "YT", "PEI", "DC", "DR", "FR", "GD", "GR", "OV", "ZH", "ZL",
]; // then X01..X99 (171 in all)

/// The callsigns heard, for hashed calls: (22-bit hash, call), most recent first.
#[derive(Default)]
pub struct Hashes(Vec<(u32, String)>);

/// ihashcall: the top `m` bits of 47055833459 × the call in base 38 (11 characters).
pub fn ihash(call: &str, m: u32) -> u32 {
    let b = call.as_bytes();
    let n8 = (0..11).fold(0u64, |n, i| 38 * n + b.get(i).and_then(|c| C38.iter().position(|x| x == c)).unwrap_or(0) as u64);
    (47055833459u64.wrapping_mul(n8) >> (64 - m)) as u32
}

impl Hashes {
    /// save_hash_call
    pub fn save(&mut self, call: &str) {
        let cw = call.trim_start_matches('<').trim_end_matches('>');
        if cw.len() < 3 || cw.starts_with("...") || cw.contains(' ') {
            return;
        }
        let n22 = ihash(cw, 22);
        self.0.retain(|(h, _)| *h != n22);
        self.0.insert(0, (n22, cw.to_string()));
        self.0.truncate(1000);
    }
    /// hash10/12/22: the call in angle brackets, or <...>.
    fn get(&self, n: u32, bits: u32) -> String {
        match self.0.iter().find(|(h, _)| h >> (22 - bits) == n) {
            Some((_, c)) => format!("<{c}>"),
            None => "<...>".into(),
        }
    }
}

/// callok
fn callok(w: &str) -> bool {
    let b = w.as_bytes();
    if b.len() < 3 || b[0] == b'Q' {
        return false;
    }
    let Some(i0) = b.iter().rposition(|c| c.is_ascii_digit()) else { return false };
    if i0 != 1 && i0 != 2 {
        return false;
    }
    b[..i0].iter().any(|c| c.is_ascii_alphabetic()) && b[i0 + 1..].iter().all(|c| c.is_ascii_alphabetic())
}

/// unpack28: None when not a valid call or token.
pub fn unpack28(n28: u64, h: &Hashes) -> Option<String> {
    let s = if n28 < NTOKENS {
        match n28 {
            0 => "DE".into(),
            1 => "QRZ".into(),
            2 => "CQ".into(),
            3..=1002 => format!("CQ_{:03}", n28 - 3),
            1003..=532443 => {
                let n = n28 - 1003;
                let d = [n / 19683, n / 729 % 27, n / 27 % 27, n % 27].map(|i| C4[i as usize] as char);
                let s: String = d.iter().collect();
                format!("CQ_{}", s.trim())
            }
            _ => return None,
        }
    } else if n28 - NTOKENS < MAX22 {
        h.get((n28 - NTOKENS) as u32, 22)
    } else {
        let mut n = n28 - NTOKENS - MAX22;
        let mut c = [0u8; 6];
        for (i, base) in [(5, 27u64), (4, 27), (3, 27), (2, 10), (1, 36)] {
            c[i] = (n % base) as u8;
            n /= base;
        }
        c[0] = n as u8;
        if c[0] as usize >= 37 {
            return None;
        }
        let s: String = [C42[c[0] as usize], A2[c[1] as usize], b'0' + c[2], C4[c[3] as usize], C4[c[4] as usize], C4[c[5] as usize]].iter().map(|&b| b as char).collect();
        let s = s.trim().to_string();
        if !callok(&s) {
            return None;
        }
        s
    };
    (!s.trim().contains(' ')).then_some(s)
}

fn grid4(n: u64) -> Option<String> {
    let (j1, j2, j3, j4) = (n / 1800, n / 100 % 18, n / 10 % 10, n % 10);
    (j1 < 18).then(|| format!("{}{}{}{}", (b'A' + j1 as u8) as char, (b'A' + j2 as u8) as char, j3, j4))
}
fn grid6(n: u64, sub: u64) -> Option<String> {
    let (j6, n) = (n % sub, n / sub);
    let (j5, n) = (n % sub, n / sub);
    let g = grid4(n)?;
    if sub == 25 && j5 == 24 && j6 == 24 {
        return Some(g); // to_grid: a 4-character grid
    }
    (j5 < 24 && j6 < 24).then(|| format!("{g}{}{}", (b'A' + j5 as u8) as char, (b'A' + j6 as u8) as char))
}

/// unpacktext77: 71 bits → 13 characters of base 42.
pub fn text71(b: &[u8]) -> String {
    let mut v = b[..71].iter().fold(0u128, |v, &x| v << 1 | x as u128);
    let mut s = [b' '; 13];
    for i in (0..13).rev() {
        s[i] = C42[(v % 42) as usize];
        v /= 42;
    }
    String::from_utf8_lossy(&s).trim().to_string()
}

/// A decoded message: its text and, when it has them, the calls (to, de), the rest (extra) and a locator.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Msg {
    pub text: String,
    pub to: Option<String>,
    pub de: Option<String>,
    pub extra: Option<String>,
    pub grid: Option<String>,
}

impl Msg {
    pub fn to_json(&self) -> Value {
        let mut v = json!({ "text": self.text, "cq": self.to.as_deref().is_some_and(|t| t.starts_with("CQ")) });
        for (k, f) in [("to", &self.to), ("de", &self.de), ("extra", &self.extra), ("grid", &self.grid)] {
            if let Some(f) = f {
                v[k] = json!(f.trim_start_matches('<').trim_end_matches('>'));
            }
        }
        v
    }
    fn calls(to: &str, de: &str, extra: &str, grid: Option<String>) -> Msg {
        let text = [to, de, extra].iter().filter(|s| !s.is_empty()).copied().collect::<Vec<_>>().join(" ");
        let extra = (!extra.is_empty()).then(|| extra.to_string());
        Msg { text, to: Some(to.into()), de: Some(de.into()), extra, grid }
    }
    fn text(t: String) -> Msg {
        Msg { text: t, ..Default::default() }
    }
}

fn rpt(r: i64) -> String {
    format!("{}{:02}", if r >= 0 { "+" } else { "-" }, r.abs())
}

/// unpack77 of a received message (77 bits); None when it does not unpack.
pub fn unpack77(b: &[u8], h: &mut Hashes) -> Option<Msg> {
    if b.len() < 77 || b[..77].iter().any(|&x| x > 1) {
        return None;
    }
    let v = |a: usize, n: usize| b[a..a + n].iter().fold(0u64, |v, &x| v << 1 | x as u64);
    let (n3, i3) = (v(71, 3), v(74, 3));
    let m = match (i3, n3) {
        (0, 0) => {
            let t = text71(b);
            if t.is_empty() {
                return None;
            }
            Msg::text(t)
        }
        (0, 1) => {
            // DXpedition: K1ABC RR73; W9XYZ <KH1/KH7Z> -11
            let (a, bb, n10, n5) = (v(0, 28), v(28, 28), v(56, 10), v(66, 5));
            let (c1, c2) = (unpack28(a, h).filter(|_| a > 2)?, unpack28(bb, h).filter(|_| bb > 2)?);
            let c3 = h.get(n10 as u32, 10);
            let r = rpt(2 * n5 as i64 - 30);
            Msg { text: format!("{c1} RR73; {c2} {c3} {r}"), to: Some(c2), de: Some(c3), extra: Some(r), grid: None }
        }
        (0, 3) | (0, 4) => {
            // ARRL Field Day: WA9XYZ KA1ABC R 16A EMA
            let (a, bb, ir, intx, ncl, isec) = (v(0, 28), v(28, 28), v(56, 1), v(57, 4), v(61, 3), v(64, 7));
            let sec = *CSEC.get((isec as usize).checked_sub(1)?)?;
            let (c1, c2) = (unpack28(a, h).filter(|_| a > 2)?, unpack28(bb, h).filter(|_| bb > 2)?);
            let ntx = intx + 1 + if n3 == 4 { 16 } else { 0 };
            let ex = format!("{}{ntx}{} {sec}", if ir == 1 { "R " } else { "" }, (b'A' + ncl as u8) as char);
            Msg::calls(&c1, &c2, &ex, None)
        }
        (0, 5) => {
            let t = format!("{:06X}{:06X}{:06X}", v(0, 23), v(23, 24), v(47, 24));
            Msg::text(t.trim_start_matches('0').to_string())
        }
        (0, 6) => {
            // WSPR types 1-3 (FST4W)
            let (j48, j49, j50) = (b[47], b[48], b[49]);
            if j50 == 1 {
                let (n28, npfx, p) = (v(0, 28), v(28, 16), v(44, 5));
                let dbm = (p as f64 * 10.0 / 3.0).round() as i64;
                let c1 = unpack28(n28, h).filter(|_| dbm <= 60)?;
                let call = if npfx < 46656 {
                    let (mut s, mut x) = (vec![], npfx);
                    loop {
                        s.insert(0, A2[(x % 36) as usize] as char);
                        x /= 36;
                        if x == 0 || s.len() == 3 {
                            break;
                        }
                    }
                    format!("{}/{c1}", s.iter().collect::<String>())
                } else {
                    let x = npfx - 46656;
                    let sfx = match x {
                        0..=35 => (A2[x as usize] as char).to_string(),
                        36..=1295 => format!("{}{}", A2[(x / 36) as usize] as char, A2[(x % 36) as usize] as char),
                        1296..=12959 => format!("{}{}{}", A2[(x / 360) as usize] as char, A2[(x / 10 % 36) as usize] as char, A2[(x % 10) as usize] as char),
                        _ => return None,
                    };
                    format!("{c1}/{sfx}")
                };
                h.save(&call);
                Msg { text: format!("{call} {dbm}"), de: Some(call), extra: Some(dbm.to_string()), ..Default::default() }
            } else if j49 == 0 {
                let (n28, ig, p) = (v(0, 28), v(28, 15), v(43, 5));
                let dbm = (p as f64 * 10.0 / 3.0).round() as i64;
                let (c1, g) = (unpack28(n28, h)?, grid4(ig)?);
                if dbm > 60 || c1.starts_with('<') || n28 < NTOKENS + MAX22 {
                    return None;
                }
                h.save(&c1);
                Msg { text: format!("{c1} {g} {dbm}"), de: Some(c1), extra: Some(dbm.to_string()), grid: Some(g), ..Default::default() }
            } else if j48 == 0 {
                let (n22, ig) = (v(0, 22), v(22, 25));
                let c1 = h.get(n22 as u32, 22);
                let g = grid6(ig, 25)?;
                Msg { text: format!("{c1} {g}"), de: Some(c1), grid: Some(g), ..Default::default() }
            } else {
                return None;
            }
        }
        (1, _) | (2, _) => {
            let (a, ipa, bb, ipb, ir, ig) = (v(0, 28), v(28, 1), v(29, 28), v(57, 1), v(58, 1), v(59, 15));
            let mut c1 = unpack28(a, h)?;
            let mut c2 = unpack28(bb, h)?;
            if c1.starts_with("CQ_") {
                c1 = c1.replacen('_', " ", 1);
            }
            let sfx = if i3 == 1 { "/R" } else { "/P" };
            if !c1.starts_with('<') && c1.len() >= 3 && !c1.starts_with("CQ") && ipa == 1 {
                c1 += sfx;
            }
            if !c2.starts_with('<') && c2.len() >= 3 {
                if ipb == 1 {
                    c2 += sfx;
                }
                h.save(&c2);
            }
            if ig <= MAXGRID4 {
                let g = grid4(ig)?;
                if c1.starts_with("CQ") && ir == 1 {
                    return None;
                }
                Msg::calls(&c1, &c2, &format!("{}{g}", if ir == 1 { "R " } else { "" }), Some(g))
            } else {
                let irpt = ig - MAXGRID4;
                let ex = match irpt {
                    1 => String::new(),
                    2 => "RRR".into(),
                    3 => "RR73".into(),
                    4 => "73".into(),
                    _ => {
                        let mut s = irpt as i64 - 35;
                        if s > 50 {
                            s -= 101;
                        }
                        format!("{}{}", if ir == 1 { "R" } else { "" }, rpt(s))
                    }
                };
                if c1.starts_with("CQ") && irpt >= 2 {
                    return None;
                }
                Msg::calls(&c1, &c2, &ex, None)
            }
        }
        (3, _) => {
            // ARRL RTTY Roundup: [TU;] K1ABC W9XYZ [R] 579 MA|0013
            let (itu, a, bb, ir, irpt, nexch) = (v(0, 1), v(1, 28), v(29, 28), v(57, 1), v(58, 3), v(61, 13));
            let (c1, c2) = (unpack28(a, h)?, unpack28(bb, h)?);
            let ex = if nexch > 8000 {
                let i = (nexch - 8001) as usize;
                if i < CMULT.len() { CMULT[i].to_string() } else if i < 171 { format!("X{:02}", i - CMULT.len() + 1) } else { return None }
            } else if (1..=7999).contains(&nexch) {
                format!("{nexch:04}")
            } else {
                return None;
            };
            let ex = format!("{}5{}9 {ex}", if ir == 1 { "R " } else { "" }, irpt + 2);
            let mut m = Msg::calls(&c1, &c2, &ex, None);
            if itu == 1 {
                m.text = format!("TU; {}", m.text);
            }
            m
        }
        (4, _) => {
            // one nonstandard call (58 bits) and one hashed (12 bits)
            let (n12, mut n58, iflip, nrpt, icq) = (v(0, 12), v(12, 58), v(70, 1), v(71, 2), v(73, 1));
            let mut s = [b' '; 11];
            for i in (0..11).rev() {
                s[i] = C38[(n58 % 38) as usize];
                n58 /= 38;
            }
            let c11 = String::from_utf8_lossy(&s).trim().to_string();
            if c11.is_empty() {
                return None;
            }
            let c3 = h.get(n12 as u32, 12);
            if icq == 1 {
                h.save(&c11);
                Msg { text: format!("CQ {c11}"), to: Some("CQ".into()), de: Some(c11), ..Default::default() }
            } else {
                let (c1, c2) = if iflip == 0 { (c3, c11.clone()) } else { (c11.clone(), c3) };
                if iflip == 0 {
                    h.save(&c11);
                }
                Msg::calls(&c1, &c2, ["", "RRR", "RR73", "73"][nrpt as usize], None)
            }
        }
        (5, _) => {
            // EU VHF contest: <PA3XYZ> <G4ABC/P> R 590003 IO91NP
            let (n12, n22, ir, irpt, iser, ig) = (v(0, 12), v(12, 22), v(34, 1), v(35, 3), v(38, 11), v(49, 25));
            let g = grid6(ig, 24)?;
            let ex = format!("{}{}{iser:04} {g}", if ir == 1 { "R " } else { "" }, 52 + irpt);
            Msg::calls(&h.get(n12 as u32, 12), &h.get(n22 as u32, 22), &ex, Some(g))
        }
        _ => return None,
    };
    (!m.text.starts_with("CQ <")).then_some(m)
}

#[cfg(test)]
pub mod tx {
    //! The transmit side for the tests: pack28 and pack77 for standard calls, free text and WSPR type 1.
    use super::*;

    pub fn pack28(c: &str) -> u64 {
        match c {
            "DE" => return 0,
            "QRZ" => return 1,
            "CQ" => return 2,
            _ => {}
        }
        let mut b: Vec<u8> = c.bytes().collect();
        if !b[2].is_ascii_digit() {
            b.insert(0, b' ');
        }
        b.resize(6, b' ');
        let p = |set: &[u8], x: u8| set.iter().position(|&y| y == x).unwrap() as u64;
        let n = ((((p(C42, b[0]) * 36 + p(A2, b[1])) * 10 + (b[2] - b'0') as u64) * 27 + p(C4, b[3])) * 27 + p(C4, b[4])) * 27 + p(C4, b[5]);
        NTOKENS + MAX22 + n
    }
    fn g4(g: &str) -> u64 {
        let b = g.as_bytes();
        ((b[0] - b'A') as u64 * 18 + (b[1] - b'A') as u64) * 100 + (b[2] - b'0') as u64 * 10 + (b[3] - b'0') as u64
    }
    fn put(out: &mut Vec<u8>, v: u64, n: usize) {
        out.extend((0..n).rev().map(|i| ((v >> i) & 1) as u8));
    }
    /// "C1 C2 GRID", "C1 C2 -12", "C1 C2 R-12", "C1 C2 RR73" (i3 = 1), or free text of up to 13 characters.
    pub fn pack77(msg: &str) -> Vec<u8> {
        let w: Vec<&str> = msg.split(' ').collect();
        let mut o = vec![];
        if w.len() == 3 && (w[0] == "CQ" || w[0].len() > 2) && w[1].len() > 2 {
            put(&mut o, pack28(w[0]), 28);
            put(&mut o, 0, 1);
            put(&mut o, pack28(w[1]), 28);
            put(&mut o, 0, 1);
            let r = w[2].starts_with("R+") || w[2].starts_with("R-");
            put(&mut o, r as u64, 1);
            let ig = match if r { &w[2][1..] } else { w[2] } {
                "RRR" => MAXGRID4 + 2,
                "RR73" => MAXGRID4 + 3,
                "73" => MAXGRID4 + 4,
                r if r.starts_with(['+', '-']) => MAXGRID4 + (r.parse::<i64>().unwrap() + 35).rem_euclid(101) as u64,
                g => g4(g),
            };
            put(&mut o, ig, 15);
            put(&mut o, 1, 3);
        } else {
            let mut v = 0u128;
            for ch in format!("{msg:>13}").bytes() {
                v = v * 42 + C42.iter().position(|&y| y == ch).unwrap() as u128;
            }
            o.extend((0..71).rev().map(|i| ((v >> i) & 1) as u8));
            put(&mut o, 0, 6);
        }
        o
    }
    /// WSPR type 1 (FST4W): call, 4-character grid, power: 50 bits.
    pub fn pack_wspr(call: &str, grid: &str, dbm: i64) -> Vec<u8> {
        let mut o = vec![];
        put(&mut o, pack28(call), 28);
        put(&mut o, g4(grid), 15);
        put(&mut o, (dbm as f64 * 0.3).round() as u64, 5);
        put(&mut o, 0, 2);
        o
    }
}

#[cfg(test)]
mod tests {
    use super::tx::*;
    use super::*;

    #[test]
    fn messages_round_trip() {
        let mut h = Hashes::default();
        for m in ["CQ K1ABC FN42", "K1ABC W9XYZ -11", "K1ABC W9XYZ R+05", "K1ABC W9XYZ RRR", "W9XYZ K1ABC RR73", "EA4XYZ EA1ABC IN80", "HELLO WORLD", "TNX 73 GL"] {
            assert_eq!(unpack77(&pack77(m), &mut h).unwrap().text, m);
        }
        let mut b = pack_wspr("K1ABC", "FN42", 37);
        b.extend(super::super::wsjt::bits_of(0b110000, 27));
        let m = unpack77(&b, &mut h).unwrap();
        assert_eq!((m.text.as_str(), m.grid.as_deref()), ("K1ABC FN42 37", Some("FN42")));
        // a hashed call learned from an earlier message
        assert_eq!(h.get(ihash("W9XYZ", 12), 12), "<W9XYZ>");
    }
}
