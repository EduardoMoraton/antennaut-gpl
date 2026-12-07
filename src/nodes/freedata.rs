//! dec.freedata: FreeDATA frames over Codec 2's OFDM data modes (DATAC0/1/3/4/13/14, each sent as a burst with
//! preamble and postamble, CRC16 at the end of the frame), decoded as messages; ARQ transfers heard in full become
//! files, and P2P messages (zlib-compressed JSON) become a message plus a file per attachment.
//!
//! Ported from FreeDATA (https://github.com/DJ2LS/FreeDATA, freedata_server/): modem_frametypes.py (frame types),
//! data_frame_factory.py (frame templates and deconstruct), helpers.py (decode_call, bytes_to_callsign, decode_grid,
//! snr_from_bytes, get_flag, get_crc_32), arq_session_irs.py (how the receiving station puts a transfer together),
//! arq_data_type_handler.py (session types and their compression), message_p2p.py (the P2P message), codec2.py
//! (FREEDV_MODE numbers) and demodulator.py (one frame per burst). Copyright (C) DJ2LS, DB1UJ (callsign and locator
//! codecs) and the FreeDATA contributors.
//! FreeDATA is free software under the GNU General Public License version 3 (its LICENSE); so is this port.
//!
//! A passive listener: it hears both sides but answers nothing. A transfer is put together from its ARQ_SESSION_INFO
//! (sent in DATAC13, so data modes also run a DATAC13 receiver) and its bursts. Not decoded: FreeDATA's own
//! data_ofdm_* modes (ARQ speed levels 1 and 3), NORM broadcasts beyond their single frames, LZMA payloads (kept as
//! .xz files).
use super::afsk::Resampler;
use super::codec2::ofdm::{Rx, DATAC0, DATAC1, DATAC13, DATAC14, DATAC3, DATAC4};
use super::codec2::{pack, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Map, Value};
use std::collections::HashMap;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(FreeData::new("datac1")) };

const MANIFEST: &str = r#"{"kind": "dec.freedata", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "FreeDATA",
  "help": "FreeDATA frames, messages and files over Codec 2's OFDM data modes", "icon": "file-down", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "messages"}, {"id": "file", "type": "file"}],
  "params": [{"id": "mode", "type": "enum", "name": "Mode", "default": "datac1", "options": [{"id": "datac0", "name": "DATAC0"}, {"id": "datac1", "name": "DATAC1"}, {"id": "datac3", "name": "DATAC3"}, {"id": "datac4", "name": "DATAC4"}, {"id": "datac13", "name": "DATAC13"}, {"id": "datac14", "name": "DATAC14"}]}],
  "requires": {"tx": "never"}, "cost": "medium", "aliases": ["freedata", "codec2", "datac1", "ofdm"]}"#;

const FS: f64 = 8000.0;
const TTL_S: u32 = 600;
/// Larger transfers are not buffered (the 4-byte length could ask for gigabytes).
const MAX_TRANSFER: usize = 16 << 20;

/// modem_frametypes.FRAME_TYPE.
fn type_name(t: u8) -> &'static str {
    match t {
        10 => "ARQ_STOP",
        11 => "ARQ_STOP_ACK",
        12 => "ARQ_SESSION_OPEN",
        13 => "ARQ_SESSION_OPEN_ACK",
        14 => "ARQ_SESSION_INFO",
        15 => "ARQ_SESSION_INFO_ACK",
        20 => "ARQ_BURST_FRAME",
        21 => "ARQ_BURST_ACK",
        30 => "P2P_CONNECTION_CONNECT",
        31 => "P2P_CONNECTION_CONNECT_ACK",
        32 => "P2P_CONNECTION_HEARTBEAT",
        33 => "P2P_CONNECTION_HEARTBEAT_ACK",
        34 => "P2P_CONNECTION_PAYLOAD",
        35 => "P2P_CONNECTION_PAYLOAD_ACK",
        36 => "P2P_CONNECTION_DISCONNECT",
        37 => "P2P_CONNECTION_DISCONNECT_ACK",
        100 => "NORM_DATA",
        101 => "NORM_NACK",
        102 => "NORM_REPAIR",
        103 => "NORM_CMD",
        200 => "CQ",
        201 => "QRV",
        210 => "PING",
        211 => "PING_ACK",
        250 => "BEACON",
        254 => "IDENT",
        255 => "TEST_FRAME",
        _ => "UNKNOWN",
    }
}

/// data_frame_factory templates: the fields after the type byte (length 0: the rest of the frame).
fn template(t: u8) -> Option<&'static [(&'static str, usize)]> {
    const NORM: &[(&str, usize)] = &[("origin", 6), ("domain", 6), ("gridsquare", 4), ("flag", 1), ("timestamp", 4), ("burst_info", 1), ("checksum", 3), ("payload_size", 2), ("payload_data", 26)];
    const SID: &[(&str, usize)] = &[("session_id", 1)];
    Some(match t {
        200 => &[("origin", 6), ("gridsquare", 4)],
        201 => &[("origin", 6), ("gridsquare", 4), ("snr", 1)],
        250 => &[("origin", 6), ("gridsquare", 4), ("flag", 1)],
        210 => &[("destination_crc", 3), ("origin_crc", 3), ("origin", 6)],
        211 => &[("destination_crc", 3), ("origin_crc", 3), ("gridsquare", 4), ("snr", 1)],
        12 => &[("destination_crc", 3), ("origin", 6), ("session_id", 1), ("maximum_bandwidth", 2), ("protocol_version", 1)],
        13 => &[("session_id", 1), ("origin", 6), ("destination_crc", 3), ("version", 1), ("snr", 1), ("flag", 1)],
        14 => &[("session_id", 1), ("total_length", 4), ("total_crc", 4), ("snr", 1), ("flag", 1), ("type", 1)],
        15 => &[("session_id", 1), ("offset", 4), ("snr", 1), ("speed_level", 1), ("frames_per_burst", 1), ("flag", 1)],
        10 | 11 | 36 | 37 => SID,
        20 => &[("session_id", 1), ("speed_level", 1), ("offset", 4), ("data", 0)],
        21 => &[("session_id", 1), ("speed_level", 1), ("flag", 1)],
        30 => &[("destination", 6), ("origin", 6), ("session_id", 1)],
        31 => &[("destination_crc", 3), ("origin", 6), ("session_id", 1)],
        32 | 33 => &[("session_id", 1), ("flag", 1)],
        34 => &[("session_id", 1), ("sequence_id", 1), ("flag", 1), ("data", 0)],
        35 => &[("session_id", 1), ("sequence_id", 1)],
        100 | 102 => NORM,
        101 => &[("origin", 6), ("id", 10), ("burst_numbers", 8)],
        103 => &[("origin", 6), ("domain", 4), ("flag", 1)],
        _ => return None,
    })
}

/// helpers.decode_call + bytes_to_callsign: 6-bit characters from '0', the last one the SSID.
fn callsign(b: &[u8]) -> String {
    let mut w = b.iter().fold(0u64, |v, &x| v << 8 | x as u64);
    let ssid = w & 63;
    let mut chars = vec![];
    while w != 0 {
        chars.push(((w & 63) as u8 + 48) as char);
        w >>= 6;
    }
    chars.reverse();
    chars.pop();
    format!("{}-{ssid}", chars.into_iter().collect::<String>())
}

/// helpers.decode_grid: 26 bits → a 6-character locator.
fn grid(b: &[u8]) -> String {
    let mut w = b.iter().fold(0u32, |v, &x| v << 8 | x as u32);
    let sub = |v: u32| ((v & 31) as u8 + 65) as char;
    let s2 = sub(w);
    w >>= 5;
    let s1 = sub(w);
    w >>= 7;
    let num = w & 127;
    w >>= 9;
    let f = w & 511;
    format!("{}{}{num:02}{s1}{s2}", ((f / 18) as u8 + 65) as char, ((f % 18) as u8 + 65) as char)
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

/// helpers.get_crc_32 (CRC-32, as zlib's).
fn crc32(d: &[u8]) -> u32 {
    !d.iter().fold(!0u32, |mut c, &b| {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 };
        }
        c
    })
}

/// data_frame_factory.deconstruct over the frame without its CRC; `t` is the frame type, `b` the fields.
fn fields(t: u8, b: &[u8]) -> Map<String, Value> {
    let mut f = Map::new();
    f.insert("frame_type".into(), type_name(t).into());
    f.insert("frame_type_int".into(), t.into());
    let Some(tpl) = template(t) else {
        f.insert("hex".into(), hex(b).into());
        return f;
    };
    let mut at = 0;
    for &(key, len) in tpl {
        let end = if len == 0 { b.len() } else { (at + len).min(b.len()) };
        let d = b.get(at..end).unwrap_or(&[]);
        at = end;
        let v: Value = match key {
            "origin" | "destination" | "domain" => callsign(d).into(),
            "gridsquare" => grid(d).into(),
            "burst_numbers" => d.iter().filter(|&&x| x != 0).copied().collect::<Vec<u8>>().into(),
            "snr" => (d.first().map_or(0, |&x| x as i8) as f64 / 10.0).into(),
            "flag" => {
                let x = d.first().copied().unwrap_or(0);
                let bit = |p: u8| x & (1 << p) != 0;
                match t {
                    13 | 15 | 21 => json!({ "FINAL": bit(0), "ABORT": bit(1), "CHECKSUM": bit(2) }),
                    250 => json!({ "AWAY_FROM_KEY": bit(0) }),
                    32..=34 => json!({ "HAS_DATA": bit(0), "ANNOUNCE_ARQ": bit(1) }),
                    _ => x.into(),
                }
            }
            "origin_crc" | "destination_crc" | "total_crc" | "checksum" | "payload_data" | "data" | "id" => hex(d).into(),
            _ => d.iter().fold(0u64, |v, &x| v << 8 | x as u64).into(),
        };
        f.insert(key.into(), v);
    }
    f
}

/// A transfer heard so far (arq_session_irs's received_data).
#[derive(Default)]
struct Session {
    origin: Option<String>,
    total: usize,
    crc: String,
    kind: u8,
    data: Vec<u8>,
}

pub struct FreeData {
    rx: Vec<(&'static str, Rx, usize)>,
    rs: Option<Resampler>,
    buf: Vec<f32>,
    sessions: HashMap<u8, Session>,
    out: Vec<(String, Value)>,
}

impl FreeData {
    fn new(mode: &str) -> FreeData {
        let m = match mode {
            "datac0" => &DATAC0,
            "datac3" => &DATAC3,
            "datac4" => &DATAC4,
            "datac13" => &DATAC13,
            "datac14" => &DATAC14,
            _ => &DATAC1,
        };
        let mut rx = vec![(m.name, Rx::new(m, true), 0)];
        if !matches!(m.name, "datac13" | "datac14") {
            rx.push(("datac13", Rx::new(&DATAC13, true), 0));
        }
        FreeData { rx, rs: None, buf: vec![], sessions: HashMap::new(), out: vec![] }
    }

    /// One frame that passed its CRC: bytes without the CRC.
    fn frame(&mut self, mode: &str, p: &[u8], snr_db: f32, foff_hz: f32) {
        if p.is_empty() {
            return;
        }
        // demodulator: DATAC14 (signalling_ack) carries burst ACKs without their type byte
        let (t, b) = if mode == "datac14" && p[0] != 35 { (21, p) } else { (p[0], &p[1..]) };
        let mut f = fields(t, b);
        f.insert("mode".into(), mode.to_uppercase().into());
        f.insert("snr_db".into(), ((snr_db * 10.0).round() / 10.0).into());
        f.insert("foff_hz".into(), ((foff_hz * 10.0).round() / 10.0).into());
        let sid = f.get("session_id").and_then(Value::as_u64).map(|v| v as u8);
        let key = f.get("origin").and_then(Value::as_str).map(String::from).or(sid.map(|s| format!("session {s}"))).unwrap_or_else(|| type_name(t).into());
        let get = |k: &str| f.get(k).and_then(Value::as_u64).unwrap_or(0);
        match (t, sid) {
            (12, Some(s)) => self.sessions.entry(s).or_default().origin = f.get("origin").and_then(Value::as_str).map(String::from),
            (14, Some(s)) => {
                let total = get("total_length") as usize;
                let e = self.sessions.entry(s).or_default();
                if total <= MAX_TRANSFER && (e.total != total || e.crc != f["total_crc"]) {
                    (e.total, e.crc, e.kind, e.data) = (total, f["total_crc"].as_str().unwrap_or("").into(), get("type") as u8, vec![]);
                }
            }
            (20, Some(s)) => {
                let off = get("offset") as usize;
                let data = b.get(6..).unwrap_or(&[]);
                if let Some(e) = self.sessions.get_mut(&s) {
                    // arq_session_irs.process_incoming_data: data from `offset`, cut at the announced length
                    if e.total > 0 && off <= e.data.len() && off < e.total {
                        e.data.truncate(off);
                        e.data.extend_from_slice(&data[..data.len().min(e.total - off)]);
                    }
                    if e.total > 0 && e.data.len() == e.total {
                        let e = self.sessions.remove(&s).unwrap_or_default();
                        self.transfer(s, e);
                    }
                }
            }
            (10, Some(s)) => {
                self.sessions.remove(&s);
            }
            _ => {}
        }
        self.out.push(("out".into(), json!({ "schema": "freedata.frame", "key": key, "ttl_s": TTL_S, "fields": f })));
    }

    /// A complete transfer: checked against its CRC32, then by session type (arq_data_type_handler).
    fn transfer(&mut self, sid: u8, s: Session) {
        let crc_ok = format!("{:08x}", crc32(&s.data)) == s.crc;
        let from = s.origin.clone().unwrap_or_default();
        let kind = match s.kind {
            0 => "raw",
            10 => "raw_lzma",
            11 => "raw_gzip",
            20 => "p2pmsg_zlib",
            30 => "p2p_connection",
            _ => "unknown",
        };
        let fields = json!({ "session_id": sid, "origin": from, "type": kind, "bytes": s.data.len(), "crc_ok": crc_ok });
        self.out.push(("out".into(), json!({ "schema": "freedata.transfer", "key": format!("session {sid}"), "ttl_s": TTL_S, "fields": fields.clone() })));
        if !crc_ok {
            return;
        }
        let name = format!("freedata-{}-{sid}", if from.is_empty() { "unknown" } else { &from });
        let file = |name: String, mime: &str, d: &[u8], f: &Value| ("file".to_string(), json!({ "name": name, "mime": mime, "bytes": hex(d), "fields": f }));
        match s.kind {
            20 => {
                let Some(m) = inflate(&s.data, MAX_TRANSFER).and_then(|d| serde_json::from_slice::<Value>(&d).ok()) else {
                    self.out.push(file(format!("{name}.zlib"), "application/octet-stream", &s.data, &fields));
                    return;
                };
                let att = m["attachments"].as_array().cloned().unwrap_or_default();
                let names: Vec<Value> = att.iter().map(|a| a["name"].clone()).collect();
                let f = json!({ "id": m["id"], "origin": m["origin"], "destination": m["destination"], "body": m["body"], "attachments": names });
                self.out.push(("out".into(), json!({ "schema": "freedata.msg", "key": m["id"], "ttl_s": TTL_S, "fields": f })));
                for a in att {
                    let mime = a["mime_type"].as_str().or(a["type"].as_str()).unwrap_or("application/octet-stream");
                    if let Some(d) = a["data"].as_str().and_then(base64) {
                        let n = a["name"].as_str().unwrap_or("attachment").to_string();
                        self.out.push(file(n, mime, &d, &json!({ "message": m["id"], "origin": m["origin"] })));
                    }
                }
            }
            11 => match gunzip(&s.data) {
                Some(d) => self.out.push(file(format!("{name}.bin"), "application/octet-stream", &d, &fields)),
                None => self.out.push(file(format!("{name}.gz"), "application/gzip", &s.data, &fields)),
            },
            10 => self.out.push(file(format!("{name}.xz"), "application/x-xz", &s.data, &fields)),
            _ => self.out.push(file(format!("{name}.bin"), "application/octet-stream", &s.data, &fields)),
        }
    }
}

impl Node for FreeData {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate < 4000.0 {
            return;
        }
        if self.rs.as_ref().is_none_or(|r| r.rate != meta.rate) {
            self.rs = Some(Resampler::new(meta.rate, FS, 3800.0));
        }
        let x: Vec<f32> = x.iter().map(|&v| if v.is_finite() { v.clamp(-1e3, 1e3) } else { 0.0 }).collect();
        self.rs.as_mut().unwrap().run(&x, &mut self.buf);
        let mut frames = vec![];
        for (mode, rx, at) in self.rx.iter_mut() {
            while self.buf.len() - *at >= rx.nin() {
                let n = rx.nin();
                let c: Vec<C> = self.buf[*at..*at + n].iter().map(|&v| C::new(v as f64, 0.0)).collect();
                *at += n;
                if let Some(p) = rx.step(&c).filter(|p| p.ok) {
                    let b = pack(&p.bits);
                    frames.push((*mode, b[..b.len() - 2].to_vec(), p.snr_db, p.foff_hz));
                }
            }
        }
        let used = self.rx.iter().map(|r| r.2).min().unwrap_or(0);
        self.buf.drain(..used);
        self.rx.iter_mut().for_each(|r| r.2 -= used);
        for (mode, b, snr, foff) in frames {
            self.frame(mode, &b, snr as f32, foff as f32);
        }
    }

    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }

    fn param(&mut self, id: &str, v: &Value) {
        if id == "mode" {
            *self = FreeData::new(v.as_str().unwrap_or("datac1"));
        }
    }
}

fn base64(s: &str) -> Option<Vec<u8>> {
    let (mut out, mut acc, mut n) = (vec![], 0u32, 0);
    for c in s.bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' | b'-' => 62,
            b'/' | b'_' => 63,
            b'=' | b'\n' | b'\r' | b' ' => continue,
            _ => return None,
        };
        acc = acc << 6 | v as u32;
        n += 6;
        if n >= 8 {
            n -= 8;
            out.push((acc >> n) as u8);
        }
    }
    Some(out)
}

/// gzip (RFC 1952) member: header, then raw DEFLATE.
fn gunzip(d: &[u8]) -> Option<Vec<u8>> {
    if d.len() < 18 || d[..3] != [0x1f, 0x8b, 8] {
        return None;
    }
    let flg = d[3];
    let mut p = 10;
    if flg & 4 != 0 {
        p += 2 + u16::from_le_bytes([*d.get(p)?, *d.get(p + 1)?]) as usize;
    }
    for bit in [8, 16] {
        if flg & bit != 0 {
            p += d.get(p..)?.iter().position(|&c| c == 0)? + 1;
        }
    }
    if flg & 2 != 0 {
        p += 2;
    }
    inflate(d.get(p..)?, MAX_TRANSFER)
}

/// Raw DEFLATE (RFC 1951), written for this pack: stored, fixed and dynamic Huffman blocks. None when malformed or
/// over `max` bytes.
fn inflate(d: &[u8], max: usize) -> Option<Vec<u8>> {
    struct Bits<'a> {
        d: &'a [u8],
        p: usize,
        b: u32,
        n: u32,
    }
    impl Bits<'_> {
        fn get(&mut self, k: u32) -> Option<u32> {
            while self.n < k {
                self.b |= (*self.d.get(self.p)? as u32) << self.n;
                self.p += 1;
                self.n += 8;
            }
            let v = self.b & ((1u32 << k) - 1);
            self.b >>= k;
            self.n -= k;
            Some(v)
        }
    }
    /// Canonical Huffman code: codes per length, symbols in code order.
    struct Huff {
        count: [u16; 16],
        sym: Vec<u16>,
    }
    fn huff(lens: &[u8]) -> Huff {
        let mut count = [0u16; 16];
        lens.iter().for_each(|&l| count[l as usize] += 1);
        count[0] = 0;
        let mut sym = vec![];
        for l in 1..16 {
            sym.extend((0..lens.len()).filter(|&s| lens[s] as usize == l).map(|s| s as u16));
        }
        Huff { count, sym }
    }
    fn decode(bits: &mut Bits, h: &Huff) -> Option<u16> {
        let (mut code, mut first, mut index) = (0i32, 0i32, 0i32);
        for len in 1..16 {
            code |= bits.get(1)? as i32;
            let count = h.count[len] as i32;
            if code - first < count {
                return h.sym.get((index + code - first) as usize).copied();
            }
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        None
    }
    const LBASE: [u16; 29] = [3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258];
    const LEXT: [u8; 29] = [0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0];
    const DBASE: [u16; 30] = [1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577];
    const DEXT: [u8; 30] = [0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13];
    const ORDER: [usize; 19] = [16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15];
    let mut bits = Bits { d, p: 0, b: 0, n: 0 };
    let mut out: Vec<u8> = vec![];
    loop {
        let last = bits.get(1)?;
        match bits.get(2)? {
            0 => {
                (bits.b, bits.n) = (0, 0);
                let p = bits.p;
                let len = u16::from_le_bytes([*d.get(p)?, *d.get(p + 1)?]) as usize;
                out.extend_from_slice(d.get(p + 4..p + 4 + len)?);
                bits.p = p + 4 + len;
            }
            t @ (1 | 2) => {
                let (lit, dist) = if t == 1 {
                    let mut l = [8u8; 288];
                    l[144..256].fill(9);
                    l[256..280].fill(7);
                    (huff(&l), huff(&[5; 30]))
                } else {
                    let nlen = bits.get(5)? as usize + 257;
                    let ndist = bits.get(5)? as usize + 1;
                    let ncode = bits.get(4)? as usize + 4;
                    let mut cl = [0u8; 19];
                    for &o in &ORDER[..ncode] {
                        cl[o] = bits.get(3)? as u8;
                    }
                    let ch = huff(&cl);
                    let mut lens = vec![];
                    while lens.len() < nlen + ndist {
                        let s = decode(&mut bits, &ch)?;
                        let (v, rep) = match s {
                            0..=15 => (s as u8, 1),
                            16 => (*lens.last()?, 3 + bits.get(2)?),
                            17 => (0, 3 + bits.get(3)?),
                            _ => (0, 11 + bits.get(7)?),
                        };
                        lens.extend(std::iter::repeat_n(v, rep as usize));
                    }
                    if lens.len() > nlen + ndist {
                        return None;
                    }
                    (huff(&lens[..nlen]), huff(&lens[nlen..]))
                };
                loop {
                    let s = decode(&mut bits, &lit)? as usize;
                    if s < 256 {
                        out.push(s as u8);
                    } else if s == 256 {
                        break;
                    } else {
                        let i = s - 257;
                        let len = *LBASE.get(i)? as usize + bits.get(*LEXT.get(i)? as u32)? as usize;
                        let j = decode(&mut bits, &dist)? as usize;
                        let dd = *DBASE.get(j)? as usize + bits.get(*DEXT.get(j)? as u32)? as usize;
                        if dd > out.len() {
                            return None;
                        }
                        for _ in 0..len {
                            out.push(out[out.len() - dd]);
                        }
                    }
                    if out.len() > max {
                        return None;
                    }
                }
            }
            _ => return None,
        }
        if out.len() > max {
            return None;
        }
        if last == 1 {
            return Some(out);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::codec2::ofdm::tests::channel;
    use crate::nodes::codec2::ofdm::tx_packet;
    use crate::nodes::codec2::{crc16, ofdm::Mode};

    fn unhex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    // Python 3's zlib (raw deflate, level 6, Z_FILTERED, as arq_data_type_handler.prepare_p2pmsg_zlib) of
    // json.dumps of a P2P message with one attachment, "hello file\n" as hi.txt.
    const P2P: &str = "4dcc4d0ac2301006d0ab0cdfd654a75da80cb8f00f45dc88e24291126db4813611330b45bcbb2bc103bcf786af2084d9aa586f332ee7e37c3c99665c165cf4b3bcc878b0cb599885b9c32ccc3084f8f0371ffe1c0ca172497db0ea6380107e130ce11cab1784b0744d13e9fa882d69ed485d52188255b597ba754113848e6f04db3a08a1f65d7d2a0c415f770721a87b6aefde581f600895550b21d8c53e9d17c3dba16dd2611347f89c3e5f";

    #[test]
    fn inflate_gunzip_base64_crc32() {
        // dynamic block (Python zlib, level 9): 40 lines of text
        let dynamic = "add6cb0dc2400c45d13d55b80016d8e6bf8b84a880068ce2904813122523a57d440fb781bbf2d17319be2907993a09792e998fe6d548cdb54a3794dccb36d45ed6694cd9a6a55d65c939a3667b9728731ff2ce1af289710c69b3d4d8957f50e9a0d141a783473a78a283673a78a183573a78c30f9ba7825b511c8be25a14e7a2b817c5c1282e4671328a9b31dc8cf1fb829b31dc8ce1660c3763b819c3cd186ec670338e9b71dc8cf34f196ec671338e9b71dc8ce3661c37e3a4991f";
        let text: String = (0..40).map(|i| format!("line {i} of a FreeDATA test file, with some words repeated: alpha beta gamma delta\n")).collect();
        assert_eq!(inflate(&unhex(dynamic), 1 << 20).unwrap(), text.as_bytes());
        assert_eq!(inflate(&unhex("011d00e2ff73746f72656420626c6f636b2062797465732030313233343536373839"), 100).unwrap(), b"stored block bytes 0123456789");
        assert_eq!(gunzip(&unhex("1f8b08000000000002ff4bafca2c502848acccc94f4ce10200ec4dc2d70d000000")).unwrap(), b"gzip payload\n");
        let m: Value = serde_json::from_slice(&inflate(&unhex(P2P), 1 << 20).unwrap()).unwrap();
        assert_eq!(m["body"], "Hello from the test");
        assert_eq!(base64(m["attachments"][0]["data"].as_str().unwrap()).unwrap(), b"hello file\n");
        assert_eq!(format!("{:08x}", crc32(&unhex(P2P))), "aa01a714");
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        // garbage never panics
        let mut rng = crate::dsp::Rng(1);
        for _ in 0..2000 {
            let g: Vec<u8> = (0..64).map(|_| (rng.next() * 256.0) as u8).collect();
            let _ = inflate(&g, 1 << 16);
            let _ = gunzip(&g);
        }
    }

    #[test]
    fn fields_follow_the_templates() {
        // helpers.encode_call("DJ2LS" + chr(3)) and encode_grid("JN48EW") worked by hand
        let call = |c: &str, ssid: u64| -> Vec<u8> {
            let mut w = 0u64;
            for ch in c.bytes() {
                w = w << 6 | (ch - 48) as u64;
            }
            w = w << 6 | ssid;
            w.to_be_bytes()[2..].to_vec()
        };
        assert_eq!(callsign(&call("DJ2LS", 3)), "DJ2LS-3");
        let g = (((b'J' - 65) as u32 * 18 + (b'N' - 65) as u32) << 21) | (48 << 12) | (((b'E' - 65) as u32) << 5) | (b'W' - 65) as u32;
        assert_eq!(grid(&g.to_be_bytes()), "JN48EW");
        let mut b = call("EA1ABC", 0);
        b.extend(g.to_be_bytes());
        let f = fields(200, &b);
        assert_eq!((f["frame_type"].as_str(), f["origin"].as_str(), f["gridsquare"].as_str()), (Some("CQ"), Some("EA1ABC-0"), Some("JN48EW")));
        let f = fields(21, &[7, 2, 0b101]);
        assert_eq!((f["session_id"].as_u64(), f["flag"]["FINAL"].as_bool(), f["flag"]["CHECKSUM"].as_bool()), (Some(7), Some(true), Some(true)));
    }

    /// A whole P2P message transfer over the air (DATAC13 session frames, DATAC4 bursts) with noise and offset: the
    /// node gives every frame, the message and its attachment.
    #[test]
    fn a_transfer_heard_becomes_a_message_and_a_file() {
        let burst = |mode: &'static Mode, frame: &[u8]| -> Vec<C> {
            let nb = Rx::new(mode, true).data_bits() / 8;
            let mut b = frame.to_vec();
            b.resize(nb - 2, 0);
            b.extend(crc16(&b).to_be_bytes());
            let bits: Vec<u8> = b.iter().flat_map(|x| (0..8).rev().map(move |i| (x >> i) & 1)).collect();
            let mut s = tx_packet(mode, &bits, &[]);
            s.extend(vec![C::default(); 2000]);
            s
        };
        let data = unhex(P2P);
        let sid = 42u8;
        let mut call = 0u64;
        for ch in "DJ2LS".bytes() {
            call = call << 6 | (ch - 48) as u64;
        }
        let origin = (call << 6).to_be_bytes()[2..].to_vec();
        let mut sig = vec![];
        let mut open = vec![12, 0xaa, 0xbb, 0xcc];
        open.extend(&origin);
        open.extend([sid, 0, 0, 1]);
        sig.extend(burst(&DATAC13, &open));
        let mut info = vec![14, sid];
        info.extend((data.len() as u32).to_be_bytes());
        info.extend(crc32(&data).to_be_bytes());
        info.extend([50, 0, 20]);
        sig.extend(burst(&DATAC13, &info));
        let per = DATAC4_PAYLOAD - 7;
        for (i, c) in data.chunks(per).enumerate() {
            let mut f = vec![20, sid, 0];
            f.extend(((i * per) as u32).to_be_bytes());
            f.extend(c);
            sig.extend(burst(&DATAC4, &f));
        }
        let x = channel(&sig, -9.0, 0.1, 30.0, 10.0, 4);
        let mut node = FreeData::new("datac4");
        let mut recs = vec![];
        for b in x.chunks(1000) {
            node.push("in", b, Meta { rate: 8000.0, center: 0.0 });
            recs.extend(node.take());
        }
        let frames = recs.iter().filter(|r| r.1["schema"] == "freedata.frame").count();
        assert_eq!(frames, 2 + data.len().div_ceil(per));
        let msg = recs.iter().find(|r| r.1["schema"] == "freedata.msg").expect("message");
        assert_eq!(msg.1["fields"]["body"], "Hello from the test");
        assert_eq!(msg.1["fields"]["origin"], "DJ2LS-0");
        let file = recs.iter().find(|r| r.0 == "file").expect("file");
        assert_eq!((file.1["name"].as_str(), file.1["mime"].as_str(), file.1["bytes"].as_str()), (Some("hi.txt"), Some("text/plain"), Some(hex(b"hello file\n").as_str())));
    }

    /// DATAC4 carries 448 data bits: 56 bytes, 54 without the CRC.
    const DATAC4_PAYLOAD: usize = 54;

    #[test]
    fn every_mode_survives_noise() {
        let mut rng = crate::dsp::Rng(5);
        for mode in ["datac0", "datac1", "datac3", "datac4", "datac13", "datac14"] {
            let mut n = FreeData::new(mode);
            let x: Vec<f32> = (0..24000).map(|i| if i % 3000 < 1500 { 0.5 * rng.gauss() } else { (i as f32 * 0.37).sin() }).collect();
            n.push("in", &x, Meta { rate: 8000.0, center: 0.0 });
            n.take();
        }
    }
}
