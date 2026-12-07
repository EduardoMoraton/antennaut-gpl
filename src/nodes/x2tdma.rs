//! dec.x2tdma: Motorola X2-TDMA, a TDMA mode close to DMR. Metadata only: timeslot, colour code and burst type of the
//! data bursts, and the link control the voice superframes embed (format, manufacturer ID, talkgroup or target, source,
//! service options, algorithm ID). No voice is decoded (the "voice" port stays silent) and nothing is decrypted.
//!
//! Ported from DSD (the original "Digital Speech Decoder", as kept in DSD-FME, https://github.com/lwvmobile/dsd-fme):
//! src/x2tdma_data.c, src/x2tdma_voice.c and the X2TDMA sync patterns of include/dsd.h, under DSD's ISC licence:
//!   Copyright (C) 2010 DSD Author, GPG Key ID: 0x3F1D7FD0 (74EF 430D F7F2 0A48 FCE6 F630 FAA2 635D 3F1D 7FD0).
//!   Permission to use, copy, modify, and/or distribute this software for any purpose with or without fee is hereby
//!   granted, provided that the above copyright notice and this permission notice appear in all copies. THE SOFTWARE
//!   IS PROVIDED "AS IS" AND ISC DISCLAIMS ALL WARRANTIES WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES
//!   OF MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL ISC BE LIABLE FOR ANY SPECIAL, DIRECT, INDIRECT, OR
//!   CONSEQUENTIAL DAMAGES OR ANY DAMAGES WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION
//!   OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF
//!   THIS SOFTWARE.
//! The bursts are received with the DMR chain (dmr.rs, after SDRTrunk, GPL-3.0-or-later). DSD reads X2-TDMA inverted
//! by default (its inverted_x2tdma option), and so does this port. DSD has no FEC for X2-TDMA: a burst type or link control is
//! only reported once two bursts or superframes in a row of its slot carry the same. DSD collects the link control but leaves its decoding
//! commented out (processP25lcw); the fields here follow the P25 link control word it was meant for (TIA-102.AABF:
//! format 0 group voice, 3 unit to unit), which is not verified on air. The message indicator and key ID are not read.
use super::bits::Repeats;
use super::dmr::{Burst, Rx, Sync};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(X2::default()) };

const MANIFEST: &str = r#"{"kind": "dec.x2tdma", "v": 1, "family": "Operador", "category": "Decoder: Digital voice", "name": "X2-TDMA",
  "help": "Motorola X2-TDMA, a TDMA mode close to DMR: slots, colour code, burst types, talkgroup and source (metadata only)", "icon": "radio-tower", "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}], "outputs": [{"id": "out", "type": "messages"}, {"id": "voice", "type": "frames"}], "params": [],
  "requires": {"rate_min": 48000, "tx": "never"}, "cost": "light", "aliases": ["x2-tdma", "x2tdma", "motorola"]}"#;

/// X2TDMA_BS_DATA_SYNC and X2TDMA_MS_DATA_SYNC ('1' a positive symbol, '3' a negative one); the voice syncs are these
/// negated.
const SYNCS: [&str; 2] = ["331313111113131113331133", "313113333111111133333313"];

fn pattern(s: &str) -> [f32; 24] {
    let b = s.as_bytes();
    std::array::from_fn(|k| if b[k] == b'1' { 1.0 } else { -1.0 })
}

const BURSTS: [&str; 11] = ["pi_header", "voice_header", "terminator", "csbk", "mbc_header", "mbc", "data_header", "rate_1_2_data", "rate_3_4_data", "idle", "rate_1_data"];

/// Where processX2TDMAvoice puts the embedded field's bits of burst j (1–4): (dibit k, high bit?, field, index).
/// Fields: 0 lcformat, 1 mfid, 2 lcinfo, 3 algid.
fn place(j: usize) -> Vec<(usize, bool, u8, usize)> {
    let mut v = vec![];
    match j {
        1 => {
            for g in 0..4 {
                let k = 4 + 4 * g;
                v.extend([(k, true, 0, g), (k, false, 1, 3 + g), (k + 1, true, 2, 6 + g), (k + 1, false, 2, 16 + g), (k + 2, true, 2, 26 + g), (k + 2, false, 2, 36 + g), (k + 3, true, 2, 46 + g)]);
            }
        }
        2 => {
            for g in 0..4 {
                let k = 4 + 4 * g;
                v.extend([(k, true, 0, 4 + g), if g == 0 { (k, false, 1, 7) } else { (k, false, 2, g - 1) }]);
                v.extend([(k + 1, true, 2, 10 + g), (k + 1, false, 2, 20 + g), (k + 2, true, 2, 30 + g), (k + 2, false, 2, 40 + g), (k + 3, true, 2, 50 + g)]);
            }
        }
        3 => v.extend([(4, true, 3, 0), (4, false, 3, 1), (5, true, 3, 2), (5, false, 3, 3), (8, true, 3, 4), (8, false, 3, 5), (9, true, 3, 6), (9, false, 3, 7)]),
        4 => {
            for g in 0..2 {
                let k = 4 + 4 * g;
                v.extend([(k, true, 1, g), (k, false, 2, 3 + g), (k + 1, true, 2, 14 + g), (k + 1, false, 2, 24 + g), (k + 2, true, 2, 34 + g), (k + 2, false, 2, 44 + g), (k + 3, true, 2, 54 + g)]);
            }
            v.extend([(12, true, 1, 2), (12, false, 2, 5)]);
        }
        _ => {}
    }
    v
}

#[derive(Default, Clone, PartialEq)]
struct Lc {
    f: [Vec<u8>; 4],
    path: bool,
    alg: bool,
}

impl Lc {
    fn new() -> Self {
        Lc { f: [vec![0; 8], vec![0; 8], vec![0; 56], vec![0; 8]], path: false, alg: false }
    }
}

fn val(b: &[u8]) -> u64 {
    b.iter().fold(0, |v, &x| v << 1 | x as u64)
}

struct Slot {
    j: Option<usize>,
    lc: Lc,
    last: Option<Lc>,
    /// The previous data burst's colour code and type.
    data: Option<(u8, usize)>,
}

pub struct X2 {
    rx: Rx,
    bursts: Vec<Burst>,
    slots: [Slot; 2],
    last_ts: usize,
    seen: Repeats,
    hz: f64,
    out: Vec<(String, Value)>,
}

impl Default for X2 {
    fn default() -> Self {
        let slot = || Slot { j: None, lc: Lc::new(), last: None, data: None };
        X2 { rx: Rx::new(&SYNCS.map(pattern), true), bursts: vec![], slots: [slot(), slot()], last_ts: 1, seen: Repeats::new(2.0), hz: 0.0, out: vec![] }
    }
}

impl X2 {
    fn emit(&mut self, f: Value) {
        if !self.seen.fresh(f.to_string(), self.rx.t) {
            return;
        }
        let key = f["type"].clone();
        self.out.push(("out".into(), json!({ "schema": "x2tdma.msg", "key": key, "ttl_s": 60, "hz": self.hz, "fields": f })));
    }

    fn burst(&mut self, b: &Burst) {
        let hi = |k: usize| b.d[k] >> 1;
        let lo = |k: usize| b.d[k] & 1;
        // the CACH's third dibit, high bit, is the slot (x2tdma_data.c); on the flywheel the slots alternate
        let s = if b.sync == Sync::None { 1 - self.last_ts } else { hi(2) as usize };
        self.last_ts = s;
        let ms = matches!(b.sync, Sync::Data(1) | Sync::Voice(1));
        match b.sync {
            Sync::Data(_) => {
                self.slots[s].j = None;
                let cc = hi(61) << 2 | lo(61) << 1 | hi(62);
                let ty = (hi(63) << 3 | lo(63) << 2 | hi(64) << 1 | lo(64)) as usize;
                // no FEC: told when the slot's previous data burst read the same
                if self.slots[s].data.replace((cc, ty)) != Some((cc, ty)) {
                    return;
                }
                let mut f = json!({ "type": "burst", "ts": s + 1, "cc": cc, "burst": BURSTS.get(ty).copied().unwrap_or("unknown") });
                if ms {
                    f["inbound"] = json!(true);
                }
                self.emit(f);
            }
            Sync::Voice(_) => {
                let sl = &mut self.slots[s];
                (sl.j, sl.lc) = (Some(0), Lc::new());
            }
            Sync::None => {
                let Some(j) = self.slots[s].j.map(|j| j + 1) else { return };
                self.slots[s].j = (j < 5).then_some(j);
                let e = |k: usize| b.d[66 + k];
                let lc = &mut self.slots[s].lc;
                if j == 1 {
                    // eeei (low bit of dibit 1) and aiei (high bit of dibit 2) both 0: link control, else the MI
                    lc.path = e(1) & 1 == 0 && e(2) >> 1 == 0;
                }
                if j == 3 {
                    lc.alg = e(1) & 1 == 0;
                }
                for (k, h, fi, i) in place(j) {
                    if fi == 3 && i >= 4 && !lc.alg {
                        continue;
                    }
                    lc.f[fi as usize][i] = if h { e(k) >> 1 } else { e(k) & 1 };
                }
                if j == 4 {
                    self.superframe(s);
                }
            }
        }
    }

    /// A superframe's link control, told when the previous superframe of the slot carried the same.
    fn superframe(&mut self, s: usize) {
        let lc = self.slots[s].lc.clone();
        let same = self.slots[s].last.as_ref() == Some(&lc);
        self.slots[s].last = Some(lc.clone());
        if !lc.path || !same {
            return;
        }
        let (fmt, mfid, info) = (val(&lc.f[0]), val(&lc.f[1]), &lc.f[2]);
        let mut f = json!({ "type": "link_control", "ts": s + 1, "format": fmt, "mfid": mfid });
        let so = val(&info[0..8]);
        match fmt {
            0 => {
                f["talkgroup"] = json!(val(&info[16..32]));
                f["source"] = json!(val(&info[32..56]));
            }
            3 => {
                f["target"] = json!(val(&info[8..32]));
                f["source"] = json!(val(&info[32..56]));
            }
            _ => f["info"] = json!(format!("{:014X}", val(info))),
        }
        if matches!(fmt, 0 | 3) {
            f["emergency"] = json!(so & 0x80 != 0);
            f["encrypted"] = json!(so & 0x40 != 0);
        }
        if lc.alg {
            f["algorithm"] = json!(val(&lc.f[3]));
        }
        self.emit(f);
    }
}

impl Node for X2 {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        self.hz = meta.center;
        let mut bursts = std::mem::take(&mut self.bursts);
        bursts.clear();
        self.rx.push(x, meta, &mut bursts);
        for b in &bursts {
            self.burst(b);
        }
        self.bursts = bursts;
    }
    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::super::dmr::tx::fsk4;
    use super::*;

    /// DSD's dibits ('1' → 0/1, '3' → 2/3) of a sync string, negated for a voice sync.
    fn sync_dibits(s: &str, voice: bool) -> Vec<u8> {
        s.bytes().map(|c| if (c == b'1') != voice { 1 } else { 3 }).collect()
    }

    /// One burst: CACH with the slot bit, the slot type before the sync, the sync or embedded field.
    fn burst(ts: usize, sync: Option<Vec<u8>>, cc: u8, ty: u8, emb: &[u8; 24], rng: &mut crate::dsp::Rng) -> Vec<u8> {
        let mut d: Vec<u8> = (0..144).map(|_| (rng.next() * 4.0) as u8 & 3).collect();
        d[2] = (ts as u8) << 1 | (d[2] & 1);
        d[61] = (cc >> 2 & 1) << 1 | (cc >> 1 & 1);
        d[62] = (cc & 1) << 1;
        d[63] = ty >> 2;
        d[64] = ty & 3;
        d[66..90].copy_from_slice(&sync.unwrap_or(emb.to_vec()));
        d
    }

    #[test]
    fn link_control_and_burst_types_from_the_air() {
        // group call: format 0, MFID 0x10, service options 0x40, talkgroup 0x1234, source 0xABCDE; algorithm 0x84
        let mut lc = Lc::new();
        lc.f[0] = vec![0; 8];
        lc.f[1] = (0..8).map(|i| (0x10u8 >> (7 - i)) & 1).collect();
        let info: u64 = 0x40 << 48 | 0x1234 << 24 | 0xABCDE;
        lc.f[2] = (0..56).map(|i| (info >> (55 - i) & 1) as u8).collect();
        lc.f[3] = (0..8).map(|i| (0x84u8 >> (7 - i)) & 1).collect();
        let mut emb = [[0u8; 24]; 6];
        for (j, e) in emb.iter_mut().enumerate().skip(1).take(4) {
            for (k, h, fi, i) in place(j) {
                let bit = lc.f[fi as usize][i];
                e[k] |= if h { bit << 1 } else { bit };
            }
        }
        let mut rng = crate::dsp::Rng(31);
        let mut d = vec![];
        // slot 1 (index 0): data bursts (CSBK, cc 5); slot 2 (index 1): three voice superframes
        for _ in 0..3 {
            for j in 0..6 {
                d.extend(burst(0, Some(sync_dibits(SYNCS[0], false)), 5, 3, &[0; 24], &mut rng));
                let sync = (j == 0).then(|| sync_dibits(SYNCS[0], true));
                d.extend(burst(1, sync, 0, 0, &emb[j], &mut rng));
            }
        }
        // X2-TDMA is read inverted (DSD's default): the transmitter sends it so
        let iq = fsk4(&d, 96000.0, 1500.0, 200.0, 0.15, true);
        let mut n = X2::default();
        let mut out = vec![];
        for b in iq.chunks(6000) {
            n.push("in", b, Meta { rate: 96000.0, center: 460e6 });
            out.extend(n.take().into_iter().map(|r| r.1["fields"].clone()));
        }
        let lcs: Vec<&Value> = out.iter().filter(|f| f["type"] == "link_control").collect();
        assert_eq!(lcs.len(), 1, "{out:?}");
        let f = lcs[0];
        assert_eq!((f["ts"].as_u64(), f["mfid"].as_u64(), f["talkgroup"].as_u64(), f["source"].as_u64()), (Some(2), Some(0x10), Some(0x1234), Some(0xABCDE)));
        assert_eq!((f["encrypted"].as_bool(), f["algorithm"].as_u64()), (Some(true), Some(0x84)));
        let b: Vec<&Value> = out.iter().filter(|f| f["type"] == "burst").collect();
        assert_eq!(b[0], &json!({ "type": "burst", "ts": 1, "cc": 5, "burst": "csbk" }));
    }
}
