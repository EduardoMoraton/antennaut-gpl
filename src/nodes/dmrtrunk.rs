//! dec.capplus, dec.connectplus, dec.capmax, dec.hytera_xpt: DMR trunking (Motorola Capacity Plus / Linked Capacity
//! Plus, Connect Plus, Capacity Max; Hytera XPT) from a repeater's outbound bursts, metadata only: sites, networks, rest
//! and control channels, grants and active talkgroups, radio IDs, call options with their encryption flag. No voice is
//! decoded, nothing is decrypted and no key is handled.
//!
//! Ported from SDRTrunk (https://github.com/DSheirer/sdrtrunk), src/main/java/io/github/dsheirer/module/decode/dmr/:
//! message/data/csbk/CSBKMessage.java, CSBKMessageFactory.java, Opcode.java, message/type/Vendor.java,
//! SystemIdentityCode.java, ServiceOptions.java, channel/DMRLsn.java; csbk/standard/Aloha.java, Clear.java,
//! MoveTSCC.java, Preamble.java, grant/ChannelGrant.java, TalkgroupVoiceChannelGrant.java,
//! PrivateVoiceChannelGrant.java; csbk/motorola/CapacityPlusSiteStatus.java, CapacityPlusNeighbors.java,
//! CapacityPlusPreamble.java, SegmentIndicator.java, ConnectPlusNeighborReport.java, ConnectPlusVoiceChannelUser.java,
//! ConnectPlusDataChannelGrant.java, ConnectPlusTerminateChannelGrant.java, ConnectPlusRegistrationResponse.java,
//! ConnectPlusTalkgroupAffiliation.java, CapacityMaxAloha.java, CapacityMaxOpenModeVoiceChannelUpdate.java,
//! CapacityMaxAdvantageModeVoiceChannelUpdate.java; csbk/hytera/HyteraXPTSiteState.java, HyteraXPTAdjacentSites.java,
//! HyteraXPTPreamble.java, HyteraAloha.java, HyteraTrafficChannelTalkerStatus.java; message/data/lc/LCOpcode.java,
//! lc/full/FullLCMessage.java, lc/full/motorola/MotorolaGroupVoiceChannelUser.java,
//! CapacityPlusWideAreaVoiceChannelUser.java, CapacityPlusEncryptedVoiceChannelUser.java,
//! CapacityMaxVoiceChannelUser.java, lc/full/hytera/HyteraXptChannelGrant.java; lc/shorty/ShortLCMessage.java,
//! CapacityPlusRestChannel.java, ConnectPlusControlChannel.java, ConnectPlusTrafficChannel.java, HyteraXPTChannel.java,
//! ControlChannelSystemParameters.java; message/data/header/DataHeader.java, ProprietaryDataHeader.java.
//!
//!   Copyright (C) 2014-2025 Dennis Sheirer. This program is free software: you can redistribute it and/or modify it
//!   under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3
//!   of the License, or (at your option) any later version.
//!
//! Each kind reports the standard ETSI messages and its own vendor's; other vendors' CSBKs come raw. Not ported:
//! channel → frequency (SDRTrunk asks the user for each LSN's frequencies; here channels stay numbers), multi-block
//! (MBC) continuation blocks with absolute channel frequencies, Cap+ site status continuation segments, talker alias,
//! GPS, the PI header and data blocks, and SDRTrunk's opcodes that it leaves undecoded (those come raw). Data header
//! fields other than DPF/SAP/vendor follow ETSI TS 102 361-1 (SDRTrunk's OctetDataHeader was not read). Network and site
//! numbers are the raw fields (no +1).
use super::bits::Repeats;
use super::dmr::{self, u, Burst, Rx, Slc, Sync};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Sys {
    CapPlus,
    ConPlus,
    CapMax,
    Hytera,
}

pub const KIND_CAPPLUS: Kind = Kind { manifest: CAPPLUS, make: |_| Box::new(Trunk::new(Sys::CapPlus)) };
pub const KIND_CONNECTPLUS: Kind = Kind { manifest: CONNECTPLUS, make: |_| Box::new(Trunk::new(Sys::ConPlus)) };
pub const KIND_CAPMAX: Kind = Kind { manifest: CAPMAX, make: |_| Box::new(Trunk::new(Sys::CapMax)) };
pub const KIND_HYTERA_XPT: Kind = Kind { manifest: HYTERA_XPT, make: |_| Box::new(Trunk::new(Sys::Hytera)) };

const CAPPLUS: &str = r#"{"kind": "dec.capplus", "v": 1, "family": "Operador", "category": "Decoder: Trunking", "name": "Capacity Plus / Linked Capacity Plus",
  "help": "Motorola Capacity Plus and Linked Capacity Plus over DMR: rest channel, site, neighbours, active talkgroups (metadata only)", "icon": "network", "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}], "outputs": [{"id": "out", "type": "messages"}], "params": [],
  "requires": {"rate_min": 48000, "tx": "never"}, "cost": "light", "aliases": ["capacity plus", "linked capacity plus", "lcp", "mototrbo", "dmr"]}"#;
const CONNECTPLUS: &str = r#"{"kind": "dec.connectplus", "v": 1, "family": "Operador", "category": "Decoder: Trunking", "name": "Connect Plus",
  "help": "Motorola Connect Plus over DMR: network, site, neighbours, grants, affiliations (metadata only)", "icon": "network", "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}], "outputs": [{"id": "out", "type": "messages"}], "params": [],
  "requires": {"rate_min": 48000, "tx": "never"}, "cost": "light", "aliases": ["connect plus", "mototrbo", "dmr"]}"#;
const CAPMAX: &str = r#"{"kind": "dec.capmax", "v": 1, "family": "Operador", "category": "Decoder: Trunking", "name": "Capacity Max",
  "help": "Motorola Capacity Max over DMR Tier III: network, site, grants, channel updates (metadata only)", "icon": "network", "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}], "outputs": [{"id": "out", "type": "messages"}], "params": [],
  "requires": {"rate_min": 48000, "tx": "never"}, "cost": "light", "aliases": ["capacity max", "mototrbo", "dmr tier iii"]}"#;
const HYTERA_XPT: &str = r#"{"kind": "dec.hytera_xpt", "v": 1, "family": "Operador", "category": "Decoder: Trunking", "name": "Hytera XPT",
  "help": "Hytera XPT over DMR: free repeater, site state, neighbours, grants (metadata only)", "icon": "network", "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}], "outputs": [{"id": "out", "type": "messages"}], "params": [],
  "requires": {"rate_min": 48000, "tx": "never"}, "cost": "light", "aliases": ["xpt", "hytera", "dmr"]}"#;

/// A logical slot number 1–16 → its repeater (LCN) and timeslot (DMRLsn); 0 → null.
fn lsn(l: u64) -> Value {
    if l == 0 {
        return Value::Null;
    }
    json!({ "lsn": l, "lcn": (l - 1) / 2 + 1, "chan_ts": (l - 1) % 2 + 1 })
}

/// SystemIdentityCode at `o`: model (2 bits), then network and site sharing 12 bits by model, then PAR if `par`.
fn sic(f: &mut Value, b: &[u8], o: usize, par: bool) {
    let (nb, name) = [(9, "tiny"), (7, "small"), (4, "large"), (2, "huge")][u(b, o, 2) as usize];
    f["model"] = json!(name);
    f["network"] = json!(u(b, o + 2, nb));
    f["site"] = json!(u(b, o + 2 + nb, 12 - nb));
    if par {
        f["par"] = json!(u(b, o + 14, 2));
    }
}

/// An address that is a talkgroup or a radio, by a flag.
fn to(f: &mut Value, group: bool, v: u64) {
    f[if group { "talkgroup" } else { "target" }] = json!(v);
}

fn owner(fid: u64, op: u64) -> Option<Sys> {
    match fid {
        0x10 if matches!(op, 25 | 33 | 34) => Some(Sys::CapMax),
        0x10 => Some(Sys::CapPlus),
        0x06 => Some(Sys::ConPlus),
        0x08 | 0x68 => Some(Sys::Hytera),
        _ => None,
    }
}

/// Opcode.java's names for the CSBKs that come raw.
fn csbk_name(fid: u64, op: u64) -> Option<&'static str> {
    Some(match (fid, op) {
        (0, 3) => "feature_not_supported",
        (0, 4) => "unit_to_unit_voice_request",
        (0, 5) => "unit_to_unit_voice_response",
        (0, 7) => "channel_timing",
        (0, 26) | (0, 36) => "udt_outbound_header",
        (0, 27) | (0, 37) => "udt_inbound_header",
        (0, 28) => "ahoy",
        (0, 30) => "activation",
        (0, 31) => "random_access_request",
        (0, 32..=35) => "acknowledge",
        (0, 38) => "negative_acknowledge",
        (0, 42) => "maintenance",
        (0, 47) => "protect",
        (0x06, 17) => "registration_request",
        (0x06, 28) | (0x10, 41) => "data_revert_window_announcement",
        (0x06, 29) | (0x10, 42) => "data_revert_window_grant",
        (0x10, 31) => "call_alert",
        (0x10, 32) => "call_alert_ack",
        (0x08, 32) | (0x68, 32) => "acknowledge",
        (0x08, 40) | (0x68, 40) => "announcement",
        _ => return None,
    })
}

/// A CSBK's (or MBC header's) first 80 bits → (its vendor, if one of the four, and its fields).
pub fn csbk(b: &[u8]) -> (Option<Sys>, Value) {
    let (op, fid) = (u(b, 2, 6), u(b, 8, 8));
    let r = |a: usize, n: usize| u(b, a, n);
    let mut f = match (fid, op) {
        (0 | 0x10 | 0x68, 25) => {
            let mut f = json!({ "type": "aloha", "net_connected": b[23] == 1, "registration": b[35] == 1, "mask": r(24, 5) });
            sic(&mut f, b, 40, true);
            if r(56, 24) != 0 {
                f["target"] = json!(r(56, 24));
            }
            f
        }
        (0, 46) => {
            let mut f = json!({ "type": "clear", "lpcn": r(16, 12), "source": r(56, 24) });
            to(&mut f, b[31] == 1, r(32, 24));
            f
        }
        (0, 48..=56) => {
            let name = ["private_voice_grant", "talkgroup_voice_grant", "broadcast_voice_grant", "private_data_grant", "talkgroup_data_grant", "duplex_private_voice_grant", "duplex_private_data_grant", "private_data_grant", "talkgroup_data_grant"][op as usize - 48];
            let mut f = json!({ "type": name, "lpcn": r(16, 12), "chan_ts": r(28, 1) + 1, "source": r(56, 24) });
            to(&mut f, matches!(op, 49 | 50 | 52 | 56), r(32, 24));
            if matches!(op, 48 | 49 | 50 | 53) {
                f["emergency"] = json!(b[30] == 1);
            }
            f
        }
        (0, 57) => {
            let mut f = json!({ "type": "move_tscc", "lpcn": r(44, 12), "mask": r(25, 5) });
            if r(56, 24) != 0 {
                f["target"] = json!(r(56, 24));
            }
            f
        }
        (0, 61) | (0x68, 61) => {
            let mut f = json!({ "type": "preamble", "data": b[16] == 1, "blocks": r(24, 8) });
            if fid == 0 {
                to(&mut f, b[17] == 1, r(32, 24));
                f["source"] = json!(r(56, 24));
            } else {
                to(&mut f, b[17] == 1, r(40, 16));
                f["source"] = json!(r(64, 16));
                f["free_repeater"] = json!(r(32, 4));
                if r(36, 4) > 0 {
                    f["priority_repeater"] = json!(r(36, 4));
                    f["priority_hash"] = json!(format!("{:02X}", r(56, 8)));
                }
            }
            f
        }
        (0, 40) => json!({ "type": "announcement", "kind": r(16, 5) }),
        (0x10, 33) => {
            // SDRTrunk's TALKGROUP_TS2 lists 56–61, 63, 64, 64, 65–79 (a slip): read here as 56–79
            let ups: Vec<Value> = [(r(32, 24), 1), (r(56, 24), 2)].iter().filter(|(tg, _)| *tg > 0).map(|&(tg, ts)| json!({ "lcn": r(16, 12), "chan_ts": ts, "talkgroup": tg })).collect();
            json!({ "type": "channel_update", "mode": "open", "updates": ups })
        }
        (0x10, 34) => {
            let ups: Vec<Value> = [(16, 28, 1), (16, 38, 2), (48, 60, 1), (48, 70, 2)].iter().filter(|&&(_, t, _)| r(t, 10) > 0).map(|&(c, t, ts)| json!({ "lcn": r(c, 12), "chan_ts": ts, "talkgroup": r(t, 10) })).collect();
            json!({ "type": "channel_update", "mode": "advantage", "updates": ups })
        }
        (0x10, 59) => {
            let n = r(29, 3).min(6) as usize;
            let nb: Vec<Value> = (0..n).map(|i| json!({ "site": r(32 + 8 * i, 4), "rest_lsn": r(36 + 8 * i, 4) })).collect();
            json!({ "type": "neighbors", "site": r(25, 4), "rest": lsn(r(19, 5)), "beacon": if b[24] == 1 { "async" } else { "periodic" }, "neighbors": nb })
        }
        (0x10, 61) => {
            let mut f = json!({ "type": "preamble", "data": b[16] == 1, "blocks": r(18, 5), "source": r(64, 16) });
            to(&mut f, b[17] == 1, r(40, 16));
            f
        }
        (0x10, 62) => {
            let mut f = json!({ "type": "site_status", "rest": lsn(r(19, 5)) });
            // SegmentIndicator: 2 first, 3 single; 0 and 1 continue a list this port does not join
            if r(16, 2) >= 2 {
                f["active"] = json!(capplus_activity(b));
            } else {
                f["continuation"] = json!(true);
            }
            f
        }
        (0x06, 1) => {
            let s: Vec<u64> = (0..6).map(|i| r(16 + 8 * i, 8)).filter(|&s| s > 0).collect();
            json!({ "type": "neighbors", "neighbors": s })
        }
        (0x06, 3) => json!({ "type": "voice_channel_user", "source": r(16, 24), "talkgroup": r(40, 24), "channel": lsn(r(64, 5).saturating_sub(1)) }),
        (0x06, 6) => json!({ "type": "data_channel_grant", "target": r(16, 24), "channel": lsn(r(40, 5).saturating_sub(1)) }),
        (0x06, 12) => json!({ "type": "terminate_channel_grant", "target": r(16, 24) }),
        (0x06, 18) => json!({ "type": "registration_response", "source": r(16, 24), "target": r(40, 24) }),
        (0x06, 24) => json!({ "type": "affiliation", "radio": r(16, 24), "talkgroup": r(40, 24) }),
        (0x68, 10) => {
            let first = [1, 4, 7].get(r(0, 2) as usize).copied().unwrap_or(0);
            let reps: Vec<Value> = (0..3).map(|i| json!({ "repeater": if first > 0 { first + i } else { 0 }, "state": r(20 + 4 * i as usize, 4), "ts1_hash": format!("{:02X}", r(32 + 16 * i as usize, 8)), "ts2_hash": format!("{:02X}", r(40 + 16 * i as usize, 8)) })).collect();
            json!({ "type": "xpt_site_state", "free_repeater": r(16, 4), "repeaters": reps })
        }
        (0x68, 11) => {
            let s: Vec<Value> = (0..4).filter(|i| r(16 + 16 * i, 5) > 0).map(|i| json!({ "site": r(16 + 16 * i, 5), "free_repeater": r(24 + 16 * i, 4) })).collect();
            json!({ "type": "xpt_neighbors", "neighbors": s })
        }
        (0x08, 47) => json!({ "type": "talker_status", "active": b[30] == 0, "talker": r(32, 24), "source": r(56, 24) }),
        _ => {
            let mut f = json!({ "type": "csbk", "fid": fid, "opcode": op });
            if let Some(n) = csbk_name(fid, op) {
                f["name"] = json!(n);
            }
            f
        }
    };
    // (XPT site state uses bits 0–1 as its sequence number)
    if b[1] == 1 && (fid, op) != (0x68, 10) {
        f["protected"] = json!(true);
    }
    f["raw"] = json!(dmr::hex(&b[..80]));
    (owner(fid, op), f)
}

/// CapacityPlusSiteStatus.getActiveIdentifierMap: voice LSNs 1–8 and 9–16 as bitmaps each followed by one talkgroup
/// byte per set bit, then (after a flag byte) data LSNs with 16-bit radio IDs; what does not fit comes in the next
/// segment (null here).
fn capplus_activity(b: &[u8]) -> Vec<Value> {
    let mut out = vec![];
    let mut p = 24;
    for base in [0, 8] {
        if p <= 72 && u(b, p, 8) > 0 {
            let map = p;
            p += 8;
            for x in 0..8 {
                if b[map + x] == 1 {
                    let mut e = lsn(base + x as u64 + 1);
                    e["talkgroup"] = if p <= 72 { json!(u(b, p, 8)) } else { Value::Null };
                    if p <= 72 {
                        p += 8;
                    }
                    out.push(e);
                }
            }
        } else {
            p += 8;
        }
    }
    if p <= 72 && b[p] == 1 {
        p += 8;
        if p <= 72 && u(b, p, 8) > 0 {
            let map = p;
            p += 8;
            for x in 0..8 {
                if b[map + x] == 1 {
                    let mut e = lsn(x as u64 + 1);
                    e["radio"] = if p <= 64 { json!(u(b, p, 16)) } else { Value::Null };
                    if p <= 64 {
                        p += 16;
                    }
                    out.push(e);
                }
            }
        }
    }
    out
}

/// The service options byte (ServiceOptions).
fn opts(f: &mut Value, so: u64) {
    f["emergency"] = json!(so & 0x80 != 0);
    f["encrypted"] = json!(so & 0x40 != 0);
    f["broadcast"] = json!(so & 0x08 != 0);
    f["priority"] = json!(so & 3);
}

/// A full LC (voice header or terminator) → (vendor, fields) for the call-user messages ported.
pub fn flc(b: &[u8]) -> Option<(Option<Sys>, Value)> {
    let (flco, fid, so) = (u(b, 2, 6), u(b, 8, 8), u(b, 16, 8));
    let r = |a: usize, n: usize| u(b, a, n);
    let (sys, mut f) = match (fid, flco) {
        (0 | 0x10 | 0x68, 0) => (owner(fid, 0), json!({ "type": "group_voice", "talkgroup": r(24, 24), "source": r(48, 24) })),
        (0 | 0x68, 3) => (owner(fid, 0), json!({ "type": "unit_voice", "target": r(24, 24), "source": r(48, 24) })),
        (0x10, 4) => (Some(Sys::CapPlus), json!({ "type": "wide_area_voice", "talkgroup": r(40, 8), "source": r(56, 16), "rest": lsn(r(51, 5)) })),
        (0x10, 16) => (Some(Sys::CapMax), json!({ "type": "group_voice", "talkgroup": r(24, 24), "source": r(48, 24) })),
        (0x10, 32) => (Some(Sys::CapPlus), json!({ "type": "encrypted_voice", "talkgroup": r(32, 16), "source": r(56, 16) })),
        (0x68, 9) => return Some((Some(Sys::Hytera), json!({ "type": "xpt_grant", "repeater": r(16, 4), "talkgroup": r(24, 24), "source": r(48, 24) }))),
        _ => return None,
    };
    opts(&mut f, so);
    if b[0] == 1 || flco == 32 {
        f["encrypted"] = json!(true);
    }
    Some((sys, f))
}

/// A short LC (28 bits, CRC checked) → (vendor, fields). The common slot counter is left out (it changes every time).
pub fn slc(b: &[u8]) -> Option<(Option<Sys>, Value)> {
    let r = |a: usize, n: usize| u(b, a, n);
    Some(match r(0, 4) {
        2 | 3 => {
            let mut f = json!({ "type": if r(0, 4) == 2 { "control_channel" } else { "traffic_channel" } });
            sic(&mut f, b, 4, false);
            if r(0, 4) == 2 {
                f["registration"] = json!(b[18] == 1);
            }
            (None, f)
        }
        8 => {
            let mut f = json!({ "type": "xpt_channel", "free_repeater": r(12, 4) });
            if r(16, 4) > 0 {
                f["priority_repeater"] = json!(r(16, 4));
                f["priority_hash"] = json!(format!("{:02X}", r(20, 8)));
            }
            (Some(Sys::Hytera), f)
        }
        9 | 10 => (Some(Sys::ConPlus), json!({ "type": if r(0, 4) == 10 { "control_channel" } else { "traffic_channel" }, "network": r(4, 12), "site": r(16, 8) })),
        15 if r(4, 8) == 0x10 => (Some(Sys::CapPlus), json!({ "type": "rest_channel", "rest": lsn(r(15, 5)), "site": r(20, 5) })),
        _ => return None,
    })
}

/// A data header (CRC checked) → its fields.
fn data_header(b: &[u8]) -> Value {
    let dpf = u(b, 4, 4);
    if dpf == 15 {
        return json!({ "type": "data_header", "format": "proprietary", "sap": u(b, 0, 4), "fid": u(b, 8, 8) });
    }
    let name = match dpf {
        0 => "udt",
        1 => "response",
        2 => "unconfirmed",
        3 => "confirmed",
        13 => "defined_short",
        14 => "short",
        _ => "other",
    };
    let mut f = json!({ "type": "data_header", "format": name, "sap": u(b, 8, 4), "source": u(b, 40, 24) });
    to(&mut f, b[0] == 1, u(b, 16, 24));
    f
}

pub struct Trunk {
    sys: Sys,
    rx: Rx,
    slc: Slc,
    bursts: Vec<Burst>,
    last_ts: u8,
    seen: Repeats,
    hz: f64,
    out: Vec<(String, Value)>,
}

impl Trunk {
    pub fn new(sys: Sys) -> Self {
        Trunk { sys, rx: Rx::new(&[dmr::sync_symbols(dmr::BS_DATA)], false), slc: Slc::default(), bursts: vec![], last_ts: 2, seen: Repeats::new(2.0), hz: 0.0, out: vec![] }
    }

    fn emit(&mut self, m: Option<(Option<Sys>, Value)>, ts: Option<u8>, cc: Option<u8>) {
        let Some((sys, mut f)) = m else { return };
        if sys.is_some_and(|s| s != self.sys) {
            return;
        }
        if let Some(ts) = ts {
            f["ts"] = json!(ts);
        }
        if let Some(cc) = cc {
            f["cc"] = json!(cc);
        }
        let mut key = f.clone();
        key["raw"] = Value::Null;
        if !self.seen.fresh(key.to_string(), self.rx.t) {
            return;
        }
        let schema = match self.sys {
            Sys::CapPlus => "capplus.msg",
            Sys::ConPlus => "connectplus.msg",
            Sys::CapMax => "capmax.msg",
            Sys::Hytera => "hytera_xpt.msg",
        };
        let key = f["type"].clone();
        self.out.push(("out".into(), json!({ "schema": schema, "key": key, "ttl_s": 60, "hz": self.hz, "fields": f })));
    }

    fn burst(&mut self, b: &Burst) {
        let bits = b.bits();
        let c = dmr::cach(&bits);
        let ts = c.as_ref().map_or(3 - self.last_ts, |c| c.ts);
        self.last_ts = ts;
        match c.as_ref().and_then(|c| self.slc.push(c)) {
            Some(s) => self.emit(slc(&s), None, None),
            None if c.is_none() => self.slc.reset(),
            None => {}
        }
        if !matches!(b.sync, Sync::Data(_)) {
            return;
        }
        let Some((cc, dt)) = dmr::slot_type(&bits) else { return };
        if !matches!(dt, 1..=4 | 6) {
            return;
        }
        let Some(m) = dmr::bptc196(&bits) else { return };
        let msg = match dt {
            3 if dmr::crc_ok(&m, dmr::MASK_CSBK) => Some(csbk(&m)),
            4 if dmr::crc_ok(&m, dmr::MASK_MBC) => Some(csbk(&m)),
            6 if dmr::crc_ok(&m, dmr::MASK_DATA) => Some((None, data_header(&m))),
            1 | 2 => {
                let mask = if dt == 1 { dmr::MASK_LC_HEADER } else { dmr::MASK_LC_TERMINATOR };
                // some Hytera Tier III systems send the group voice LC unmasked (LCMessageFactory)
                let ok = dmr::rs_ok(&m, mask) || (u(&m, 0, 16) == 0 && dmr::rs_ok(&m, 0));
                ok.then(|| flc(&m)).flatten().map(|(s, mut f)| {
                    f["lc"] = json!(if dt == 1 { "header" } else { "terminator" });
                    (s, f)
                })
            }
            _ => None,
        };
        self.emit(msg, Some(ts), Some(cc));
    }
}

impl Node for Trunk {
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
    use super::super::dmr::tx::*;
    use super::*;

    fn bits80(fields: &[(usize, usize, u64)]) -> Vec<u8> {
        let mut b = vec![0u8; 80];
        for &(a, n, v) in fields {
            put(&mut b, a, n, v);
        }
        b
    }

    /// A repeater's outbound stream: `msgs` (data type, 96 bits) on timeslot 1, idle bursts on timeslot 2, and
    /// `short` (a 28-bit short LC) over every four CACHs; then the IQ.
    fn air(msgs: &[(u8, [u8; 96])], short: Option<&[u8]>, rate: f64, off: f64, drift: f64, noise: f32) -> Vec<f32> {
        let mut rng = crate::dsp::Rng(77);
        let fr = short.map(super::super::dmr::tx::slc);
        let idle = bptc196(&with_crc(&[0; 80], 0xFFFF));
        let mut d = vec![];
        for k in 0..msgs.len() * 2 + 8 {
            let (lcss, pay) = match &fr {
                Some(fr) => ([1, 3, 3, 2][k % 4], fr[k % 4]),
                None => (0, std::array::from_fn(|_| (rng.next() > 0.5) as u8)),
            };
            let ts = 1 + (k % 2) as u8;
            let ca = super::super::dmr::tx::cach(ts, lcss, &pay);
            let (dt, info) = match msgs.get(k / 2) {
                Some((dt, m)) if ts == 1 => (*dt, bptc196(m)),
                _ => (9, idle),
            };
            d.extend(data_burst(&ca, 5, dt, &info, dmr::BS_DATA));
        }
        fsk4(&d, rate, off, drift, noise, false)
    }

    fn run(sys: Sys, iq: &[f32], rate: f64) -> Vec<Value> {
        let mut n = Trunk::new(sys);
        let mut out = vec![];
        for b in iq.chunks(7000) {
            n.push("in", b, Meta { rate, center: 451.2e6 });
            out.extend(n.take().into_iter().map(|r| r.1));
        }
        out
    }

    fn of<'a>(r: &'a [Value], ty: &str) -> Vec<&'a Value> {
        r.iter().map(|r| &r["fields"]).filter(|f| f["type"] == ty).collect()
    }

    #[test]
    fn capacity_plus_site_status_rest_channel_and_wide_area_call() {
        // site status: LSN 1–8 bitmap 0b0100_0001 (LSN 2 and 8) with talkgroups 17 and 200, then no 9–16 and no data
        let ss = bits80(&[(2, 6, 62), (8, 8, 0x10), (16, 2, 3), (19, 5, 3), (24, 8, 0b0100_0001), (32, 8, 17), (40, 8, 200)]);
        let nb = bits80(&[(2, 6, 59), (8, 8, 0x10), (19, 5, 3), (25, 4, 2), (29, 3, 2), (32, 4, 1), (36, 4, 5), (40, 4, 3), (44, 4, 9)]);
        let mut lc = vec![0u8; 72];
        put(&mut lc, 2, 6, 4);
        put(&mut lc, 8, 8, 0x10);
        put(&mut lc, 16, 8, 0x80);
        put(&mut lc, 40, 8, 33);
        put(&mut lc, 51, 5, 3);
        put(&mut lc, 56, 16, 4321);
        let mut rest = vec![0u8; 28];
        put(&mut rest, 0, 4, 15);
        put(&mut rest, 4, 8, 0x10);
        put(&mut rest, 15, 5, 3);
        put(&mut rest, 20, 5, 2);
        let msgs = [(3, with_crc(&ss, dmr::MASK_CSBK)), (3, with_crc(&nb, dmr::MASK_CSBK)), (1, with_rs(&lc, dmr::MASK_LC_HEADER)), (3, with_crc(&ss, dmr::MASK_CSBK))];
        let iq = air(&msgs, Some(&rest), 96000.0, -1200.0, 300.0, 0.15);
        let r = run(Sys::CapPlus, &iq, 96000.0);
        let s = of(&r, "site_status");
        assert_eq!(s.len(), 1, "{r:?}");
        assert_eq!(s[0]["rest"], json!({ "lsn": 3, "lcn": 2, "chan_ts": 1 }));
        assert_eq!(s[0]["active"], json!([{ "lsn": 2, "lcn": 1, "chan_ts": 2, "talkgroup": 17 }, { "lsn": 8, "lcn": 4, "chan_ts": 2, "talkgroup": 200 }]));
        assert_eq!((s[0]["ts"].as_u64(), s[0]["cc"].as_u64()), (Some(1), Some(5)));
        let n = of(&r, "neighbors");
        assert_eq!(n[0]["neighbors"], json!([{ "site": 1, "rest_lsn": 5 }, { "site": 3, "rest_lsn": 9 }]));
        assert_eq!(n[0]["site"], 2);
        let w = of(&r, "wide_area_voice");
        assert_eq!((w[0]["talkgroup"].as_u64(), w[0]["source"].as_u64(), w[0]["emergency"].as_bool()), (Some(33), Some(4321), Some(true)));
        assert_eq!(w[0]["lc"], "header");
        let rc = of(&r, "rest_channel");
        assert_eq!((rc[0]["site"].as_u64(), rc[0]["rest"]["lsn"].as_u64()), (Some(2), Some(3)));
        assert_eq!(r[0]["schema"], "capplus.msg");
        // another kind keeps out what is not its own
        let other = run(Sys::ConPlus, &iq, 96000.0);
        assert!(other.iter().all(|r| r["fields"]["type"] != "site_status" && r["fields"]["type"] != "rest_channel"), "{other:?}");
    }

    #[test]
    fn connect_plus_grant_and_control_channel() {
        let vcu = bits80(&[(2, 6, 3), (8, 8, 0x06), (16, 24, 1_234_567), (40, 24, 9001), (64, 5, 4)]);
        let aff = bits80(&[(2, 6, 24), (8, 8, 0x06), (16, 24, 555), (40, 24, 9001)]);
        let mut cc = vec![0u8; 28];
        put(&mut cc, 0, 4, 10);
        put(&mut cc, 4, 12, 0x123);
        put(&mut cc, 16, 8, 7);
        let msgs = [(3, with_crc(&vcu, dmr::MASK_CSBK)), (4, with_crc(&aff, dmr::MASK_MBC))];
        let r = run(Sys::ConPlus, &air(&msgs, Some(&cc), 48000.0, 700.0, -500.0, 0.12), 48000.0);
        let v = of(&r, "voice_channel_user");
        assert_eq!((v[0]["source"].as_u64(), v[0]["talkgroup"].as_u64()), (Some(1_234_567), Some(9001)), "{r:?}");
        assert_eq!(v[0]["channel"], json!({ "lsn": 3, "lcn": 2, "chan_ts": 1 }));
        assert_eq!(of(&r, "affiliation")[0]["radio"], 555);
        let c = of(&r, "control_channel");
        assert_eq!((c[0]["network"].as_u64(), c[0]["site"].as_u64()), (Some(0x123), Some(7)));
        assert_eq!(r[0]["schema"], "connectplus.msg");
    }

    #[test]
    fn capacity_max_aloha_grant_update_and_data_header() {
        // Aloha, small model: network 0x55 (7 bits), site 0x13 (5 bits), PAR 1
        let aloha = bits80(&[(2, 6, 25), (8, 8, 0x10), (23, 1, 1), (40, 2, 1), (42, 7, 0x55), (49, 5, 0x13), (54, 2, 1)]);
        let grant = bits80(&[(2, 6, 49), (16, 12, 77), (28, 1, 1), (30, 1, 1), (32, 24, 70000), (56, 24, 1_000_001)]);
        let upd = bits80(&[(2, 6, 34), (8, 8, 0x10), (16, 12, 12), (28, 10, 501), (48, 12, 13), (70, 10, 1023)]);
        let mut hdr = vec![0u8; 80];
        put(&mut hdr, 0, 1, 1);
        put(&mut hdr, 4, 4, 2);
        put(&mut hdr, 8, 4, 9);
        put(&mut hdr, 16, 24, 70000);
        put(&mut hdr, 40, 24, 1_000_001);
        let mut sys = vec![0u8; 28];
        put(&mut sys, 0, 4, 2);
        put(&mut sys, 4, 2, 2);
        put(&mut sys, 6, 4, 9);
        put(&mut sys, 10, 8, 200);
        let msgs = [(3, with_crc(&aloha, dmr::MASK_CSBK)), (3, with_crc(&grant, dmr::MASK_CSBK)), (3, with_crc(&upd, dmr::MASK_CSBK)), (6, with_crc(&hdr, dmr::MASK_DATA))];
        let r = run(Sys::CapMax, &air(&msgs, Some(&sys), 2.4e6, 2000.0, 0.0, 0.1), 2.4e6);
        let a = of(&r, "aloha");
        assert_eq!((a[0]["model"].as_str(), a[0]["network"].as_u64(), a[0]["site"].as_u64(), a[0]["par"].as_u64()), (Some("small"), Some(0x55), Some(0x13), Some(1)), "{r:?}");
        let g = of(&r, "talkgroup_voice_grant");
        assert_eq!((g[0]["lpcn"].as_u64(), g[0]["chan_ts"].as_u64(), g[0]["talkgroup"].as_u64(), g[0]["source"].as_u64(), g[0]["emergency"].as_bool()), (Some(77), Some(2), Some(70000), Some(1_000_001), Some(true)));
        let u = of(&r, "channel_update");
        assert_eq!(u[0]["updates"], json!([{ "lcn": 12, "chan_ts": 1, "talkgroup": 501 }, { "lcn": 13, "chan_ts": 2, "talkgroup": 1023 }]));
        let h = of(&r, "data_header");
        assert_eq!((h[0]["format"].as_str(), h[0]["talkgroup"].as_u64(), h[0]["source"].as_u64(), h[0]["sap"].as_u64()), (Some("unconfirmed"), Some(70000), Some(1_000_001), Some(9)));
        let c = of(&r, "control_channel");
        assert_eq!((c[0]["model"].as_str(), c[0]["network"].as_u64(), c[0]["site"].as_u64()), (Some("large"), Some(9), Some(200)));
    }

    #[test]
    fn hytera_xpt_channel_site_state_and_grant() {
        let st = bits80(&[(0, 2, 1), (2, 6, 10), (8, 8, 0x68), (16, 4, 5), (20, 4, 2), (32, 8, 0xAB)]);
        let mut lc = vec![0u8; 72];
        put(&mut lc, 2, 6, 9);
        put(&mut lc, 8, 8, 0x68);
        put(&mut lc, 16, 4, 3);
        put(&mut lc, 24, 24, 4400);
        put(&mut lc, 48, 24, 123);
        let mut x = vec![0u8; 28];
        put(&mut x, 0, 4, 8);
        put(&mut x, 4, 8, 0x68);
        put(&mut x, 12, 4, 6);
        let msgs = [(3, with_crc(&st, dmr::MASK_CSBK)), (2, with_rs(&lc, dmr::MASK_LC_TERMINATOR))];
        let r = run(Sys::Hytera, &air(&msgs, Some(&x), 250000.0 - 10000.0, 0.0, 0.0, 0.15), 240000.0);
        let s = of(&r, "xpt_site_state");
        assert_eq!(s[0]["free_repeater"], 5, "{r:?}");
        assert_eq!(s[0]["repeaters"][0], json!({ "repeater": 4, "state": 2, "ts1_hash": "AB", "ts2_hash": "00" }));
        let g = of(&r, "xpt_grant");
        assert_eq!((g[0]["repeater"].as_u64(), g[0]["talkgroup"].as_u64(), g[0]["source"].as_u64(), g[0]["lc"].as_str()), (Some(3), Some(4400), Some(123), Some("terminator")));
        assert_eq!(of(&r, "xpt_channel")[0]["free_repeater"], 6);
    }
}
