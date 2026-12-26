//! dec.ryfi: RyFi, the packet link of SDR++ (QPSK at 500 kbaud), reception only.
//!
//! Ported from SDR++ (https://github.com/AlexandreRouma/SDRPlusPlus), decoder_modules/ryfi_decoder/src/main.cpp and
//! src/ryfi/framing.cpp/.h, conv_codec.cpp/.h, rs_codec.cpp/.h (with its 1020-byte scrambler sequence), frame.cpp/.h,
//! packet.h and receiver.cpp, by Alexandre Rouma, GNU General Public License v3. SDR++ codes with libcorrect
//! (https://github.com/quiet/libcorrect, BSD-3-Clause, Brian Armstrong); its conventions are followed (convolutional
//! code r=1/2 K=7, polynomials 0161 and 0127, MSB-first bits, 8 flush bits; RS(255,223) over 0x187 with roots α^1…α^32,
//! message first) but no libcorrect code is used: the Viterbi decoder is written here and the RS decoder is rs.rs.
//!
//! Ported: the 64-bit sync word in any of the four QPSK rotations (fewer than 6 bit errors), the 8168-symbol frame,
//! Viterbi decoding of its soft symbols, the scrambler, 4 interleaved RS(255,223) blocks, the frame header (counter,
//! first and last packet offsets) and packet reassembly across frames. The demodulator is written here (SDR++ uses its
//! RRC/AGC/Costas/Mueller-Müller chain): RRC matched filter (31 taps, β 0.6), Gardner timing at 2 samples per symbol and
//! a QPSK Costas loop.
use super::rs::Rs;
use crate::dsp::{Channel, C};
use crate::{Kind, Meta, Node};
use serde_json::{json, Value};

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(Ryfi::default()) };

const MANIFEST: &str = r#"{
  "kind": "dec.ryfi",
  "v": 1,
  "family": "Operador",
  "category": "Decoder: Amateur radio",
  "name": "RyFi",
  "help": "RyFi, the SDR++ packet link: QPSK at 500 kbaud, the packets it carries",
  "icon": "wifi",
  "impl": "host",
  "inputs": [{"id": "in", "type": "iq"}],
  "outputs": [{"id": "out", "type": "packets"}],
  "params": [],
  "requires": {"tx": "never", "rate_min": 1000000},
  "cost": "heavy",
  "aliases": ["ryfi", "sdr++"]
}"#;

const BAUD: f64 = 500e3;
const SYNC: u64 = 0x341CC540819D8963;
const FRAME_SYMS: usize = 8168;
const RS_BLOCKS: usize = 4;
const FRAME_DATA: usize = 223 * RS_BLOCKS - 6;
const NONE: u16 = 0xFFFF;
const POLYS: [u32; 2] = [0o161, 0o127];

/// RS_SCRAMBLER_SEQ, rs_codec.cpp
#[rustfmt::skip]
const SCRAMBLER: [u8; 1020] = [
    0x75, 0x05, 0x7C, 0xCE, 0xF1, 0xD0, 0x6C, 0xF6, 0xFA, 0x65, 0xF6, 0xFC, 0xE0, 0x0A, 0x82, 0x17, 0x6C, 0xBE, 0x76, 0xA0, 0xD6, 0x46, 0x12, 0x2E,
    0xDE, 0xB5, 0xF7, 0xAD, 0xCB, 0x51, 0x63, 0x47, 0x27, 0x30, 0x7E, 0x43, 0xD1, 0xA1, 0xCB, 0x10, 0x08, 0x49, 0xDF, 0x86, 0xD4, 0xC4, 0xD7, 0x3C,
    0x6D, 0x03, 0x07, 0x37, 0x5B, 0xB3, 0xCD, 0x79, 0x6F, 0x1E, 0xBA, 0xC5, 0x6E, 0xC3, 0x8C, 0x7A, 0x25, 0x99, 0x61, 0x54, 0x5A, 0x96, 0x57, 0x9B,
    0xE0, 0x60, 0x5B, 0x09, 0x6D, 0x8B, 0x2D, 0x9D, 0x15, 0x9D, 0x0E, 0xBF, 0x57, 0xFB, 0x9C, 0x49, 0x82, 0x2C, 0x48, 0x59, 0x92, 0x47, 0x79, 0x17,
    0x16, 0x74, 0xEA, 0xEA, 0xBB, 0xC5, 0x72, 0x32, 0x17, 0xD1, 0xB3, 0xDE, 0xEB, 0x15, 0xC7, 0x55, 0x8A, 0xF2, 0x88, 0xC2, 0x33, 0xA6, 0x17, 0x8B,
    0xD4, 0x77, 0x22, 0x00, 0x63, 0x47, 0x45, 0x5F, 0x36, 0x35, 0x58, 0x8B, 0x88, 0xEC, 0xCA, 0xC4, 0x60, 0x53, 0x9E, 0xBD, 0xB2, 0xF5, 0x51, 0x46,
    0x34, 0x9A, 0x07, 0x25, 0x3F, 0xF5, 0x65, 0x63, 0x77, 0x3C, 0x5A, 0xFA, 0x4E, 0x0C, 0xF7, 0x1B, 0x82, 0xAB, 0x73, 0x06, 0x7F, 0xB7, 0xC6, 0x6B,
    0xBF, 0xB1, 0x46, 0xF3, 0x01, 0x91, 0xB1, 0xFF, 0x5C, 0x6F, 0xF9, 0x43, 0x0E, 0x6A, 0x70, 0x89, 0x0B, 0xEA, 0x8C, 0xD4, 0x1B, 0x51, 0x01, 0x31,
    0x71, 0x2E, 0xDF, 0x24, 0xC1, 0xD5, 0xDB, 0x0E, 0xF5, 0xEB, 0x78, 0x79, 0x39, 0x5B, 0xAD, 0xC3, 0xA9, 0xA6, 0x60, 0x30, 0xA2, 0x9A, 0x7B, 0xA0,
    0xF4, 0xAA, 0xC5, 0x57, 0xB3, 0x16, 0xF9, 0xB5, 0x79, 0x20, 0xC1, 0x88, 0x9A, 0x00, 0x43, 0xB2, 0xC6, 0x84, 0x8D, 0x03, 0xF2, 0xD8, 0x90, 0x7A,
    0x21, 0x37, 0x7E, 0xF7, 0x75, 0xE5, 0xFB, 0xC9, 0xDC, 0xAB, 0x4B, 0xBC, 0x35, 0x38, 0xB9, 0x3A, 0x53, 0x89, 0x7E, 0xD5, 0x94, 0x12, 0x2D, 0x9B,
    0x91, 0x90, 0x1D, 0x4D, 0x0E, 0xE0, 0x93, 0xF3, 0xC1, 0xA1, 0x9B, 0x73, 0x27, 0x22, 0x41, 0x27, 0xEE, 0x2A, 0xD7, 0x45, 0xBC, 0x8F, 0x9B, 0xA2,
    0x36, 0x11, 0x16, 0x37, 0x1A, 0xF1, 0x2E, 0x71, 0xCF, 0x86, 0x89, 0x83, 0x5A, 0xF1, 0x24, 0x6C, 0x56, 0x71, 0x53, 0xE4, 0xD2, 0xCB, 0xCA, 0x86,
    0x1E, 0xA0, 0xD5, 0x83, 0x3B, 0xEF, 0x09, 0x09, 0xC2, 0x07, 0x53, 0x86, 0xE6, 0x8A, 0xC6, 0x70, 0xFB, 0x91, 0x43, 0xCB, 0x91, 0x6E, 0xA9, 0xBC,
    0x31, 0x42, 0x61, 0x0C, 0x88, 0xB8, 0x2C, 0xED, 0xD8, 0xE6, 0xA3, 0xEC, 0xAC, 0xB9, 0x45, 0x5E, 0x2C, 0x73, 0x3F, 0x2E, 0x06, 0xE0, 0xBF, 0x73,
    0xDD, 0x2E, 0x45, 0x50, 0x6C, 0x53, 0x55, 0xF0, 0x7F, 0x6E, 0x61, 0xFA, 0xA0, 0x7A, 0x1C, 0xF0, 0xBD, 0xAC, 0x48, 0x61, 0x03, 0x6B, 0xED, 0x54,
    0x2A, 0x27, 0x94, 0xF6, 0xF9, 0x6A, 0x04, 0x08, 0x0B, 0x3C, 0xC3, 0x30, 0x66, 0x01, 0xFB, 0xDC, 0xC9, 0x65, 0x03, 0x83, 0x7D, 0x0A, 0xDF, 0xA5,
    0x04, 0x14, 0xE4, 0xF2, 0x4C, 0x01, 0xDF, 0x04, 0xD2, 0x80, 0xB9, 0x9B, 0xD9, 0x5E, 0xF8, 0x2A, 0x93, 0x8D, 0x8C, 0x09, 0x9B, 0x38, 0xEC, 0x3B,
    0xC4, 0x29, 0x90, 0x7C, 0x65, 0x3A, 0xF2, 0x4B, 0x69, 0xD3, 0x63, 0x9B, 0x40, 0x95, 0xC3, 0xFB, 0x67, 0x54, 0x40, 0x9B, 0x26, 0x9F, 0x52, 0xFE,
    0xD8, 0xD0, 0x24, 0x9C, 0x5C, 0xD4, 0xEF, 0xDE, 0x28, 0x66, 0x75, 0x04, 0xCB, 0xA4, 0xC0, 0xB9, 0x4B, 0xC9, 0x20, 0x4B, 0x56, 0xC7, 0x86, 0xC5,
    0x39, 0x45, 0x18, 0xA7, 0x48, 0x14, 0x1A, 0x51, 0xCA, 0xD0, 0xC0, 0x15, 0xDD, 0xC1, 0x28, 0x4A, 0x7A, 0xD2, 0x10, 0xEA, 0x83, 0xD3, 0x3A, 0xEF,
    0x48, 0x29, 0x41, 0xA4, 0xD4, 0x57, 0xA6, 0x1D, 0x76, 0x24, 0x93, 0x58, 0x7E, 0xB7, 0xDD, 0x0B, 0xF2, 0xCE, 0x71, 0x55, 0xF5, 0xAB, 0x8C, 0xC8,
    0x70, 0x59, 0x73, 0x69, 0x9D, 0x29, 0x5E, 0x59, 0xF4, 0xB2, 0xC4, 0x97, 0x75, 0xF0, 0x65, 0x1B, 0x66, 0x5F, 0xA4, 0x33, 0x5C, 0xC7, 0xBF, 0x45,
    0xE6, 0x20, 0xC0, 0xBD, 0xAD, 0xAE, 0x9F, 0x97, 0x05, 0xD8, 0x04, 0x2B, 0x0A, 0x46, 0xE8, 0xB8, 0xCB, 0x00, 0xE2, 0x7C, 0x70, 0x1B, 0x49, 0xDE,
    0x81, 0xEB, 0x24, 0xAC, 0x1B, 0x3E, 0x09, 0xFB, 0xAC, 0xB7, 0xF2, 0xD1, 0xB2, 0x78, 0xF3, 0xAC, 0xC7, 0x6A, 0xA2, 0x07, 0x4C, 0xED, 0x61, 0xAD,
    0x04, 0x7F, 0x45, 0x83, 0x59, 0x31, 0x27, 0xF0, 0x16, 0x6B, 0x0C, 0xAA, 0xD4, 0xD1, 0xCB, 0x1C, 0x51, 0x41, 0x0D, 0x2F, 0x8F, 0xF9, 0xF9, 0x7F,
    0x22, 0x89, 0x46, 0xF4, 0xB8, 0x93, 0x98, 0x9E, 0x3E, 0x23, 0xF1, 0x6E, 0x64, 0x08, 0xB6, 0xC9, 0x6E, 0x53, 0x53, 0xED, 0xAD, 0x21, 0xCD, 0x1A,
    0xF0, 0x45, 0xFC, 0x14, 0x00, 0xEA, 0xF7, 0x42, 0xEE, 0xDA, 0x58, 0x0D, 0x85, 0xBC, 0x74, 0xFB, 0x73, 0x78, 0xB5, 0x5E, 0x5E, 0x6F, 0x6F, 0x7E,
    0x39, 0xC2, 0x05, 0x50, 0xDB, 0x3D, 0xB8, 0xF3, 0x8F, 0x80, 0xEC, 0x46, 0x29, 0x39, 0x89, 0xF3, 0x55, 0x9C, 0x6A, 0x5F, 0x7C, 0xD9, 0x7C, 0x13,
    0xE4, 0x56, 0x5E, 0xE9, 0x60, 0x19, 0xE2, 0x7D, 0xC4, 0x41, 0x92, 0x8D, 0xDA, 0x21, 0x58, 0x20, 0xE9, 0xA8, 0x4C, 0x16, 0x34, 0x99, 0xAC, 0xB7,
    0x30, 0xBD, 0x39, 0x19, 0xAC, 0x9B, 0x4B, 0x27, 0xFA, 0x32, 0xC1, 0x48, 0xA1, 0x80, 0x34, 0x36, 0x1E, 0xFB, 0x92, 0x43, 0x35, 0x72, 0x2D, 0xEF,
    0xD2, 0xF2, 0xFC, 0xC2, 0x85, 0xAB, 0x59, 0x40, 0x8D, 0x9D, 0x1A, 0x1F, 0xE2, 0x92, 0x87, 0xA2, 0xF9, 0x2C, 0x78, 0xE4, 0xC3, 0x26, 0x56, 0x07,
    0xB3, 0x78, 0xAF, 0x79, 0x3D, 0x88, 0xF4, 0xAD, 0x66, 0x7C, 0x07, 0x58, 0x98, 0x82, 0x1A, 0x26, 0xF7, 0xFD, 0xCE, 0xFF, 0x75, 0xED, 0xAB, 0xBD,
    0xAE, 0x6D, 0x5C, 0x28, 0x91, 0xF3, 0xB7, 0x5C, 0x27, 0x05, 0xEC, 0x3B, 0xE3, 0xDD, 0x93, 0x24, 0x7F, 0xAD, 0x14, 0xAA, 0x49, 0x61, 0x8F, 0x96,
    0x1F, 0xAA, 0xB2, 0xEE, 0xA8, 0x24, 0x41, 0x7C, 0xDC, 0xF1, 0x28, 0x26, 0xE6, 0x7F, 0x98, 0x20, 0x50, 0x5F, 0x90, 0x21, 0x8A, 0x09, 0x26, 0x59,
    0xD0, 0x07, 0x2F, 0xE1, 0x35, 0x4D, 0x0B, 0x20, 0xB2, 0xD5, 0xDD, 0xB5, 0xAC, 0x1B, 0xFE, 0xD9, 0xE3, 0x35, 0xF1, 0xB8, 0x3F, 0x3D, 0xFC, 0x0B,
    0x5A, 0x57, 0xA9, 0x92, 0x2B, 0xC8, 0x3E, 0xC2, 0xAA, 0xEF, 0xB9, 0x98, 0x2C, 0xA8, 0xAB, 0xF6, 0xA1, 0xBF, 0xBC, 0x8D, 0x97, 0xA2, 0x74, 0xD9,
    0xE5, 0x99, 0x85, 0x81, 0x15, 0xB0, 0xE7, 0x8B, 0x48, 0x86, 0xF4, 0x94, 0x9C, 0x62, 0x82, 0xD1, 0x2C, 0x24, 0x4B, 0xAC, 0x7A, 0xB8, 0x4E, 0x4A,
    0xD2, 0xF6, 0xAA, 0xED, 0xE0, 0x9C, 0x98, 0xD2, 0xDF, 0xC1, 0xBC, 0xBF, 0x55, 0x7D, 0x40, 0xB5, 0xDE, 0xD4, 0x25, 0xBB, 0x81, 0xF4, 0x07, 0x1D,
    0xE7, 0x3C, 0xB4, 0x62, 0xC9, 0x55, 0x0A, 0x3A, 0xD5, 0xCE, 0x97, 0xED, 0x30, 0x76, 0x76, 0x51, 0xBC, 0x8C, 0xE4, 0x54, 0xBE, 0xB7, 0xB5, 0xCD,
    0xF8, 0x76, 0x37, 0x53, 0x2C, 0x9F, 0xE4, 0xC7, 0xEB, 0xF5, 0x8D, 0x23, 0x8A, 0xDA, 0xD1, 0xA9, 0xD8, 0x4C, 0x53, 0xF3, 0x49, 0xA7, 0x1A, 0x5D,
    0xE5, 0x03, 0x49, 0x52, 0xD3, 0xE2, 0x1F, 0xA5, 0x35, 0x9C, 0xBB, 0x0B, 0xC7, 0x0D, 0xA4, 0x65, 0x54, 0x8B, 0x39, 0xF1, 0x3B, 0x67, 0x21, 0x71,
    0x10, 0xE7, 0x76, 0xC4, 0xA8, 0xC2, 0x9D, 0x93, 0xC6, 0x51, 0xBA, 0x23,
];

/// Root raised cosine, `n` taps at `sps` samples per symbol, roll-off `b`.
fn rrc(n: usize, sps: f64, b: f64) -> Vec<f64> {
    use std::f64::consts::PI;
    let h: Vec<f64> = (0..n)
        .map(|i| {
            let t = (i as f64 - (n - 1) as f64 / 2.0) / sps;
            if t.abs() < 1e-9 {
                1.0 - b + 4.0 * b / PI
            } else if (t.abs() - 1.0 / (4.0 * b)).abs() < 1e-9 {
                b / 2f64.sqrt() * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin() + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos())
            } else {
                ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos()) / (PI * t * (1.0 - (4.0 * b * t).powi(2)))
            }
        })
        .collect();
    let g: f64 = h.iter().sum();
    h.iter().map(|v| v / g).collect()
}

const fn parity(x: u32) -> u8 {
    (x.count_ones() & 1) as u8
}

const RRC_TAPS: usize = 31;

/// Branch-metric index `(e0 << 1) | e1` for the K=7 butterfly `(j -> 2*j)`.
/// Both polynomials (0161, 0127) have bits 6 and 0 set, so flipping the shifted-out bit (j | 32)
/// or the input bit (2*j | 1) negates both outputs and thus negates the branch metric.
const BUTTERFLY_BM: [u8; 32] = {
    let mut t = [0u8; 32];
    let mut j = 0;
    while j < 32 {
        let sr = (j * 2) as u32;
        t[j] = (parity(sr & POLYS[0]) << 1) | parity(sr & POLYS[1]);
        j += 1;
    }
    t
};

#[inline]
fn rot90(s: C, rot: usize) -> C {
    match rot {
        0 => s,
        1 => C::new(s.im, -s.re),
        2 => C::new(-s.re, -s.im),
        _ => C::new(-s.im, s.re),
    }
}

/// Soft Viterbi for libcorrect's r=1/2 K=7 code: `soft` pairs (positive = 1), the encoder starting and ending (8 flush
/// bits) in state 0 → the message bits.
pub fn viterbi(soft: &[(f32, f32)]) -> Vec<u8> {
    let mut pm = [f32::NEG_INFINITY; 64];
    let mut next = [0.0f32; 64];
    pm[0] = 0.0;
    let mut dec: Vec<u64> = Vec::with_capacity(soft.len());
    for &(s0, s1) in soft {
        let bm = [-s0 - s1, -s0 + s1, s0 - s1, s0 + s1];
        let mut b = [0.0f32; 32];
        for j in 0..32 {
            b[j] = bm[BUTTERFLY_BM[j] as usize];
        }
        let mut p_even = [0u8; 32];
        let mut p_odd = [0u8; 32];
        let (pm_lo, pm_hi) = pm.split_at(32);
        for j in 0..32 {
            let p0 = pm_lo[j];
            let p1 = pm_hi[j];
            let bj = b[j];

            let m00 = p0 + bj;
            let m10 = p1 - bj;
            let pick0 = m10 > m00;
            next[2 * j] = if pick0 { m10 } else { m00 };
            p_even[j] = pick0 as u8;

            let m01 = p0 - bj;
            let m11 = p1 + bj;
            let pick1 = m11 > m01;
            next[2 * j + 1] = if pick1 { m11 } else { m01 };
            p_odd[j] = pick1 as u8;
        }
        let mut d = 0u64;
        for j in 0..32 {
            d |= ((p_even[j] as u64) | ((p_odd[j] as u64) << 1)) << (2 * j);
        }
        std::mem::swap(&mut pm, &mut next);
        dec.push(d);
    }
    let mut bits = vec![0u8; soft.len()];
    let mut st = 0usize;
    for i in (0..soft.len()).rev() {
        bits[i] = (st & 1) as u8;
        let x = ((dec[i] >> st) & 1) as usize;
        st = (st >> 1) | (x << 5);
    }
    bits
}

/// Gardner timing on 2 samples per symbol, then a QPSK Costas loop; symbols come out de-rotated by the loop.
struct Demod {
    ch: Channel,
    taps: [f64; RRC_TAPS],
    hist: [C; RRC_TAPS * 2],
    at: usize,
    pow: f64,
    half: bool,
    mid: C,
    prev: C,
    ph: f64,
    fr: f64,
}

impl Demod {
    fn new(rate: f64) -> Option<Self> {
        let taps_vec = rrc(RRC_TAPS, 2.0, 0.6);
        let mut taps = [0.0f64; RRC_TAPS];
        taps.copy_from_slice(&taps_vec);
        let ch = Channel::new(rate, 0.0, 2.0 * BAUD, 1.4 * BAUD)?;
        Some(Demod { ch, hist: [C::default(); RRC_TAPS * 2], taps, at: 0, pow: 1.0, half: false, mid: C::default(), prev: C::default(), ph: 0.0, fr: 0.0 })
    }

    fn run(&mut self, x: &[f32], syms: &mut Vec<C>) {
        // Costas loop: bandwidth 0.02 rad/symbol, damping 0.707
        let (bw, z) = (0.02f64, std::f64::consts::FRAC_1_SQRT_2);
        let th = bw / (z + 0.25 / z);
        let den = 1.0 + 2.0 * z * th + th * th;
        let (alpha, beta) = (4.0 * z * th / den, 4.0 * th * th / den);
        self.ch.feed(x);
        while let Some(s) = self.ch.next() {
            self.pow += 1e-4 * (s.norm() - self.pow);
            let s = s.scale(1.0 / self.pow.sqrt().max(1e-12));
            self.hist[self.at] = s;
            self.hist[self.at + RRC_TAPS] = s;
            self.at += 1;
            if self.at == RRC_TAPS {
                self.at = 0;
            }
            let win = &self.hist[self.at..self.at + RRC_TAPS];
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (&h, &t) in win.iter().zip(self.taps.iter()) {
                re += h.re * t;
                im += h.im * t;
            }
            let y = C::new(re, im);
            self.half = !self.half;
            if self.half {
                self.mid = y;
                continue;
            }
            // Gardner: late sampling makes the error positive
            let e = ((y - self.prev) * self.mid.conj()).re;
            self.ch.skew(-0.02 * e.clamp(-1.0, 1.0));
            self.prev = y;
            let r = y * C::expj(-self.ph);
            let d = C::new(r.re.signum(), r.im.signum());
            let err = ((r * d.conj()).im / r.abs().max(1e-12)).clamp(-1.0, 1.0);
            self.fr += beta * err;
            self.ph = (self.ph + self.fr + alpha * err) % (2.0 * std::f64::consts::PI);
            syms.push(r);
        }
    }
}

#[derive(Default)]
struct Packets {
    last_counter: u16,
    buf: Vec<u8>,
    expected: usize,
}

impl Packets {
    /// Receiver::worker: packets from a frame's header and content (and the one carried over from earlier frames).
    fn frame(&mut self, f: &[u8], out: &mut Vec<Vec<u8>>) {
        let be = |i: usize| u16::from_be_bytes([f[i], f[i + 1]]);
        let (counter, first, last) = (be(0), be(2), be(4));
        let content = &f[6..];
        let expected_counter = self.last_counter.wrapping_add(1);
        self.last_counter = counter;
        let mut at = 0usize;
        if counter != expected_counter {
            (self.expected, self.buf) = (0, vec![]);
            if first != NONE {
                if first as usize > FRAME_DATA - 2 {
                    return;
                }
                at = first as usize;
            }
        }
        if self.expected == 0 && first == NONE {
            return;
        }
        let (mut first_pkt, mut last_pkt) = (true, false);
        while at < FRAME_DATA {
            if self.expected > 0 {
                let n = (self.expected - self.buf.len()).min(FRAME_DATA - at);
                self.buf.extend_from_slice(&content[at..at + n]);
                at += n;
                if self.buf.len() >= self.expected {
                    out.push(std::mem::take(&mut self.buf));
                    self.expected = 0;
                    if last_pkt || first == NONE {
                        break;
                    }
                }
                continue;
            }
            if FRAME_DATA - at < 2 {
                break;
            }
            if first_pkt {
                at = first as usize;
                first_pkt = false;
                if at > FRAME_DATA - 2 {
                    break;
                }
            }
            last_pkt = at == last as usize;
            self.expected = u16::from_be_bytes([content[at], content[at + 1]]) as usize;
            at += 2;
        }
    }
}

pub struct Ryfi {
    rate: f64,
    demod: Option<Demod>,
    syms: Vec<C>,
    sr: [u64; 4],
    /// the frame being read: its rotation and soft symbols
    frame: Option<(usize, Vec<(f32, f32)>)>,
    rs: Rs,
    packets: Packets,
    out: Vec<(String, Value)>,
}

impl Default for Ryfi {
    fn default() -> Self {
        Ryfi { rate: 0.0, demod: None, syms: vec![], sr: [0; 4], frame: None, rs: Rs::new(0x187, 1, 1, 32), packets: Packets::default(), out: vec![] }
    }
}

impl Ryfi {
    /// Soft symbols → bytes → descrambled, de-interleaved, RS-corrected frame (892 bytes) and the bytes corrected.
    fn decode(&self, soft: &[(f32, f32)]) -> Option<(Vec<u8>, usize)> {
        let bits = viterbi(soft);
        let mut bytes = [0u8; 1020];
        for (idx, chunk) in bits[..8 * 1020].chunks_exact(8).enumerate() {
            let b = (chunk[0] << 7)
                | (chunk[1] << 6)
                | (chunk[2] << 5)
                | (chunk[3] << 4)
                | (chunk[4] << 3)
                | (chunk[5] << 2)
                | (chunk[6] << 1)
                | chunk[7];
            bytes[idx] = b ^ SCRAMBLER[idx];
        }
        let (mut frame, mut fixed) = (Vec::with_capacity(892), 0);
        let mut blk = [0u8; 255];
        for i in 0..RS_BLOCKS {
            for k in 0..255 {
                blk[k] = bytes[i + k * RS_BLOCKS];
            }
            fixed += self.rs.decode(&mut blk, &[])?;
            frame.extend_from_slice(&blk[..223]);
        }
        Some((frame, fixed))
    }
}

impl Node for Ryfi {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate != self.rate {
            self.rate = meta.rate;
            self.demod = Demod::new(meta.rate);
        }
        let Some(d) = self.demod.as_mut() else {
            return;
        };
        let mut syms = std::mem::take(&mut self.syms);
        syms.clear();
        d.run(x, &mut syms);
        for &s in &syms {
            if let Some((rot, soft)) = self.frame.as_mut() {
                let r = rot90(s, *rot);
                soft.push((r.re as f32, r.im as f32));
                if soft.len() == FRAME_SYMS {
                    let (_, soft) = self.frame.take().unwrap();
                    if let Some((f, fixed)) = self.decode(&soft) {
                        let mut pk = vec![];
                        self.packets.frame(&f, &mut pk);
                        let counter = u16::from_be_bytes([f[0], f[1]]);
                        for p in pk {
                            let hex: String = p.iter().map(|b| format!("{b:02x}")).collect();
                            self.out.push(("out".into(), json!({ "protocol": "ryfi", "bytes": hex, "len": p.len(), "frame": counter, "rs_fixed": fixed, "sync_ok": true, "crc_ok": true })));
                        }
                    }
                    self.sr = [0; 4];
                }
                continue;
            }
            for rot in 0..4 {
                let r = rot90(s, rot);
                self.sr[rot] = self.sr[rot] << 2 | ((r.re > 0.0) as u64) << 1 | (r.im > 0.0) as u64;
                if (self.sr[rot] ^ SYNC).count_ones() < 6 {
                    self.frame = Some((rot, Vec::with_capacity(FRAME_SYMS)));
                    break;
                }
            }
        }
        self.syms = syms;
    }

    fn take(&mut self) -> Vec<(String, Value)> {
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsp::Rng;

    /// correct_convolutional_encode: MSB-first bits, outputs poly 0 then poly 1, 8 flush bits.
    fn conv(msg: &[u8]) -> Vec<u8> {
        let mut sr = 0u32;
        let mut out = vec![];
        let bits = msg.iter().flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1)).chain(std::iter::repeat_n(0, 8));
        for b in bits {
            sr = (sr << 1 | b as u32) & 127;
            out.push(parity(sr & POLYS[0]));
            out.push(parity(sr & POLYS[1]));
        }
        out
    }

    /// The transmitter's chain: frame → RS blocks interleaved → scrambled → convolutional code → QPSK symbols after the
    /// sync word.
    fn frame_syms(frame: &[u8]) -> Vec<C> {
        let rs = Rs::new(0x187, 1, 1, 32);
        let mut enc = vec![0u8; 1020];
        for i in 0..RS_BLOCKS {
            let d = &frame[i * 223..(i + 1) * 223];
            let mut blk = d.to_vec();
            blk.extend(rs.parity(d));
            for (k, b) in blk.into_iter().enumerate() {
                enc[i + k * RS_BLOCKS] = b;
            }
        }
        for (b, s) in enc.iter_mut().zip(SCRAMBLER.iter()) {
            *b ^= s;
        }
        let bits = conv(&enc);
        let q = |b1: u64, b0: u64| C::new(if b1 == 1 { 1.0 } else { -1.0 }, if b0 == 1 { 1.0 } else { -1.0 }).scale(std::f64::consts::FRAC_1_SQRT_2);
        let mut s: Vec<C> = (0..32).rev().map(|i| q(SYNC >> (2 * i + 1) & 1, SYNC >> (2 * i) & 1)).collect();
        s.extend(bits.chunks(2).map(|p| q(p[0] as u64, p[1] as u64)));
        s
    }

    fn header(counter: u16, first: u16, last: u16) -> Vec<u8> {
        [counter, first, last].iter().flat_map(|v| v.to_be_bytes()).collect()
    }

    /// QPSK symbols → RRC-shaped IQ at 4 samples per symbol, a carrier offset, a phase, a timing offset and noise.
    fn modulate(syms: &[C], cfo: f64, noise: f32) -> Vec<f32> {
        let sps = 4usize;
        let rate = BAUD * sps as f64;
        let h = rrc(8 * sps + 1, sps as f64, 0.6);
        let n = syms.len() * sps + h.len();
        let mut up = vec![C::default(); n];
        for (i, s) in syms.iter().enumerate() {
            for (k, t) in h.iter().enumerate() {
                up[i * sps + k + 1] += s.scale(*t);
            }
        }
        let mut rng = Rng(21);
        up.iter()
            .enumerate()
            .flat_map(|(i, z)| {
                let r = *z * C::expj(2.0 * std::f64::consts::PI * cfo * i as f64 / rate + 0.7);
                [(r.re * 3.0) as f32 + noise * rng.gauss(), (r.im * 3.0) as f32 + noise * rng.gauss()]
            })
            .collect()
    }

    #[test]
    fn viterbi_corrects_errors() {
        let msg: Vec<u8> = (0..40u8).map(|i| i.wrapping_mul(53) ^ 0x5A).collect();
        let mut soft: Vec<(f32, f32)> = conv(&msg).chunks(2).map(|p| (p[0] as f32 * 2.0 - 1.0, p[1] as f32 * 2.0 - 1.0)).collect();
        for i in (5..soft.len()).step_by(23) {
            soft[i].0 = -soft[i].0;
        }
        let bits = viterbi(&soft);
        let got: Vec<u8> = bits[..8 * msg.len()].chunks(8).map(|c| c.iter().fold(0, |a, &b| a << 1 | b)).collect();
        assert_eq!(got, msg);
    }

    #[test]
    fn viterbi_decodes_full_frame_with_noise() {
        let msg: Vec<u8> = (0..1020usize).map(|i| ((i * 53 + 17) ^ 0x5A) as u8).collect();
        let mut rng = Rng(12345);
        let soft: Vec<(f32, f32)> = conv(&msg)
            .chunks(2)
            .map(|p| ((p[0] as f32 * 2.0 - 1.0) + 0.45 * rng.gauss(), (p[1] as f32 * 2.0 - 1.0) + 0.45 * rng.gauss()))
            .collect();
        assert_eq!(soft.len(), FRAME_SYMS);
        let bits = viterbi(&soft);
        let got: Vec<u8> = bits[..8 * msg.len()].chunks(8).map(|c| c.iter().fold(0, |a, &b| a << 1 | b)).collect();
        assert_eq!(got, msg);
    }

    #[test]
    fn radio_to_packets() {
        // frame 1: a 100-byte packet, then the start of a 1200-byte one; frame 2: the rest of it (no packet starts)
        let a: Vec<u8> = (0..100u32).map(|i| (i * 3) as u8).collect();
        let b: Vec<u8> = (0..1200u32).map(|i| (i * 7 + 1) as u8).collect();
        let mut body = vec![];
        body.extend((a.len() as u16).to_be_bytes());
        body.extend(&a);
        let last = body.len() as u16;
        body.extend((b.len() as u16).to_be_bytes());
        body.extend(&b);
        let mut f1 = header(1, 0, last);
        f1.extend(&body[..FRAME_DATA]);
        let mut f2 = header(2, NONE, NONE);
        f2.extend(&body[FRAME_DATA..]);
        f2.resize(892, 0);
        let mut rng = Rng(3);
        let mut syms: Vec<C> = (0..3000).map(|_| C::new(if rng.next() > 0.5 { 1.0 } else { -1.0 }, if rng.next() > 0.5 { 1.0 } else { -1.0 }).scale(0.7)).collect();
        syms.extend(frame_syms(&f1));
        syms.extend(frame_syms(&f2));
        syms.extend((0..200).map(|_| C::new(0.7, -0.7)));
        let iq = modulate(&syms, 1500.0, 0.25);
        let mut n = Ryfi::default();
        for c in iq.chunks(65536) {
            n.push("in", c, Meta { rate: 2e6, center: 435e6 });
        }
        let r: Vec<Value> = n.take().into_iter().map(|r| r.1).collect();
        assert_eq!(r.len(), 2, "{:?}", r.iter().map(|v| (&v["len"], &v["frame"])).collect::<Vec<_>>());
        let hex = |v: &[u8]| v.iter().map(|b| format!("{b:02x}")).collect::<String>();
        assert_eq!(r[0]["bytes"], hex(&a));
        assert_eq!((r[1]["bytes"].as_str(), r[1]["frame"].as_u64()), (Some(hex(&b).as_str()), Some(2)));
    }
}
