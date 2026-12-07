//! dec.freedv: FreeDV digital voice from audio: 700D and 700E (OFDM, LDPC, Codec 2 700C) and 1600 (FDMDV, Golay,
//! Codec 2 1300). The modems and the codec are in codec2/; this node follows codec2's freedv_api.c (freedv_rx,
//! freedv_bits_to_speech) with the API defaults: squelch off, out of sync 1600 passes the input through at 0.25 and
//! the OFDM modes give silence. Not decoded: 2020 (LPCNet), RADE, the text channel.
//!
//! Copyright (C) 2015-2021 David Rowe, Jim Ahlstrom. LGPL-2.1, used here under GPL-3.0-or-later.
use super::afsk::Resampler;
use super::codec2::fdmdv::Rx1600;
use super::codec2::ofdm::{Rx, M700D, M700E};
use super::codec2::speech::{Decoder, Mode as Codec};
use super::codec2::C;
use crate::{Kind, Meta, Node};
use serde_json::Value;

pub const KIND: Kind = Kind { manifest: MANIFEST, make: |_| Box::new(FreeDv::new("700D")) };

const MANIFEST: &str = r#"{"kind": "dec.freedv", "v": 1, "family": "Operador", "category": "Decoder: Amateur radio", "name": "FreeDV",
  "help": "FreeDV digital voice from USB audio: 700D, 700E, 1600", "icon": "audio-lines", "impl": "host",
  "inputs": [{"id": "in", "type": "audio"}], "outputs": [{"id": "out", "type": "audio"}],
  "params": [{"id": "mode", "type": "enum", "name": "Mode", "default": "700D", "options": [{"id": "1600", "name": "1600"}, {"id": "700D", "name": "700D"}, {"id": "700E", "name": "700E"}]}],
  "requires": {"tx": "never"}, "cost": "medium", "aliases": ["freedv", "codec2", "700d", "1600", "digital voice"]}"#;

const FS: f64 = 8000.0;

enum Modem {
    Ofdm(Box<Rx>),
    Fdmdv(Box<Rx1600>),
    Off,
}

pub struct FreeDv {
    modem: Modem,
    codec: Decoder,
    rs: Option<Resampler>,
    fifo: Vec<f32>,
    pcm: Vec<f32>,
}

impl FreeDv {
    fn new(mode: &str) -> FreeDv {
        let (modem, codec) = match mode {
            "700D" => (Modem::Ofdm(Box::new(Rx::new(&M700D, false))), Codec::C700),
            "700E" => (Modem::Ofdm(Box::new(Rx::new(&M700E, false))), Codec::C700),
            "1600" => (Modem::Fdmdv(Box::default()), Codec::C1300),
            _ => (Modem::Off, Codec::C700),
        };
        FreeDv { modem, codec: Decoder::new(codec), rs: None, fifo: vec![], pcm: vec![] }
    }

    fn nin(&self) -> usize {
        match &self.modem {
            Modem::Ofdm(rx) => rx.nin(),
            Modem::Fdmdv(rx) => rx.nin(),
            Modem::Off => usize::MAX,
        }
    }

    /// One modem frame (freedv_rx + freedv_bits_to_speech).
    fn frame(&mut self, x: &[f32]) {
        let c: Vec<C> = x.iter().map(|&v| C::new(v as f64, 0.0)).collect();
        let nb = self.codec.bits_per_frame();
        let codec = &mut self.codec;
        let pcm = &mut self.pcm;
        let mut speak = |bits: &[u8]| {
            for f in bits.chunks_exact(nb) {
                pcm.extend(codec.decode(f).iter().map(|v| (v / 32768.0) as f32));
            }
        };
        match &mut self.modem {
            Modem::Ofdm(rx) => {
                let p = rx.step(&c);
                match p {
                    Some(p) => speak(&p.bits),
                    None if !rx.sync() => pcm.extend(std::iter::repeat_n(0.0, x.len())),
                    None => {}
                }
            }
            Modem::Fdmdv(rx) => {
                let r = rx.step(&c);
                match r {
                    Some((bits, _txt)) => speak(&bits),
                    None if !rx.modem.sync => pcm.extend(x.iter().map(|v| 0.25 * v)),
                    None => {}
                }
            }
            Modem::Off => {}
        }
    }
}

impl Node for FreeDv {
    fn push(&mut self, _port: &str, x: &[f32], meta: Meta) {
        if meta.rate < 4000.0 || matches!(self.modem, Modem::Off) {
            return;
        }
        if self.rs.as_ref().is_none_or(|r| r.rate != meta.rate) {
            self.rs = Some(Resampler::new(meta.rate, FS, 3800.0));
        }
        let x: Vec<f32> = x.iter().map(|&v| if v.is_finite() { v.clamp(-1e3, 1e3) } else { 0.0 }).collect();
        self.rs.as_mut().unwrap().run(&x, &mut self.fifo);
        let mut at = 0;
        loop {
            let n = self.nin();
            if self.fifo.len() - at < n {
                break;
            }
            let chunk = self.fifo[at..at + n].to_vec();
            at += n;
            self.frame(&chunk);
        }
        self.fifo.drain(..at);
    }

    fn take(&mut self) -> Vec<(String, Value)> {
        vec![]
    }

    fn param(&mut self, id: &str, v: &Value) {
        if id == "mode" {
            *self = FreeDv::new(v.as_str().unwrap_or("700D"));
        }
    }

    fn pcm(&mut self) -> Option<(f64, Vec<f32>)> {
        (!self.pcm.is_empty()).then(|| (FS, std::mem::take(&mut self.pcm)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nodes::codec2::fdmdv::Tx1600;
    use crate::nodes::codec2::ofdm::tests::channel;
    use crate::nodes::codec2::ofdm::tx_packet;

    /// One repeated voiced frame per mode, at 48 kHz through the modem and a channel with noise, offset, drift and
    /// clock error: once in sync the node speaks at the level and pitch the codec gives for that frame.
    #[test]
    fn freedv_node_speaks_what_was_sent() {
        let rms = |x: &[f32]| (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt();
        for mode in ["700D", "700E", "1600"] {
            let (codec, frame): (Codec, Vec<u8>) = if mode == "1600" {
                // voiced ×4, Wo index 40, energy index 20, LSP indexes 8,8,8,8,8,8,8,4,4,2
                let mut b = vec![1, 1, 1, 1];
                for (v, n) in [(40usize, 7), (20, 5), (8, 4), (8, 4), (8, 4), (8, 4), (8, 4), (8, 4), (8, 4), (4, 3), (4, 3), (2, 2)] {
                    b.extend((0..n).rev().map(|i| ((v >> i) & 1) as u8));
                }
                (Codec::C1300, b)
            } else {
                // VQ 100/200, energy index 10, Wo index 32
                let v = (100usize << 19) | (200 << 10) | (10 << 6) | 32;
                (Codec::C700, (0..28).rev().map(|i| ((v >> i) & 1) as u8).collect())
            };
            let n = 120;
            let sig: Vec<C> = match mode {
                "1600" => {
                    let mut tx = Tx1600::default();
                    (0..n).flat_map(|_| tx.frame(&frame)).collect()
                }
                _ => {
                    let (m, per) = if mode == "700D" { (&M700D, 4) } else { (&M700E, 2) };
                    (0..n / per).flat_map(|_| tx_packet(m, &frame.repeat(per), &[0; 4])).collect()
                }
            };
            let x8 = channel(&sig, 12.0, 0.1, 50.0, 10.0, 8);
            let x48: Vec<f32> = x8.iter().flat_map(|&v| std::iter::repeat_n(v, 6)).collect();
            let mut node = FreeDv::new(mode);
            let mut out = vec![];
            for b in x48.chunks(4800) {
                node.push("in", b, Meta { rate: 48000.0, center: 0.0 });
                if let Some((r, p)) = node.pcm() {
                    assert_eq!(r, 8000.0);
                    out.extend(p);
                }
            }
            assert!(out.iter().all(|v| v.is_finite() && v.abs() <= 1.0), "{mode}");
            let mut d = Decoder::new(codec);
            let clean: Vec<f32> = (0..20).flat_map(|_| d.decode(&frame)).map(|v| (v / 32768.0) as f32).collect();
            let want = rms(&clean[clean.len() / 2..]);
            // the middle of the transmission (the channel pads 0.5 s of silence at each end)
            let mid = &out[out.len() / 3..out.len() * 2 / 3];
            let got = rms(mid);
            assert!(got > want * 0.8 && got < want * 1.25, "{mode}: rms {got} vs {want}");
        }
    }

    #[test]
    fn every_mode_survives_noise() {
        let mut rng = crate::dsp::Rng(6);
        for mode in ["1600", "700D", "700E", "2020"] {
            let mut n = FreeDv::new(mode);
            let x: Vec<f32> = (0..48000).map(|i| if i % 6000 < 3000 { 0.5 * rng.gauss() } else { (i as f32 * 0.37).sin() }).collect();
            n.push("in", &x, Meta { rate: 16000.0, center: 0.0 });
            assert!(n.pcm().is_none_or(|(_, p)| p.iter().all(|v| v.is_finite() && v.abs() <= 1.0)));
        }
    }
}
