//! A Rust port of the receive side of codec2 (https://github.com/drowe67/codec2), the library FreeDV and FreeDATA run on:
//! the OFDM modem with its LDPC codes (700D, 700E and the datac data modes), the FDMDV modem (1600) and the Codec 2 700C
//! and 1300 speech decoders. Each file names the codec2 sources it follows.
//!
//! Copyright (C) 2009-2023 David Rowe, Steve Sampson, Bill Cowley (VK5DSP), Tomas Härdin, Jim Ahlstrom; codec2's LDPC
//! decoder after Matthew C. Valenti and Rohit Iyer Seshadri's Coded Modulation Library. codec2 is free software under the
//! GNU Lesser General Public License version 2.1, which allows this port to be distributed under the GNU General Public
//! License version 3 or later (LGPL-2.1 section 3), as this pack is.
//!
//! Reception only: the transmit halves here (`#[cfg(test)]`) exist to make test signals.

pub mod codebook;
pub mod fdmdv;
pub mod fdmdv_coeff;
pub mod ldpc;
pub mod ldpc_codes;
pub mod ofdm;
pub mod speech;

pub use crate::dsp::{fft, C};

/// The inverse of dsp::fft, unscaled like kiss_fft's (e^{+j}).
pub fn ifft(x: &mut [C]) {
    x.iter_mut().for_each(|v| *v = v.conj());
    fft(x);
    x.iter_mut().for_each(|v| *v = v.conj());
}

/// kiss_fftr: the first n/2+1 bins of a real signal's FFT.
pub fn fftr(x: &[f64]) -> Vec<C> {
    let mut b: Vec<C> = x.iter().map(|&v| C::new(v, 0.0)).collect();
    fft(&mut b);
    b.truncate(x.len() / 2 + 1);
    b
}

/// kiss_fftri: n real samples from n/2+1 bins (Hermitian), unscaled.
pub fn fftri(h: &[C], n: usize) -> Vec<f64> {
    let mut b = vec![C::default(); n];
    for k in 0..=n / 2 {
        b[k] = h[k];
        if k > 0 && k < n / 2 {
            b[n - k] = h[k].conj();
        }
    }
    ifft(&mut b);
    b.iter().map(|c| c.re).collect()
}

/// freedv_gen_crc16 (freedv_api.c): CRC-16/CCITT-FALSE.
pub fn crc16(d: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in d {
        let mut x = (crc >> 8) as u8 ^ b;
        x ^= x >> 4;
        crc = (crc << 8) ^ ((x as u16) << 12) ^ ((x as u16) << 5) ^ x as u16;
    }
    crc
}

/// freedv_pack: bits (MSB first) to bytes.
pub fn pack(bits: &[u8]) -> Vec<u8> {
    let mut b = vec![0u8; bits.len().div_ceil(8)];
    for (i, &v) in bits.iter().enumerate() {
        b[i / 8] |= (v & 1) << (7 - i % 8);
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fft_round_trip_and_crc() {
        let x: Vec<f64> = (0..16).map(|i| ((i * 7) % 5) as f64 - 2.0).collect();
        let back = fftri(&fftr(&x), 16);
        for (a, b) in x.iter().zip(&back) {
            assert!((a * 16.0 - b).abs() < 1e-3);
        }
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }
}
