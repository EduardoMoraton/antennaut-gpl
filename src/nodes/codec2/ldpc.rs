//! LDPC decoding as codec2 does it: mpdecode_core.c (sum-product decoder after Matthew C. Valenti and Rohit Iyer
//! Seshadri's Coded Modulation Library, its QPSK symbol likelihoods Demod2D/Somap), interldpc.c (unused data bits as
//! known 1s, codec2's LDPC_PROT_2020 path, which every mode here takes) and gp_interleaver.c (golden-prime interleaver).
//! Copyright (C) 2016-2020 David Rowe; CML (C) 2006 Matthew C. Valenti. LGPL-2.1, used here under GPL-3.0-or-later.
use super::C;

/// One of codec2's codes (ldpc_codes.c): `h_rows` as in its `<code>.c`.
pub struct Code {
    pub name: &'static str,
    pub n: usize,
    pub m: usize,
    pub row_weight: usize,
    pub max_iter: usize,
    pub h_rows: &'static [u16],
}

/// The decoder graph of a code (mpdecode_core.c init_c_v_nodes, for codes whose parity part is the accumulator: all of
/// codec2's "H1, shift 0" codes), with `data_bits` of its k data bits in use (the rest known 1s).
pub struct Ldpc {
    pub code: &'static Code,
    pub data_bits: usize,
    /// per check node: (variable, that variable's edge slot); edges are flat indexes into `vmsg`/`cmsg`
    c_edges: Vec<Vec<(usize, usize)>>,
    v_edges: Vec<Vec<(usize, usize)>>,
}

/// phi0 of mpdecode_core.c (its USE_ORIGINAL_PHI0 form): ln((e^x+1)/(e^x-1)) with its clamps.
fn phi0(x: f64) -> f64 {
    if x > 10.0 {
        0.0
    } else if x < 9.08e-5 {
        10.0
    } else if x > 9.0 {
        1.6881e-4
    } else if x > 8.0 {
        4.5887e-4
    } else if x > 7.0 {
        1.2473e-3
    } else if x > 6.0 {
        3.3906e-3
    } else if x > 5.0 {
        9.2168e-3
    } else {
        let z = x.exp();
        ((z + 1.0) / (z - 1.0)).ln()
    }
}

const AJIAN: f64 = -0.249_041_63;
const TJIAN: f64 = 2.506_817_4;

/// The linear-log-MAP max* of mpdecode_core.c.
fn max_star0(d1: f64, d2: f64) -> f64 {
    let diff = d2 - d1;
    if diff > TJIAN {
        d2
    } else if diff < -TJIAN {
        d1
    } else if diff > 0.0 {
        d2 + AJIAN * (diff - TJIAN)
    } else {
        d1 - AJIAN * (diff + TJIAN)
    }
}

impl Ldpc {
    pub fn new(code: &'static Code, data_bits: usize) -> Ldpc {
        let (n, m) = (code.n, code.m);
        let k = n - m;
        // check node j: its data bits (H_rows), then parity j-1 (not for j = 0) and parity j
        let mut c_vars: Vec<Vec<usize>> = (0..m)
            .map(|j| {
                let mut v: Vec<usize> = (0..code.row_weight).map(|i| code.h_rows[j + i * m] as usize).filter(|&x| x > 0 && x <= k).map(|x| x - 1).collect();
                if j > 0 {
                    v.push(k + j - 1);
                }
                v.push(k + j);
                v
            })
            .collect();
        let mut v_checks: Vec<Vec<usize>> = vec![vec![]; n];
        for (j, vs) in c_vars.iter().enumerate() {
            for &v in vs {
                v_checks[v].push(j);
            }
        }
        // flat edge numbering by variable node; each check keeps (variable, edge)
        let mut base = vec![0; n + 1];
        for i in 0..n {
            base[i + 1] = base[i] + v_checks[i].len();
        }
        let c_edges: Vec<Vec<(usize, usize)>> = c_vars
            .iter_mut()
            .enumerate()
            .map(|(j, vs)| vs.iter().map(|&v| (v, base[v] + v_checks[v].iter().position(|&c| c == j).unwrap_or(0))).collect())
            .collect();
        // and each variable its edge's slot in the check's list
        let mut v_edges: Vec<Vec<(usize, usize)>> = v_checks.iter().map(|cs| vec![(0, 0); cs.len()]).collect();
        for (j, es) in c_edges.iter().enumerate() {
            for (slot, &(v, e)) in es.iter().enumerate() {
                v_edges[v][e - base[v]] = (j, slot);
            }
        }
        Ldpc { code, data_bits: data_bits.min(k), c_edges, v_edges }
    }

    /// interldpc.c ldpc_decode_frame + mpdecode_core.c run_ldpc_decoder/SumProduct. `llr`: the used data bits then the
    /// parity bits (positive = 0). Returns the decoded data bits in use and whether every parity check holds.
    pub fn decode(&self, llr: &[f64]) -> (Vec<u8>, bool) {
        let (n, m) = (self.code.n, self.code.m);
        let k = n - m;
        let mut input = vec![-100.0f64; n]; // unused data bits: known 1s
        for i in 0..n {
            if i < self.data_bits {
                input[i] = llr.get(i).copied().unwrap_or(0.0);
            } else if i >= k {
                input[i] = llr.get(i - (k - self.data_bits)).copied().unwrap_or(0.0);
            }
        }
        let edges: usize = self.v_edges.iter().map(|v| v.len()).sum();
        let mut vmsg = vec![0f64; edges];
        let mut vsign = vec![false; edges];
        let mut cmsg: Vec<Vec<f64>> = self.c_edges.iter().map(|c| vec![0.0; c.len()]).collect();
        let mut e = 0;
        for (i, ve) in self.v_edges.iter().enumerate() {
            for _ in ve {
                vmsg[e] = phi0(input[i].abs());
                vsign[e] = input[i] < 0.0;
                e += 1;
            }
        }
        let mut bits = vec![0u8; n];
        let mut ok = false;
        for _ in 0..self.code.max_iter {
            let mut satisfied = 0;
            for (j, ce) in self.c_edges.iter().enumerate() {
                let (mut sign, mut sum) = (false, 0.0);
                for &(_, e) in ce {
                    sum += vmsg[e];
                    sign ^= vsign[e];
                }
                if !sign {
                    satisfied += 1;
                }
                for (slot, &(_, e)) in ce.iter().enumerate() {
                    let p = phi0(sum - vmsg[e]);
                    cmsg[j][slot] = if sign ^ vsign[e] { -p } else { p };
                }
            }
            let mut e = 0;
            let mut ones = 0;
            for (i, ve) in self.v_edges.iter().enumerate() {
                let q = input[i] + ve.iter().map(|&(c, s)| cmsg[c][s]).sum::<f64>();
                bits[i] = (q < 0.0) as u8;
                if i < k {
                    ones += bits[i] as usize;
                }
                for &(c, s) in ve {
                    let t = q - cmsg[c][s];
                    vmsg[e] = phi0(t.abs());
                    vsign[e] = t <= 0.0;
                    e += 1;
                }
            }
            // SumProduct stops on an all-zero data word (its `data` is zeros) or when every check holds
            if satisfied == m {
                ok = true;
                break;
            }
            if ones == 0 {
                break;
            }
        }
        bits.truncate(self.data_bits);
        (bits, ok)
    }

    /// mpdecode_core.c encode (accumulator parity), unused data bits as 1s: used data bits then parity.
    #[cfg(test)]
    pub fn encode(&self, data: &[u8]) -> Vec<u8> {
        let (n, m) = (self.code.n, self.code.m);
        let mut full = vec![1u8; n - m];
        full[..self.data_bits].copy_from_slice(&data[..self.data_bits]);
        let mut out = data[..self.data_bits].to_vec();
        let mut prev = 0;
        for p in 0..m {
            let mut par = 0;
            for i in 0..self.code.row_weight {
                let ind = self.code.h_rows[p + i * m] as usize;
                if ind > 0 {
                    par += full[ind - 1];
                }
            }
            prev = (par + prev) & 1;
            out.push(prev);
        }
        out
    }
}

/// mpdecode_core.c symbols_to_llrs (Demod2D + Somap for QPSK, codec2's `S_matrix`).
pub fn symbols_to_llrs(syms: &[C], amps: &[f64], esno: f64, mean_amp: f64) -> Vec<f64> {
    const S: [C; 4] = [C::new(1.0, 0.0), C::new(0.0, 1.0), C::new(0.0, -1.0), C::new(-1.0, 0.0)];
    let ma = if mean_amp > 0.0 { mean_amp } else { 1e-12 };
    let mut llr = Vec::with_capacity(syms.len() * 2);
    for (r, &f) in syms.iter().zip(amps) {
        let (mut num, mut den) = ([-1e6f64; 2], [-1e6f64; 2]);
        for (i, s) in S.iter().enumerate() {
            let (er, ei) = (r.re / ma - f * s.re / ma, r.im / ma - f * s.im / ma);
            let metric = -esno * (er * er + ei * ei);
            for (k, mask) in [2usize, 1].into_iter().enumerate() {
                if mask & i != 0 {
                    num[k] = max_star0(num[k], metric);
                } else {
                    den[k] = max_star0(den[k], metric);
                }
            }
        }
        llr.push(-(num[0] - den[0]));
        llr.push(-(num[1] - den[1]));
    }
    llr
}

/// gp_interleaver.c choose_interleaver_b.
fn interleaver_b(n: usize) -> usize {
    let is_prime = |x: usize| (2..x).all(|i| x % i != 0);
    let mut b = (n as f64 / 1.62).floor() as usize + 1;
    while !is_prime(b) {
        b += 1;
    }
    b
}

/// gp_deinterleave_comp / _float.
pub fn deinterleave<T: Copy>(x: &[T]) -> Vec<T> {
    let n = x.len();
    let b = interleaver_b(n);
    (0..n).map(|i| x[(b * i) % n]).collect()
}

#[cfg(test)]
pub fn interleave<T: Copy + Default>(x: &[T]) -> Vec<T> {
    let n = x.len();
    let b = interleaver_b(n);
    let mut o = vec![T::default(); n];
    for i in 0..n {
        o[(b * i) % n] = x[i];
    }
    o
}

#[cfg(test)]
mod tests {
    use super::super::ldpc_codes::*;
    use super::*;

    #[test]
    fn every_code_corrects_a_noisy_word() {
        let mut rng = crate::dsp::Rng(5);
        for (code, used) in [(&HRA_112_112, 112), (&HRA_56_56, 40), (&H_128_256_5, 128), (&H_256_512_4, 128), (&H_1024_2048_4F, 448), (&H_4096_8192_3D, 4096)] {
            let l = Ldpc::new(code, used);
            let data: Vec<u8> = (0..used).map(|_| (rng.next() > 0.5) as u8).collect();
            let cw = l.encode(&data);
            // BPSK at Es/N0 ~ 3 dB: LLR = 4 Es/N0 · y
            let llr: Vec<f64> = cw.iter().map(|&b| 4.0 * (if b == 0 { 1.0 } else { -1.0 } + 0.6 * rng.gauss() as f64)).collect();
            let raw = llr.iter().zip(&cw).filter(|(v, &b)| (**v < 0.0) != (b == 1)).count();
            let (got, ok) = l.decode(&llr);
            assert!(raw > 0, "{}", code.name);
            assert!(ok && got == data, "{} raw errors {raw}", code.name);
        }
        let x: Vec<u32> = (0..4096).collect();
        assert_eq!(deinterleave(&interleave(&x)), x);
    }
}
