//! Reed-Solomon codes over GF(2^8) (dec.sat.fox, dec.ryfi), written here from the code's definition: syndromes,
//! Berlekamp-Massey with erasures, Chien search and Forney's formula. FoxTelem's RsCodeWord.java (a Java port of Phil
//! Karn's decoder released under CC BY-NC-SA, non-commercial terms) is not used; only the code parameters are taken from
//! the sources that name them.

/// A code: field polynomial, first consecutive root `fcr`, root spacing `prim` and `nroots` parity bytes. A codeword is
/// up to 255 bytes, data first and parity last; a shorter one is the shortened code (leading zeros dropped).
pub struct Rs {
    exp: [u8; 512],
    log: [u8; 256],
    inv_tbl: [u8; 256],
    mul_root: Vec<[u8; 256]>,
    fcr: usize,
    prim: usize,
    pub nroots: usize,
}

impl Rs {
    pub fn new(poly: u16, fcr: usize, prim: usize, nroots: usize) -> Self {
        let (mut exp, mut log, mut inv_tbl) = ([0u8; 512], [0u8; 256], [0u8; 256]);
        let mut x: u16 = 1;
        for i in 0..255 {
            exp[i] = x as u8;
            exp[i + 255] = x as u8;
            log[x as usize] = i as u8;
            x <<= 1;
            if x & 0x100 != 0 {
                x ^= poly;
            }
        }
        for a in 1..256usize {
            inv_tbl[a] = exp[(255 - log[a] as usize) % 255];
        }
        let mul_root = (0..nroots)
            .map(|j| {
                let r = exp[(prim * (fcr + j)) % 255];
                let lr = log[r as usize] as usize;
                let mut t = [0u8; 256];
                if r != 0 {
                    for a in 1..256usize {
                        t[a] = exp[log[a] as usize + lr];
                    }
                }
                t
            })
            .collect();
        Rs { exp, log, inv_tbl, mul_root, fcr, prim, nroots }
    }

    #[inline]
    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        }
    }

    #[inline]
    fn inv(&self, a: u8) -> u8 {
        self.inv_tbl[a as usize]
    }

    /// α^(k mod 255)
    #[inline]
    fn pow(&self, k: usize) -> u8 {
        self.exp[k % 255]
    }

    /// p(x) at x, p[0] the constant term.
    #[inline]
    fn eval(&self, p: &[u8], x: u8) -> u8 {
        if x == 0 {
            return p.first().copied().unwrap_or(0);
        }
        let lx = self.log[x as usize] as usize;
        let mut acc = 0u8;
        for &c in p.iter().rev() {
            acc = if acc == 0 { c } else { self.exp[self.log[acc as usize] as usize + lx] ^ c };
        }
        acc
    }

    fn syndromes_into(&self, cw: &[u8], out: &mut [u8]) -> bool {
        let nr = self.nroots;
        let mut nonzero = 0u8;
        let mut j = 0;
        while j + 4 <= nr {
            let t0 = &self.mul_root[j];
            let t1 = &self.mul_root[j + 1];
            let t2 = &self.mul_root[j + 2];
            let t3 = &self.mul_root[j + 3];
            let (mut s0, mut s1, mut s2, mut s3) = (0u8, 0u8, 0u8, 0u8);
            for &c in cw {
                s0 = t0[s0 as usize] ^ c;
                s1 = t1[s1 as usize] ^ c;
                s2 = t2[s2 as usize] ^ c;
                s3 = t3[s3 as usize] ^ c;
            }
            out[j] = s0;
            out[j + 1] = s1;
            out[j + 2] = s2;
            out[j + 3] = s3;
            nonzero |= s0 | s1 | s2 | s3;
            j += 4;
        }
        while j < nr {
            let t = &self.mul_root[j];
            let mut s = 0u8;
            for &c in cw {
                s = t[s as usize] ^ c;
            }
            out[j] = s;
            nonzero |= s;
            j += 1;
        }
        nonzero == 0
    }

    fn syndromes_zero(&self, cw: &[u8]) -> bool {
        let nr = self.nroots;
        let mut j = 0;
        while j + 4 <= nr {
            let t0 = &self.mul_root[j];
            let t1 = &self.mul_root[j + 1];
            let t2 = &self.mul_root[j + 2];
            let t3 = &self.mul_root[j + 3];
            let (mut s0, mut s1, mut s2, mut s3) = (0u8, 0u8, 0u8, 0u8);
            for &c in cw {
                s0 = t0[s0 as usize] ^ c;
                s1 = t1[s1 as usize] ^ c;
                s2 = t2[s2 as usize] ^ c;
                s3 = t3[s3 as usize] ^ c;
            }
            if (s0 | s1 | s2 | s3) != 0 {
                return false;
            }
            j += 4;
        }
        while j < nr {
            let t = &self.mul_root[j];
            let mut s = 0u8;
            for &c in cw {
                s = t[s as usize] ^ c;
            }
            if s != 0 {
                return false;
            }
            j += 1;
        }
        true
    }

    /// The parity of `data` (encoder for tests and transmit-side checks).
    pub fn parity(&self, data: &[u8]) -> Vec<u8> {
        // g(x) = Π (x - β^(fcr+j)), g[0] the highest power
        let mut g = vec![1u8];
        for j in 0..self.nroots {
            let r = self.pow(self.prim * (self.fcr + j));
            let mut h = vec![0u8; g.len() + 1];
            for (i, &c) in g.iter().enumerate() {
                h[i] ^= c;
                h[i + 1] ^= self.mul(c, r);
            }
            g = h;
        }
        let mut rem = vec![0u8; self.nroots];
        for &d in data {
            let f = d ^ rem[0];
            rem.rotate_left(1);
            rem[self.nroots - 1] = 0;
            for (k, r) in rem.iter_mut().enumerate() {
                *r ^= self.mul(f, g[k + 1]);
            }
        }
        rem
    }

    /// Corrects `cw` in place; `erasures` are indices into it. The number of bytes corrected, or None when the errors
    /// are beyond the code.
    pub fn decode(&self, cw: &mut [u8], erasures: &[usize]) -> Option<usize> {
        let (n, nr) = (cw.len(), self.nroots);
        if n > 255 || n <= nr || erasures.len() > nr {
            return None;
        }
        let mut s = [0u8; 256];
        if self.syndromes_into(cw, &mut s) {
            return Some(0);
        }
        // β = α^prim; position i ↔ locator X = β^(n-1-i)
        let loc = |i: usize| self.pow(self.prim * (n - 1 - i));
        let rho = erasures.len();
        let mut lambda = [0u8; 256];
        let mut b = [0u8; 256];
        let mut t = [0u8; 256];
        lambda[0] = 1;
        for &e in erasures {
            if e >= n {
                return None;
            }
            let x = loc(e);
            for j in (1..=nr).rev() {
                lambda[j] ^= self.mul(lambda[j - 1], x);
            }
        }
        b[..=nr].copy_from_slice(&lambda[..=nr]);
        let mut l = rho;
        for r in rho..nr {
            let mut delta = 0u8;
            for i in 0..=r {
                let li = lambda[i];
                let sri = s[r - i];
                if li != 0 && sri != 0 {
                    delta ^= self.exp[self.log[li as usize] as usize + self.log[sri as usize] as usize];
                }
            }
            if delta == 0 {
                b.copy_within(0..nr, 1);
                b[0] = 0;
                continue;
            }
            t[0] = lambda[0];
            let ld = self.log[delta as usize] as usize;
            for j in 1..=nr {
                let bj = b[j - 1];
                t[j] = if bj == 0 { lambda[j] } else { lambda[j] ^ self.exp[ld + self.log[bj as usize] as usize] };
            }
            if 2 * l <= r + rho {
                l = r + 1 + rho - l;
                let ldi = self.log[self.inv(delta) as usize] as usize;
                for j in 0..=nr {
                    let lj = lambda[j];
                    b[j] = if lj == 0 { 0 } else { self.exp[ldi + self.log[lj as usize] as usize] };
                }
            } else {
                b.copy_within(0..nr, 1);
                b[0] = 0;
            }
            lambda[..=nr].copy_from_slice(&t[..=nr]);
        }
        let deg = (0..=nr).rev().find(|&i| lambda[i] != 0).unwrap_or(0);
        if deg == 0 || deg > nr {
            return None;
        }
        // Chien search over the codeword's positions in log domain, tracking even and odd terms separately.
        let mut even_log = [0u16; 128];
        let mut even_step = [0u16; 128];
        let mut neven = 0usize;
        let mut odd_log = [0u16; 128];
        let mut odd_step = [0u16; 128];
        let mut nodd = 0usize;
        let xinv0_log = (255 - (self.prim * (n - 1)) % 255) % 255;
        for j in 1..=deg {
            let c = lambda[j];
            if c != 0 {
                let lg = ((self.log[c as usize] as usize + xinv0_log * j) % 255) as u16;
                let step = ((self.prim * j) % 255) as u16;
                if j & 1 == 1 {
                    odd_log[nodd] = lg;
                    odd_step[nodd] = step;
                    nodd += 1;
                } else {
                    even_log[neven] = lg;
                    even_step[neven] = step;
                    neven += 1;
                }
            }
        }
        let lam0 = lambda[0];
        let mut roots = [0usize; 256];
        let mut root_odd = [0u8; 256];
        let mut nroots_found = 0usize;
        for i in 0..n {
            let mut even = lam0;
            for k in 0..neven {
                let lg = even_log[k] as usize;
                even ^= self.exp[lg];
                let next = lg + even_step[k] as usize;
                even_log[k] = (if next >= 255 { next - 255 } else { next }) as u16;
            }
            let mut odd = 0u8;
            for k in 0..nodd {
                let lg = odd_log[k] as usize;
                odd ^= self.exp[lg];
                let next = lg + odd_step[k] as usize;
                odd_log[k] = (if next >= 255 { next - 255 } else { next }) as u16;
            }
            if even == odd {
                roots[nroots_found] = i;
                root_odd[nroots_found] = odd;
                nroots_found += 1;
            }
        }
        if nroots_found != deg {
            return None;
        }
        // Ω(x) = S(x)Λ(x) mod x^nr; Forney: Y = X^(1-fcr) Ω(X⁻¹) / Λ'(X⁻¹) = X^(-fcr) Ω(X⁻¹) / odd
        let mut omega = [0u8; 256];
        for j in 0..=deg {
            let lj = lambda[j];
            if lj != 0 {
                let llj = self.log[lj as usize] as usize;
                for i in j..nr {
                    let sij = s[i - j];
                    if sij != 0 {
                        omega[i] ^= self.exp[llj + self.log[sij as usize] as usize];
                    }
                }
            }
        }
        let fcr_neg = (255 - self.fcr % 255) % 255;
        let mut count = 0;
        for r in 0..nroots_found {
            let i = roots[r];
            let odd = root_odd[r];
            if odd == 0 {
                return None;
            }
            let x = loc(i);
            let xinv = self.inv(x);
            let lx = self.log[x as usize] as usize;
            let xp = self.pow((lx * fcr_neg) % 255);
            let y = self.mul(self.mul(xp, self.eval(&omega[..nr], xinv)), self.inv(odd));
            if y != 0 {
                cw[i] ^= y;
                count += 1;
            }
        }
        self.syndromes_zero(cw).then_some(count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn corrects_errors_and_erasures_in_shortened_codewords() {
        // the CCSDS parameters FoxTelem names (conventional basis) and libcorrect's (fcr 1, prim 1)
        for (fcr, prim) in [(112, 11), (1, 1)] {
            let rs = Rs::new(0x187, fcr, prim, 32);
            let data: Vec<u8> = (0..64u32).map(|i| (i * 37 + 11) as u8).collect();
            let mut cw = data.clone();
            cw.extend(rs.parity(&data));
            assert_eq!(rs.decode(&mut cw.clone(), &[]), Some(0));
            let mut bad = cw.clone();
            for k in 0..16 {
                bad[k * 5] ^= 0x5A;
            }
            assert_eq!(rs.decode(&mut bad, &[]), Some(16), "fcr {fcr}");
            assert_eq!(bad, cw);
            // 10 errors + 12 erasures: 2·10 + 12 = 32
            let mut bad = cw.clone();
            let er: Vec<usize> = (0..12).map(|k| 3 + k * 7).collect();
            for &e in &er {
                bad[e] = 0;
            }
            for k in 0..10 {
                bad[90 - k * 2] ^= 0x33;
            }
            assert!(rs.decode(&mut bad, &er).is_some());
            assert_eq!(bad, cw);
            let mut bad = cw.clone();
            for k in 0..17 {
                bad[k * 5] ^= 0xA5;
            }
            assert!(rs.decode(&mut bad, &[]).is_none() || bad != cw);
        }
    }

    #[test]
    fn full_255_codewords_at_0_8_16_and_17_errors() {
        for (fcr, prim) in [(112, 11), (1, 1)] {
            let rs = Rs::new(0x187, fcr, prim, 32);
            let data: Vec<u8> = (0..223usize).map(|i| ((i * 37 + 11) & 0xFF) as u8).collect();
            let mut cw = data.clone();
            cw.extend(rs.parity(&data));
            for nerrs in [0usize, 8, 16] {
                let mut bad = cw.clone();
                for k in 0..nerrs {
                    bad[(k * 13 + 3) % 255] ^= (0x31u8.wrapping_add((k as u8).wrapping_mul(17))) | 1;
                }
                assert_eq!(rs.decode(&mut bad, &[]), Some(nerrs), "fcr {fcr} nerrs {nerrs}");
                assert_eq!(bad, cw);
            }
            let mut uncorr = cw.clone();
            for k in 0..17 {
                uncorr[(k * 13 + 3) % 255] ^= (0x31u8.wrapping_add((k as u8).wrapping_mul(17))) | 1;
            }
            assert!(rs.decode(&mut uncorr, &[]).is_none() || uncorr != cw);
        }
    }
}
