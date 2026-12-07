//! Reed-Solomon codes over GF(2^8) (dec.sat.fox, dec.ryfi), written here from the code's definition: syndromes,
//! Berlekamp-Massey with erasures, Chien search and Forney's formula. FoxTelem's RsCodeWord.java (a Java port of Phil
//! Karn's decoder released under CC BY-NC-SA, non-commercial terms) is not used; only the code parameters are taken from
//! the sources that name them.

/// A code: field polynomial, first consecutive root `fcr`, root spacing `prim` and `nroots` parity bytes. A codeword is
/// up to 255 bytes, data first and parity last; a shorter one is the shortened code (leading zeros dropped).
pub struct Rs {
    exp: [u8; 512],
    log: [u16; 256],
    fcr: usize,
    prim: usize,
    pub nroots: usize,
}

impl Rs {
    pub fn new(poly: u16, fcr: usize, prim: usize, nroots: usize) -> Self {
        let (mut exp, mut log) = ([0u8; 512], [0u16; 256]);
        let mut x: u16 = 1;
        for i in 0..255 {
            exp[i] = x as u8;
            exp[i + 255] = x as u8;
            log[x as usize] = i as u16;
            x <<= 1;
            if x & 0x100 != 0 {
                x ^= poly;
            }
        }
        Rs { exp, log, fcr, prim, nroots }
    }

    fn mul(&self, a: u8, b: u8) -> u8 {
        if a == 0 || b == 0 {
            0
        } else {
            self.exp[self.log[a as usize] as usize + self.log[b as usize] as usize]
        }
    }

    fn inv(&self, a: u8) -> u8 {
        self.exp[(255 - self.log[a as usize] as usize) % 255]
    }

    /// α^(k mod 255)
    fn pow(&self, k: usize) -> u8 {
        self.exp[k % 255]
    }

    /// p(x) at x, p[0] the constant term.
    fn eval(&self, p: &[u8], x: u8) -> u8 {
        p.iter().rev().fold(0, |acc, &c| self.mul(acc, x) ^ c)
    }

    fn syndromes(&self, cw: &[u8]) -> Vec<u8> {
        (0..self.nroots)
            .map(|j| {
                let x = self.pow(self.prim * (self.fcr + j));
                cw.iter().fold(0, |acc, &c| self.mul(acc, x) ^ c)
            })
            .collect()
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
        let s = self.syndromes(cw);
        if s.iter().all(|&v| v == 0) {
            return Some(0);
        }
        // β = α^prim; position i ↔ locator X = β^(n-1-i)
        let loc = |i: usize| self.pow(self.prim * (n - 1 - i));
        let rho = erasures.len();
        let mut lambda = vec![0u8; nr + 1];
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
        let mut b = lambda.clone();
        let mut l = rho;
        for r in rho..nr {
            let delta = (0..=r.min(nr)).fold(0, |acc, i| acc ^ self.mul(lambda[i], s[r - i]));
            // b ← x·b, unless replaced below
            let xb: Vec<u8> = std::iter::once(0).chain(b[..nr].iter().copied()).collect();
            if delta == 0 {
                b = xb;
                continue;
            }
            let t: Vec<u8> = lambda.iter().zip(&xb).map(|(&a, &c)| a ^ self.mul(delta, c)).collect();
            if 2 * l <= r + rho {
                l = r + 1 + rho - l;
                let di = self.inv(delta);
                b = lambda.iter().map(|&a| self.mul(a, di)).collect();
            } else {
                b = xb;
            }
            lambda = t;
        }
        let deg = (0..=nr).rev().find(|&i| lambda[i] != 0).unwrap_or(0);
        if deg == 0 || deg > nr {
            return None;
        }
        // Chien search over the codeword's positions
        let mut roots = vec![];
        for i in 0..n {
            let xinv = self.inv(loc(i));
            if self.eval(&lambda[..=deg], xinv) == 0 {
                roots.push(i);
            }
        }
        if roots.len() != deg {
            return None;
        }
        // Ω(x) = S(x)Λ(x) mod x^nr; Forney: Y = X^(1-fcr) Ω(X⁻¹) / Λ'(X⁻¹)
        let mut omega = vec![0u8; nr];
        for (i, o) in omega.iter_mut().enumerate() {
            for j in 0..=i.min(deg) {
                *o ^= self.mul(s[i - j], lambda[j]);
            }
        }
        let dl: Vec<u8> = (1..=deg).map(|i| if i % 2 == 1 { lambda[i] } else { 0 }).collect();
        let mut count = 0;
        for &i in &roots {
            let x = loc(i);
            let xinv = self.inv(x);
            let den = self.eval(&dl, xinv);
            if den == 0 {
                return None;
            }
            let lx = self.log[x as usize] as usize;
            let xp = self.pow((lx * (255 + 1 - self.fcr % 255)) % 255);
            let y = self.mul(self.mul(xp, self.eval(&omega, xinv)), self.inv(den));
            if y != 0 {
                cw[i] ^= y;
                count += 1;
            }
        }
        self.syndromes(cw).iter().all(|&v| v == 0).then_some(count)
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
}
