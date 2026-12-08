//! Every decoder of the pack. Each module names its GPL source; add one here and in KINDS.
use crate::Kind;

pub mod afsk;
pub mod bits;
pub mod cf06;
pub mod chirpchat;
pub mod codec2;
pub mod css;
pub mod dfm;
pub mod dmr;
pub mod dmrtrunk;
pub mod edacs;
pub mod elrs;
pub mod fleetsync;
pub mod fox;
pub mod flex;
pub mod freedata;
pub mod freedv;
pub mod fst4;
pub mod golay;
pub mod horus;
pub mod js8;
pub mod jtty;
pub mod lms6;
pub mod lojack;
pub mod ltr;
pub mod m10;
pub mod mdc1200;
pub mod mobitex;
pub mod meisei;
pub mod mrz;
pub mod msk144;
pub mod mt63;
pub mod mts01;
pub mod pack77;
pub mod q65;
pub mod rs;
pub mod rs92;
pub mod rsid;
pub mod ryfi;
pub mod smartnet;
pub mod sonde;
pub mod srsc50;
pub mod tait1200;
pub mod throb;
pub mod wsjt;
pub mod wxr301;
pub mod x2tdma;

macro_rules! kinds {
    ($($k:expr),* $(,)?) => {
        #[cfg(not(test))]
        pub static KINDS: &[Kind] = &[$($k),*];
        #[cfg(test)]
        pub static KINDS: &[Kind] = &[$($k,)* Kind { manifest: TEST_COUNT, make: |_| Box::new(Count { every: 1, n: 0, out: vec![] }) }];
    };
}

kinds![dfm::KIND, m10::KIND, rs92::KIND, lms6::KIND, flex::KIND, golay::KIND, edacs::KIND, smartnet::KIND, mdc1200::KIND, fleetsync::KIND, ltr::KIND, tait1200::KIND, lojack::KIND, meisei::KIND, mrz::KIND, mts01::KIND, cf06::KIND_CF06, cf06::KIND_GTH6, wxr301::KIND, srsc50::KIND, rsid::KIND, throb::KIND, horus::KIND, mt63::KIND, dmrtrunk::KIND_CAPPLUS, dmrtrunk::KIND_CONNECTPLUS, dmrtrunk::KIND_CAPMAX, dmrtrunk::KIND_HYTERA_XPT, x2tdma::KIND, freedv::KIND, freedata::KIND, chirpchat::KIND, fox::KIND, mobitex::KIND, elrs::KIND, ryfi::KIND, fst4::KIND, msk144::KIND, js8::KIND, q65::KIND, jtty::KIND];

/// A node for the ABI tests: a record every `every` samples.
#[cfg(test)]
const TEST_COUNT: &str = r#"{"kind": "test.count", "v": 1, "family": "Operador", "category": "Test", "name": "Count", "impl": "host",
  "inputs": [{"id": "in", "type": "real"}], "outputs": [{"id": "out", "type": "messages"}], "params": [{"id": "every", "type": "number", "name": "Every", "default": 1}]}"#;

#[cfg(test)]
struct Count {
    every: u64,
    n: u64,
    out: Vec<(String, serde_json::Value)>,
}

#[cfg(test)]
impl crate::Node for Count {
    fn push(&mut self, _port: &str, x: &[f32], _meta: crate::Meta) {
        for _ in x {
            self.n += 1;
            if self.n % self.every == 0 {
                self.out.push(("out".into(), serde_json::json!({ "n": self.n })));
            }
        }
    }
    fn take(&mut self) -> Vec<(String, serde_json::Value)> {
        std::mem::take(&mut self.out)
    }
    fn param(&mut self, id: &str, v: &serde_json::Value) {
        if id == "every" {
            self.every = v.as_u64().unwrap_or(1).max(1);
        }
    }
}
