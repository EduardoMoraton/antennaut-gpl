//! Antennaut GPL pack. Decoders that exist only as GPL code, ported to Rust and kept apart from Antennaut: this crate
//! builds its own WebAssembly module, which Antennaut loads in its own Web Worker and talks to by messages (samples in,
//! records out). Licence: GPL-3.0-or-later; each decoder names the project and files it comes from.
//!
//! ABI (no bindings generator): `manifests()`, `create(kind, params) -> handle`, `clock(handle, ms)`, `push(handle,
//! port, samples, rate, center)`, `take(handle) -> records`, `pcm(handle) -> audio`, `destroy(handle)`. Strings and buffers go through `alloc`/`dealloc`; a returned
//! string is a u64 `ptr << 32 | len` that the caller frees with `dealloc(ptr, len)`.
use serde_json::{json, Value};
use std::cell::RefCell;
use std::collections::HashMap;

pub mod dsp;
pub mod nodes;

/// What a decoder gets with each block: the sample rate and, for IQ, the centre frequency (Hz).
#[derive(Clone, Copy, Debug, Default)]
pub struct Meta {
    pub rate: f64,
    pub center: f64,
}

/// One decoder. Real input is f32 samples; IQ is interleaved f32 pairs (`port` says which, from its manifest).
pub trait Node {
    fn push(&mut self, port: &str, x: &[f32], meta: Meta);
    /// Records produced since the last call: (output port, record).
    fn take(&mut self) -> Vec<(String, Value)>;
    fn param(&mut self, _id: &str, _v: &Value) {}
    /// Wall-clock time (ms since the epoch) when the next block arrived: the slotted modes align to UTC with it.
    fn clock(&mut self, _ms: f64) {}
    /// Audio produced since the last call, for the manifest's audio output: (sample rate, mono f32 samples).
    fn pcm(&mut self) -> Option<(f64, Vec<f32>)> {
        None
    }
}

/// A decoder kind: its Antennaut manifest (JSON, `impl` "host") and its maker.
pub struct Kind {
    pub manifest: &'static str,
    pub make: fn(&Value) -> Box<dyn Node>,
}

thread_local! {
    static NODES: RefCell<HashMap<u32, Box<dyn Node>>> = RefCell::new(HashMap::new());
    static NEXT: RefCell<u32> = const { RefCell::new(1) };
}

fn kind_of(name: &str) -> Option<&'static Kind> {
    nodes::KINDS.iter().find(|k| serde_json::from_str::<Value>(k.manifest).ok().is_some_and(|m| m["kind"] == name))
}

/// All manifests as one JSON array (Antennaut's gen-pack script writes them into its registry).
pub fn manifests_json() -> String {
    let all: Vec<Value> = nodes::KINDS.iter().map(|k| serde_json::from_str(k.manifest).expect("manifest is JSON")).collect();
    Value::Array(all).to_string()
}

pub fn create_node(kind: &str, params: &Value) -> Option<u32> {
    let k = kind_of(kind)?;
    let h = NEXT.with(|n| {
        let mut n = n.borrow_mut();
        *n += 1;
        *n - 1
    });
    let mut node = (k.make)(params);
    if let Some(o) = params.as_object() {
        for (id, v) in o {
            node.param(id, v);
        }
    }
    NODES.with(|m| m.borrow_mut().insert(h, node));
    Some(h)
}

pub fn push_node(h: u32, port: &str, x: &[f32], meta: Meta) {
    NODES.with(|m| {
        if let Some(n) = m.borrow_mut().get_mut(&h) {
            n.push(port, x, meta);
        }
    });
}

pub fn clock_node(h: u32, ms: f64) {
    NODES.with(|m| {
        if let Some(n) = m.borrow_mut().get_mut(&h) {
            n.clock(ms);
        }
    });
}

pub fn take_node(h: u32) -> String {
    let recs = NODES.with(|m| m.borrow_mut().get_mut(&h).map(|n| n.take()).unwrap_or_default());
    Value::Array(recs.into_iter().map(|(port, rec)| json!({ "port": port, "rec": rec })).collect()).to_string()
}

/// A node's audio since the last call as [rate, samples…] (empty if none).
pub fn pcm_node(h: u32) -> Vec<f32> {
    let a = NODES.with(|m| m.borrow_mut().get_mut(&h).and_then(|n| n.pcm()));
    match a {
        Some((rate, x)) if !x.is_empty() => std::iter::once(rate as f32).chain(x).collect(),
        _ => vec![],
    }
}

// ---------- the wasm ABI ----------
fn out(s: impl Into<Vec<u8>>) -> u64 {
    let b = s.into().into_boxed_slice();
    let (p, n) = (b.as_ptr() as u64, b.len() as u64);
    std::mem::forget(b);
    p << 32 | n
}
unsafe fn text<'a>(p: *const u8, n: usize) -> &'a str {
    std::str::from_utf8(std::slice::from_raw_parts(p, n)).unwrap_or("")
}

#[no_mangle]
pub extern "C" fn alloc(n: usize) -> *mut u8 {
    if n == 0 {
        return std::ptr::NonNull::dangling().as_ptr();
    }
    unsafe { std::alloc::alloc(std::alloc::Layout::array::<u8>(n).unwrap()) }
}
/// # Safety
/// `p` and `n` come from `alloc` or a returned string (both allocate exactly `n` bytes; 0 allocates nothing).
#[no_mangle]
pub unsafe extern "C" fn dealloc(p: *mut u8, n: usize) {
    if n > 0 {
        std::alloc::dealloc(p, std::alloc::Layout::array::<u8>(n).unwrap());
    }
}
#[no_mangle]
pub extern "C" fn manifests() -> u64 {
    out(manifests_json())
}
/// # Safety
/// The pointers are `alloc`ated buffers of the given lengths.
#[no_mangle]
pub unsafe extern "C" fn create(kind: *const u8, kn: usize, params: *const u8, pn: usize) -> u32 {
    let p: Value = serde_json::from_str(text(params, pn)).unwrap_or(Value::Null);
    create_node(text(kind, kn), &p).unwrap_or(0)
}
/// # Safety
/// `x` holds `n` f32 values; `port` is `pn` bytes of UTF-8.
#[no_mangle]
pub unsafe extern "C" fn push(h: u32, port: *const u8, pn: usize, x: *const f32, n: usize, rate: f64, center: f64) {
    push_node(h, text(port, pn), std::slice::from_raw_parts(x, n), Meta { rate, center });
}
#[no_mangle]
pub extern "C" fn clock(h: u32, ms: f64) {
    clock_node(h, ms);
}
#[no_mangle]
pub extern "C" fn take(h: u32) -> u64 {
    out(take_node(h))
}
/// The node's audio as f32 bytes, [rate, samples…], `ptr << 32 | byte length` (0 when none), freed like a string.
#[no_mangle]
pub extern "C" fn pcm(h: u32) -> u64 {
    let x = pcm_node(h);
    if x.is_empty() {
        return 0;
    }
    out(x.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>())
}
#[no_mangle]
pub extern "C" fn destroy(h: u32) {
    NODES.with(|m| m.borrow_mut().remove(&h));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn create_push_take_through_the_registry() {
        let kinds: Vec<Value> = serde_json::from_str(&manifests_json()).unwrap();
        assert!(kinds.iter().all(|m| m["impl"] == "host" && m["kind"].is_string()));
        let h = create_node("test.count", &json!({ "every": 4 })).unwrap();
        push_node(h, "in", &[0.0; 10], Meta { rate: 8000.0, center: 0.0 });
        let r: Vec<Value> = serde_json::from_str(&take_node(h)).unwrap();
        assert_eq!(r, vec![json!({ "port": "out", "rec": { "n": 4 } }), json!({ "port": "out", "rec": { "n": 8 } })]);
        assert!(create_node("nope", &Value::Null).is_none());
    }

    #[test]
    fn every_kind_survives_noise_at_any_rate() {
        // a panic aborts the whole pack (every decoder in the worker), so none may panic on what a radio gives
        let mut rng = crate::dsp::Rng(7);
        for k in nodes::KINDS {
            let m: Value = serde_json::from_str(k.manifest).unwrap();
            let iq = m["inputs"][0]["type"] == "iq";
            for rate in [8000.0f64, 48000.0, 96000.0, 2.4e6] {
                let h = create_node(m["kind"].as_str().unwrap(), &json!({})).unwrap();
                let n = (rate * 0.5).min(240000.0) as usize * if iq { 2 } else { 1 };
                for blk in 0..4 {
                    let x: Vec<f32> = (0..n / 4).map(|i| if blk == 2 { (i as f32 * 0.37).sin() } else { 0.5 * rng.gauss() }).collect();
                    push_node(h, "in", &x, Meta { rate, center: 403e6 });
                    take_node(h);
                    pcm_node(h);
                }
                push_node(h, "in", &[], Meta { rate, center: 403e6 });
                take_node(h);
                pcm_node(h);
            }
        }
    }
}
