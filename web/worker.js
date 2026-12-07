// Antennaut GPL pack worker. GPL-3.0-or-later (see LICENSE); source: this repository.
// Loads pack.wasm and runs its decoders for Antennaut, which talks to it only by messages:
//   in:  {op:"init", url} · {op:"create", id, kind, params} · {op:"push", id, port, buf, rate, center} · {op:"destroy", id}
//   out: {op:"ready", manifests} · {op:"rec", id, items:[{port, rec}]} · {op:"pcm", id, port, rate, buf} · {op:"error", id?, text}
// `buf` is a Float32Array's buffer (real samples, or interleaved I/Q pairs; pcm: mono audio out of the node's audio port).
// Each push first tells the decoder the time it arrived (Date.now()): the slotted modes (FST4, JS8, Q65…) align to UTC with it.
let ex;
const te = new TextEncoder(), td = new TextDecoder(), handles = new Map(), audioPort = new Map();
const put = (s) => { const b = te.encode(s), p = ex.alloc(b.length); new Uint8Array(ex.memory.buffer, p, b.length).set(b); return [p, b.length]; };
const get = (r) => { const p = Number(r >> 32n), n = Number(r & 0xffffffffn), s = td.decode(new Uint8Array(ex.memory.buffer, p, n).slice()); ex.dealloc(p, n); return s; };

onmessage = async ({ data: m }) => {
  try {
    if (m.op === "init") {
      const { instance } = await WebAssembly.instantiateStreaming(fetch(m.url), {});
      ex = instance.exports;
      const manifests = JSON.parse(get(ex.manifests()));
      for (const k of manifests) { const a = (k.outputs ?? []).find((o) => o.type === "audio"); if (a) audioPort.set(k.kind, a.id); }
      postMessage({ op: "ready", manifests });
      return;
    }
    if (!ex) return;
    if (m.op === "create") {
      const [kp, kn] = put(m.kind), [pp, pn] = put(JSON.stringify(m.params ?? {}));
      const h = ex.create(kp, kn, pp, pn);
      ex.dealloc(kp, kn); ex.dealloc(pp, pn);
      if (h) handles.set(m.id, { h, audio: audioPort.get(m.kind) }); else postMessage({ op: "error", id: m.id, text: `unknown kind ${m.kind}` });
      return;
    }
    const { h, audio } = handles.get(m.id) ?? {};
    if (!h) return;
    if (m.op === "push") {
      const x = new Float32Array(m.buf), bytes = x.length * 4, p = ex.alloc(bytes);
      new Float32Array(ex.memory.buffer, p, x.length).set(x);
      const [qp, qn] = put(m.port);
      ex.clock(h, Date.now());
      ex.push(h, qp, qn, p, x.length, m.rate ?? 0, m.center ?? 0);
      ex.dealloc(qp, qn); ex.dealloc(p, bytes);
      const items = JSON.parse(get(ex.take(h)));
      if (items.length) postMessage({ op: "rec", id: m.id, items });
      const r = audio ? ex.pcm(h) : 0n;
      if (r) {
        const p = Number(r >> 32n), n = Number(r & 0xffffffffn), a = new Float32Array(ex.memory.buffer.slice(p, p + n));
        ex.dealloc(p, n);
        const buf = a.slice(1).buffer;
        postMessage({ op: "pcm", id: m.id, port: audio, rate: a[0], buf }, [buf]);
      }
    } else if (m.op === "destroy") {
      ex.destroy(h);
      handles.delete(m.id);
    }
  } catch (e) {
    postMessage({ op: "error", id: m.id, text: String(e?.message ?? e) });
  }
};
