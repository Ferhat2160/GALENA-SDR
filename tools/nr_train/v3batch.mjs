// v3batch.mjs WASM IN.f32 OUT.f32 SEGLEN
// IN: back-to-back float32 segments of SEGLEN samples at 9600 Hz. Each segment is scaled to
// RMS 0.05, run through v3 (voice) from a fresh state, scaled back, latency removed.
import fs from 'fs';
const [wasmPath, inPath, outPath, segArg] = process.argv.slice(2);
const L = +segArg;
const { instance } = await WebAssembly.instantiate(fs.readFileSync(wasmPath), {
  env: { memory: new WebAssembly.Memory({ initial: 256 }), emscripten_notify_memory_growth: () => {} },
  wasi_snapshot_preview1: { proc_exit: () => {} },
});
const x = instance.exports;
if (x.denoise_web_init() !== 0) throw new Error('init');
if (x.denoise_web_set_model(1) !== 0) throw new Error('model');
const hop = x.denoise_web_hop_length(), lat = x.denoise_web_algorithmic_latency_hops();
const buf = fs.readFileSync(inPath);
const all = new Float32Array(buf.buffer, buf.byteOffset, buf.length >> 2);
const nseg = all.length / L, out = new Float32Array(all.length);
const nh = Math.ceil(L / hop) + lat, tmp = new Float32Array(nh * hop);
for (let s = 0; s < nseg; s++) {
  const seg = all.subarray(s * L, (s + 1) * L);
  let e = 0; for (let i = 0; i < L; i++) e += seg[i] * seg[i];
  const g = e > 0 ? 0.05 / Math.sqrt(e / L) : 1;
  x.denoise_web_reset();
  for (let h = 0; h < nh; h++) {
    const ih = new Float32Array(x.memory.buffer, x.denoise_web_input_ptr(), hop);
    for (let i = 0; i < hop; i++) { const k = h * hop + i; ih[i] = k < L ? seg[k] * g : 0; }
    const p = x.denoise_web_process_hop(1);
    const oh = new Float32Array(x.memory.buffer, x.denoise_web_output_ptr(), hop);
    if (p > 0) tmp.set(oh, h * hop); else tmp.fill(0, h * hop, (h + 1) * hop);
  }
  for (let i = 0; i < L; i++) out[s * L + i] = tmp[lat * hop + i] / g;
}
fs.writeFileSync(outPath, Buffer.from(out.buffer));
