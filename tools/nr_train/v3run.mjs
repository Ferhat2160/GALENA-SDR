// v3run.mjs WASM IN.f32 OUT.f32 [GAINS.f32] [model 0=cw 1=voice]
// IN/OUT: raw float32 mono at 9600 Hz. OUT is aligned to IN (model latency removed).
import fs from 'fs';
const [wasmPath, inPath, outPath, gainsPath, modelArg] = process.argv.slice(2);
const bytes = fs.readFileSync(wasmPath);
const { instance } = await WebAssembly.instantiate(bytes, {
  env: { memory: new WebAssembly.Memory({ initial: 256 }), emscripten_notify_memory_growth: () => {} },
  wasi_snapshot_preview1: { proc_exit: () => {} },
});
const x = instance.exports;
if (x.denoise_web_init() !== 0) throw new Error('init');
if (x.denoise_web_set_model(modelArg === undefined ? 1 : +modelArg) !== 0) throw new Error('model');
const hop = x.denoise_web_hop_length(), bins = x.denoise_web_input_bins();
const lat = x.denoise_web_algorithmic_latency_hops();
const buf = fs.readFileSync(inPath);
const inp = new Float32Array(buf.buffer, buf.byteOffset, buf.length >> 2);
const nh = Math.ceil(inp.length / hop) + lat;
const out = new Float32Array(nh * hop), gains = new Float32Array(nh * bins);
for (let h = 0; h < nh; h++) {
  const mem = x.memory.buffer;
  const ih = new Float32Array(mem, x.denoise_web_input_ptr(), hop);
  for (let i = 0; i < hop; i++) { const k = h * hop + i; ih[i] = k < inp.length ? inp[k] : 0; }
  const p = x.denoise_web_process_hop(1);
  const oh = new Float32Array(x.memory.buffer, x.denoise_web_output_ptr(), hop);
  if (p > 0) out.set(oh, h * hop);
  gains.set(new Float32Array(x.memory.buffer, x.denoise_web_gains_ptr(), bins), h * bins);
}
const o = out.subarray(lat * hop, lat * hop + inp.length);
fs.writeFileSync(outPath, Buffer.from(o.buffer, o.byteOffset, o.byteLength));
if (gainsPath) { const g = gains.subarray(lat * bins); fs.writeFileSync(gainsPath, Buffer.from(g.buffer, g.byteOffset, g.byteLength)); }
console.error(`hop ${hop} bins ${bins} latency ${lat} hops, ${inp.length} samples`);
