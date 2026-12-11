import fs from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';

const wasmJsPath = path.resolve('portal/wasm/tkeo_v2.js');
const refBinPath = path.resolve('verification/wasm/_native_parity_ref.bin');
const inBinPath = path.resolve('verification/wasm/_native_parity_in.bin');

const modFactory = (await import(pathToFileURL(wasmJsPath).href)).default;
const M = await modFactory();

const inBuf = fs.readFileSync(inBinPath);
const refBuf = fs.readFileSync(refBinPath);
const x = new Float32Array(inBuf.buffer, inBuf.byteOffset, inBuf.byteLength / 4);
const ref = new Float32Array(refBuf.buffer, refBuf.byteOffset, refBuf.byteLength / 4);
const n = x.length;

const pIn = M._malloc(n * 4);
const pEnv = M._malloc(n * 4);
const pTrig = M._malloc(n);
const pBlank = M._malloc(n);

M.HEAPF32.set(x, pIn >> 2);
const trigs = M._run_rev2_batch(pIn, n, 0.025, 0.45, 0.75, 0.42, 50, 20, pEnv, pTrig, pBlank);
const wasmEnv = new Float32Array(M.HEAPF32.buffer, pEnv, n).slice();
const wasmBlank = new Uint8Array(M.HEAPU8.buffer, pBlank, n).slice();

let maxDiff = 0.0;
let blankCount = 0;
for (let i = 0; i < n; i++) {
  const d = Math.abs(wasmEnv[i] - ref[i]);
  if (d > maxDiff) maxDiff = d;
  if (wasmBlank[i]) blankCount++;
}

const sizeofV2 = M._get_sizeof_v2();
const healthyOk = M._check_contact_health(0.0025);
const badBlocked = M._check_contact_health(0.025);
const nanBlocked = M._check_contact_health(Number.NaN);

M._free(pIn); M._free(pEnv); M._free(pTrig); M._free(pBlank);

console.log(JSON.stringify({
  samples: n,
  triggers: trigs,
  blanked_samples: blankCount,
  max_abs_diff_vs_native_cpp: maxDiff,
  sizeof_v2_bytes: sizeofV2,
  contact_interlock_ok: (healthyOk === 1 && badBlocked === 0 && nanBlocked === 0),
}));
if (!(maxDiff < 1e-5) || !(healthyOk === 1 && badBlocked === 0 && nanBlocked === 0)) {
  process.exit(1);
}
