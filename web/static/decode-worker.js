// Tile decoding worker (module worker) for engine.js's DecodePool: decodes DEM tiles with the
// engine's own decoder, off the engine's thread. Message: `{ id, bytes, encoding }`;
// answer: `{ id, elevations }` (a transferred Float32Array, or null if the tile does not decode).
import initWasm, { decode_tile } from './pkg/monoplot_wasm.js';

const ready = initWasm();

self.onmessage = async ({ data: { id, bytes, encoding } }) => {
  await ready;
  let elevations = null;
  try {
    elevations = decode_tile(bytes, encoding);
  } catch {
    // The engine decodes the bytes again and reports the error on lookup.
  }
  self.postMessage({ id, elevations }, elevations ? [elevations.buffer] : []);
};
