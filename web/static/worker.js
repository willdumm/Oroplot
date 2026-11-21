// Engine Web Worker (module worker). Protocol: see ../PROTOCOL.md. The op logic lives in engine.js.
import { Runner } from './engine.js';

const runner = new Runner();
// One request at a time, in order.
let queue = Promise.resolve();

self.onmessage = (e) => {
  queue = queue.then(() => handle(e.data));
};

async function handle({ id, op, args }) {
  try {
    const result = await runner.handle(op, args, (progress) => self.postMessage({ id, progress }));
    self.postMessage({ id, ok: true, result });
  } catch (err) {
    self.postMessage({ id, ok: false, error: String(err?.message ?? err) });
  }
}
