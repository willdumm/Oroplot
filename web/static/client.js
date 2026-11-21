// Talks to the engine Web Worker (see PROTOCOL.md). `?mock` selects the mock worker.
export const WORKER_URL = new URLSearchParams(location.search).has('mock') ? './mock-worker.js' : './worker.js';
export const IS_MOCK = WORKER_URL.includes('mock');

export class Engine {
  constructor(url = WORKER_URL) {
    this.nextId = 1;
    this.pending = new Map();
    this.worker = new Worker(url, { type: 'module' });
    this.worker.onmessage = (e) => this.#onMessage(e.data);
    this.worker.onerror = (e) => {
      const err = new Error(e.message || 'The engine worker crashed.');
      for (const p of this.pending.values()) p.reject(err);
      this.pending.clear();
    };
  }

  #onMessage(m) {
    const p = this.pending.get(m.id);
    if (!p) return;
    if (m.progress !== undefined) return p.onProgress?.(m.progress);
    this.pending.delete(m.id);
    if (m.ok) p.resolve(m.result);
    else p.reject(new Error(m.error || 'Unknown engine error'));
  }

  /** Send one request. `transfer` lists transferables. Resolves with `result`. */
  request(op, args = {}, { onProgress, transfer = [] } = {}) {
    const id = this.nextId++;
    return new Promise((resolve, reject) => {
      this.pending.set(id, { resolve, reject, onProgress });
      this.worker.postMessage({ id, op, args }, transfer);
    });
  }
}
