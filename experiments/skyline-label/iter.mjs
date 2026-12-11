// node iter.mjs MODE OUT : simulated user, up to 3 strokes per labelled photo. Each round: the 25%-wide window with the
// most labelled columns > 2% h off (or missing) in the current line gets a rough stroke (knots every 3% w, noise 1.5% h),
// band +-4% h; stop when < 2% of the width is bad. MODE: local (band detect in the window, splice) or whole (whole-width
// hinted detect, detect_skyline_hinted, with all strokes so far). Session 64: whole 86.6/3.0, local 81.1/8.5 after 3 rounds. Prints per round: r5 / w20 / false over all photos.
import { readFileSync, writeFileSync, mkdirSync } from "node:fs";
import { execFileSync } from "node:child_process";
const [mode, out] = process.argv.slice(2);
const L = "/home/will/Documents/terrapic-sfm/experiments/skyline-label", BIN = "/home/will/Documents/terrapic-sfm/terrain-core/target-sky/release/examples/sky_detect";
const BASE = "/tank/data/nobackup/scratch/sfm/bench62/kodiak/base";
mkdirSync(out, { recursive: true });
let s = 7;
const rnd = () => { s ^= s << 13; s >>>= 0; s ^= s >> 17; s ^= s << 5; s >>>= 0; return s / 4294967296; };
const gauss = () => Math.sqrt(-2 * Math.log(rnd() + 1e-12)) * Math.cos(2 * Math.PI * rnd());
const parse = (txt, w) => { const d = new Array(w).fill(null); for (const r of txt.trim().split("\n").slice(1)) { const [x, y] = r.split(",").map(Number); if (Math.floor(x) < w) d[Math.floor(x)] = y; } return d; };
const R = 4, tot = Array.from({ length: R }, () => ({ lab: 0, r5: 0, w20: 0, nul: 0, fal: 0, strokes: 0 }));
for (const p of JSON.parse(readFileSync(`${L}/photos.json`, "utf8"))) {
  const l = JSON.parse(readFileSync(`${L}/labels/${p.id}.json`, "utf8")), { width: w, height: h, rows } = l, k = 1080 / h;
  let cur = parse(readFileSync(`${BASE}/${p.id}.csv`, "utf8"), w);
  const band = new Array(w).fill(null);
  let stopped = false;
  for (let r = 0; r < R; r++) {
    if (r > 0 && !stopped) {
      const bad = rows.map((t, c) => t !== null && (cur[c] === null || Math.abs(cur[c] - t) > 0.02 * h) ? 1 : 0);
      const win = Math.round(0.25 * w); let best = -1, x0 = 0, run = 0;
      for (let c = 0; c < w; c++) { run += bad[c] - (c >= win ? bad[c - win] : 0); if (c >= win - 1 && run > best) { best = run; x0 = c - win + 1; } }
      if (bad.reduce((a, b) => a + b, 0) < 0.02 * w) stopped = true;
      else {
        tot[r].strokes++;
        const x1 = x0 + win, step = Math.round(0.03 * w), hw = 0.04 * h, nb = new Array(w).fill(null);
        let x = x0;
        while (x < x1) {
          if (rows[x] === null) { x++; continue; }
          let e = x; while (e < x1 && rows[e] !== null) e++;
          const kn = []; for (let q = x; q < e; q += step) kn.push(q); if (kn.at(-1) !== e - 1) kn.push(e - 1);
          const ky = kn.map((q) => rows[q] + gauss() * 0.015 * h);
          if (kn.length === 1) nb[x] = [ky[0] - hw, ky[0] + hw];
          for (let i = 0; i + 1 < kn.length; i++) for (let c = kn[i]; c <= kn[i + 1]; c++) { const t = (c - kn[i]) / Math.max(1, kn[i + 1] - kn[i]); const y = ky[i] + t * (ky[i + 1] - ky[i]); nb[c] = [y - hw, y + hw]; }
          x = e;
        }
        for (let c = 0; c < w; c++) if (nb[c]) band[c] = nb[c];
        const use = mode === "local" ? nb : band;
        const f = `${out}/${p.id}-r${r}.band`;
        writeFileSync(f, use.map((b, c) => b ? `${c},${b[0].toFixed(1)},${b[1].toFixed(1)}` : null).filter(Boolean).join("\n") + "\n");
        const env = { ...process.env, SKY_BAND: f, ...(mode === "local" ? {} : { SKY_HINT: "1" }) };
        const d = parse(execFileSync(BIN, [p.photo, "-", "1"], { env, stdio: ["ignore", "pipe", "ignore"] }).toString(), w);
        if (mode === "local") { for (let c = x0; c < x1; c++) cur[c] = d[c]; } else cur = d;
      }
    }
    const t = tot[r];
    for (let c = 0; c < w; c++) {
      if (rows[c] === null) { t.nul++; if (cur[c] !== null) t.fal++; continue; }
      t.lab++; if (cur[c] !== null) { const e = k * Math.abs(cur[c] - rows[c]); if (e <= 5) t.r5++; if (e > 20) t.w20++; }
    }
  }
}
console.log(mode.padEnd(6), tot.map((t, r) => `r${r}(${t.strokes}): ${(100 * t.r5 / t.lab).toFixed(1)}/${(100 * t.w20 / t.lab).toFixed(1)}/${(100 * t.fal / t.nul).toFixed(0)}`).join("  "));
