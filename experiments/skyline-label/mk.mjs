// Hint simulation (session 64): rough strokes from labels -> band -> detect_skyline_in_band (sky_detect with SKY_BAND).
// node mk.mjs LABELDIR PHOTOS.json SIGMA_FRAC HW_FRAC SEED OUT : write OUT/<id>.band (x,lo,hi) and OUT/<id>.stroke.json
// Simulated rough stroke: label rows at knots every 3% of width (labelled runs only), plus Gaussian noise
// SIGMA_FRAC*h per knot, linearly interpolated; band = stroke +- HW_FRAC*h.
import { readFileSync, writeFileSync, mkdirSync } from "node:fs";
const [ldir, pj, sf, hf, seed, out] = process.argv.slice(2);
mkdirSync(out, { recursive: true });
let s = Number(seed) >>> 0 || 1;
const rnd = () => { s ^= s << 13; s >>>= 0; s ^= s >> 17; s ^= s << 5; s >>>= 0; return s / 4294967296; };
const gauss = () => Math.sqrt(-2 * Math.log(rnd() + 1e-12)) * Math.cos(2 * Math.PI * rnd());
for (const p of JSON.parse(readFileSync(pj, "utf8"))) {
  const l = JSON.parse(readFileSync(`${ldir}/${p.id}.json`, "utf8"));
  const { width: w, height: h, rows } = l, step = Math.max(2, Math.round(0.03 * w));
  const stroke = new Array(w).fill(null);
  let x = 0;
  while (x < w) {
    if (rows[x] === null) { x++; continue; }
    let e = x; while (e < w && rows[e] !== null) e++;
    const knots = []; for (let k = x; k < e; k += step) knots.push(k); if (knots.at(-1) !== e - 1) knots.push(e - 1);
    const ky = knots.map((k) => rows[k] + gauss() * Number(sf) * h);
    for (let i = 0; i + 1 < knots.length; i++) for (let c = knots[i]; c <= knots[i + 1]; c++) {
      const t = knots[i + 1] > knots[i] ? (c - knots[i]) / (knots[i + 1] - knots[i]) : 0; stroke[c] = ky[i] + t * (ky[i + 1] - ky[i]);
    }
    if (knots.length === 1) stroke[x] = ky[0];
    x = e;
  }
  const hw = Number(hf) * h;
  writeFileSync(`${out}/${p.id}.band`, stroke.map((y, c) => y === null ? null : `${c},${(y - hw).toFixed(1)},${(y + hw).toFixed(1)}`).filter(Boolean).join("\n") + "\n");
  writeFileSync(`${out}/${p.id}.stroke.json`, JSON.stringify(stroke.map((y) => y === null ? null : +y.toFixed(1))));
}
