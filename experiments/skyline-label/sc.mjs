// node sc.mjs LABELDIR PHOTOS.json DIR... : per DIR, score (a) stroke alone, (b) band detection, (c) band detection with
// stroke fallback where the detector returned nothing, over the labelled (non-null) columns.
import { readFileSync, existsSync } from "node:fs";
const [ldir, pj, ...dirs] = process.argv.slice(2);
const photos = JSON.parse(readFileSync(pj, "utf8"));
console.log("dir".padEnd(16), "stroke r5/w20/mean   band r5/w20/cov   band+fallback r5/w20/mean");
for (const d of dirs) {
  const acc = { s: [], b: [], f: [] }; let lab = 0;
  for (const p of photos) {
    const l = JSON.parse(readFileSync(`${ldir}/${p.id}.json`, "utf8"));
    const st = JSON.parse(readFileSync(`${d}/${p.id}.stroke.json`, "utf8"));
    const det = new Array(l.width).fill(null);
    if (existsSync(`${d}/${p.id}.csv`)) for (const r of readFileSync(`${d}/${p.id}.csv`, "utf8").trim().split("\n").slice(1)) { const [x, y] = r.split(",").map(Number); det[Math.floor(x)] = y; }
    // errors normalised to a 1080-px-high image so photos of different sizes weigh alike
    const k = 1080 / l.height;
    for (let c = 0; c < l.width; c++) if (l.rows[c] !== null) {
      lab++; const t = l.rows[c];
      acc.s.push(k * Math.abs(st[c] - t));
      if (det[c] !== null) acc.b.push(k * Math.abs(det[c] - t));
      acc.f.push(k * Math.abs((det[c] ?? st[c]) - t));
    }
  }
  const r5 = (a) => (100 * a.filter((e) => e <= 5).length / lab).toFixed(0), w20 = (a) => (100 * a.filter((e) => e > 20).length / lab).toFixed(1);
  const mean = (a) => (a.reduce((s, e) => s + e, 0) / a.length).toFixed(1);
  console.log(d.padEnd(16), `${r5(acc.s)}/${w20(acc.s)}/${mean(acc.s)}`.padEnd(20), `${r5(acc.b)}/${w20(acc.b)}/${(100 * acc.b.length / lab).toFixed(0)}`.padEnd(17), `${r5(acc.f)}/${w20(acc.f)}/${mean(acc.f)}`);
}
