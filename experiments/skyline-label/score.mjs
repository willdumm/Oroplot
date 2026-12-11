// node score.mjs DIR [DIR2...] : score detector CSVs (DIR/<id>.csv, sky_detect step 1) against labels/<id>.json,
// and the no-skyline frames (DIR/none-*.csv: every detected column is false).
// Columns: per-photo mean |error| over labelled columns that were detected; recall5 = labelled columns
// detected within 5 px; wrong20 = labelled columns detected > 20 px off; false = detected where the label
// is null (not visible). All shares of the photo's labelled (or null) columns.
import { readFileSync, existsSync, readdirSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
const here = dirname(fileURLToPath(import.meta.url));
const photos = JSON.parse(readFileSync(join(here, "photos.json"), "utf8"));
const readCsv = (f, w) => {
  const rows = new Array(w).fill(null);
  for (const s of readFileSync(f, "utf8").trim().split("\n").slice(1)) {
    const [x, y] = s.split(",").map(Number);
    if (Math.floor(x) < w) rows[Math.floor(x)] = y;
  }
  return rows;
};
for (const dir of process.argv.slice(2)) {
  console.log(`\n${dir}`);
  console.log("id          mean_px  recall5  wrong20     false");
  let sumMean = 0, n = 0, lab = 0, ok5 = 0, bad = 0, nul = 0, fal = 0;
  for (const p of photos) {
    const l = JSON.parse(readFileSync(join(here, "labels", `${p.id}.json`), "utf8"));
    const f = join(dir, `${p.id}.csv`);
    if (!existsSync(f)) { console.log(p.id.padEnd(10), "no csv"); continue; }
    const d = readCsv(f, l.width);
    const e = []; let pl = 0, pn = 0, pf = 0;
    for (let c = 0; c < l.width; c++) {
      if (l.rows[c] !== null) { pl++; if (d[c] !== null) e.push(Math.abs(d[c] - l.rows[c])); }
      else { pn++; if (d[c] !== null) pf++; }
    }
    const m = e.length ? e.reduce((s, x) => s + x, 0) / e.length : NaN;
    if (e.length) { sumMean += m; n++; }
    const p5 = e.filter((x) => x <= 5).length, p20 = e.filter((x) => x > 20).length;
    lab += pl; ok5 += p5; bad += p20; nul += pn; fal += pf;
    console.log(p.id.padEnd(10), m.toFixed(1).padStart(8), `${(100 * p5 / Math.max(1, pl)).toFixed(0)}%`.padStart(8),
      `${(100 * p20 / Math.max(1, pl)).toFixed(0)}%`.padStart(8), pn ? `${(100 * pf / pn).toFixed(0)}%/${pn}`.padStart(9) : "        -");
  }
  const none = readdirSync(dir).filter((f) => f.startsWith("none-") && f.endsWith(".csv"));
  let nc = 0, nt = 0;
  for (const f of none) { const d = readCsv(join(dir, f), 100000); nc += d.filter((r) => r !== null).length; nt += 1920; }
  console.log(`LABELLED: mean of per-photo mean ${(sumMean / n).toFixed(1)} px (n ${n}), recall5 ${(100 * ok5 / lab).toFixed(1)}%, wrong20 ${(100 * bad / lab).toFixed(1)}% of labelled cols, false ${(100 * fal / nul).toFixed(1)}% of ${nul} not-visible cols`);
  if (none.length) console.log(`NO-SKYLINE frames: ${none.length}, detected ${(100 * nc / nt).toFixed(1)}% of columns (should be 0)`);
}
