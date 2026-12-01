// Median misfit binned by distance and by image row/column: node bins.mjs points.csv
import fs from 'fs';
const rows = fs.readFileSync(process.argv[2], 'utf8').trim().split('\n').slice(1).map(l => l.split(',').map(Number));
const med = a => { const s = [...a].sort((x, y) => x - y); return s[s.length >> 1]; };
const show = (name, key, edges) => {
  const out = [];
  for (let i = 0; i + 1 < edges.length; i++) {
    const r = rows.filter(p => key(p) >= edges[i] && key(p) < edges[i + 1]).map(p => p[3]);
    if (r.length > 20) out.push(`${edges[i]}-${edges[i + 1]}: ${med(r).toFixed(1)} (${r.length})`);
  }
  console.log(name + '  ' + out.join('  '));
};
show('dist m', p => p[2], [0, 300, 500, 800, 1200, 2000, 4000, 20000]);
show('row v ', p => p[1], [0, 200, 400, 600, 800, 1080]);
show('col u ', p => p[0], [0, 400, 800, 1200, 1600, 1920]);
