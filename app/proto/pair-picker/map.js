// The ground map, drawn from data.json. Stands in for MapLibre with the Protomaps basemap.
const path = (l, close) => { const p = new Path2D(); for (let i = 0; i < l.length; i += 2) p[i ? 'lineTo' : 'moveTo'](l[i], l[i + 1]); if (close) p.closePath(); return p; };
const join = (ls, close) => { const p = new Path2D(); ls.forEach((l) => p.addPath(path(l, close))); return p; };
export function makeMap(d) {
  const L = {
    ice: join(d.glacier, true), water: join(d.water, true), building: join(d.building, true), stream: join(d.stream.map((s) => s.l)),
    c1: join(d.contours.filter((k) => k.e % 200).flatMap((k) => k.l)), c5: join(d.contours.filter((k) => k.e % 200 === 0).flatMap((k) => k.l)),
    road: join(d.road.filter((s) => !s.m).map((s) => s.l)), service: join(d.road.filter((s) => s.m).map((s) => s.l)), trail: join(d.path.filter((s) => !s.m).map((s) => s.l)), foot: join(d.path.filter((s) => s.m).map((s) => s.l)),
  };
  return (c, pane) => {
    const { s } = pane.view, px = 1 / s;
    c.setTransform(1, 0, 0, 1, 0, 0); c.fillStyle = '#eef0e4'; c.fillRect(0, 0, c.canvas.width, c.canvas.height); pane.transform(c); c.lineJoin = c.lineCap = 'round'; c.setLineDash([]);
    const line = (p, col, w, dash = []) => { c.strokeStyle = col; c.lineWidth = w * px; c.setLineDash(dash.map((x) => x * px)); c.stroke(p); };
    c.fillStyle = '#dcebf2'; c.fill(L.ice, 'nonzero'); line(L.c1, s > 0.12 ? 'rgba(150,112,60,.35)' : 'rgba(150,112,60,.18)', 0.8); line(L.c5, 'rgba(150,112,60,.7)', 1.1); line(L.ice, '#8fb9cc', 1);
    line(L.stream, '#5b9fc4', 1.2); c.fillStyle = '#8cc0dc'; c.fill(L.water); line(L.water, '#4d93b8', 1);
    line(L.service, '#a5a497', 2.4); line(L.road, '#8d8b7c', 5); line(L.road, '#ffffff', 3.2); if (s > 0.15) line(L.foot, '#9a5b3c', 1.1, [2, 3]); line(L.trail, '#9a3f1c', 1.7, [5, 3.5]);
    c.fillStyle = '#5a5a52'; c.fill(L.building); line(L.building, '#5a5a52', 0.8); c.setLineDash([]);
    c.setTransform(pane.dpr, 0, 0, pane.dpr, 0, 0); c.font = '600 12px system-ui, sans-serif'; c.textBaseline = 'middle'; c.textAlign = 'left'; const placed = [];
    for (const p of d.point) {
      const [x, y] = pane.toScreen(p.p); if (x < -80 || y < -10 || x > pane.size[0] + 10 || y > pane.size[1] + 10) continue;
      const col = p.k === 'fall' ? '#22638a' : '#2b2c26'; c.fillStyle = col; c.beginPath(); if (p.k === 'peak') { c.moveTo(x, y - 5); c.lineTo(x + 5, y + 4); c.lineTo(x - 5, y + 4); } else c.arc(x, y, 3.2, 0, 7); c.fill();
      const w = c.measureText(p.n).width, b = [x + 7, y - 8, x + 9 + w, y + 8]; if (placed.some((q) => b[0] < q[2] && b[2] > q[0] && b[1] < q[3] && b[3] > q[1])) continue; placed.push(b);
      c.strokeStyle = 'rgba(255,255,255,.9)'; c.lineWidth = 3.5; c.lineJoin = 'round'; c.strokeText(p.n, x + 8, y); c.fillText(p.n, x + 8, y);
    }
  };
}
/** The photo laid over the map through the fit, as small triangles. */
export function warp(c, pane, image, size, forward, alpha) {
  const N = 14, M = Math.round(N * size[1] / size[0]), P = []; c.globalAlpha = alpha; const [W, H] = pane.size;
  for (let j = 0; j <= M; j++) for (let i = 0; i <= N; i++) P.push(pane.toScreen(forward([size[0] * i / N, size[1] * j / M])));
  const tri = (a, b, d, sx, sy, ux, uy, vx, vy) => { // source corner (sx, sy) and its two edge vectors
    if (Math.max(a[0], b[0], d[0]) < 0 || Math.max(a[1], b[1], d[1]) < 0 || Math.min(a[0], b[0], d[0]) > W || Math.min(a[1], b[1], d[1]) > H) return;
    const den = ux * vy - vx * uy, e1 = [b[0] - a[0], b[1] - a[1]], e2 = [d[0] - a[0], d[1] - a[1]];
    const m = [(e1[0] * vy - e2[0] * uy) / den, (e1[1] * vy - e2[1] * uy) / den, (e2[0] * ux - e1[0] * vx) / den, (e2[1] * ux - e1[1] * vx) / den];
    c.save(); c.setTransform(pane.dpr, 0, 0, pane.dpr, 0, 0); const g = [(a[0] + b[0] + d[0]) / 3, (a[1] + b[1] + d[1]) / 3], o = (p) => { const l = Math.hypot(p[0] - g[0], p[1] - g[1]) || 1; return [p[0] + (p[0] - g[0]) / l * 0.7, p[1] + (p[1] - g[1]) / l * 0.7]; };
    c.beginPath(); c.moveTo(...o(a)); c.lineTo(...o(b)); c.lineTo(...o(d)); c.clip(); c.transform(...m, a[0] - m[0] * sx - m[2] * sy, a[1] - m[1] * sx - m[3] * sy);
    const x = Math.max(0, Math.min(sx, sx + ux, sx + vx) - 2), y = Math.max(0, Math.min(sy, sy + uy, sy + vy) - 2), w = Math.min(size[0] - x, size[0] / N + 4), h = Math.min(size[1] - y, size[1] / M + 4); c.drawImage(image, x, y, w, h, x, y, w, h); c.restore();
  };
  const w = size[0] / N, h = size[1] / M;
  for (let j = 0; j < M; j++) for (let i = 0; i < N; i++) { const k = j * (N + 1) + i, x = i * w, y = j * h; tri(P[k], P[k + 1], P[k + N + 1], x, y, w, 0, 0, h); tri(P[k + N + 2], P[k + N + 1], P[k + 1], x + w, y + h, -w, 0, 0, -h); }
  c.globalAlpha = 1;
}
