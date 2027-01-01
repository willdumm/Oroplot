// Stand-ins for the native views: a still map, photo and camera with everything drawn on them from the scenario's `show` value.
import { h } from './render.js';
let D; export const setPictures = (d) => { D = d; };
const NS = 'http://www.w3.org/2000/svg';
const s = (tag, a = {}, ...kids) => { const e = document.createElementNS(NS, tag); for (const [k, v] of Object.entries(a)) if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (v != null) e.setAttribute(k, v); e.append(...kids.flat().filter(Boolean)); return e; };
const path = (l) => 'M' + l.map((p) => p.map((v) => v.toFixed(1)).join(' ')).join('L');
const pic = (n) => `pictures/${n}.webp`;
/** A line with a light edge, so that it reads on snow and on forest. */
const line = (l, cls, a = {}) => s('g', { class: `ln ${cls}`, ...a }, s('path', { d: path(l), class: 'under' }), s('path', { d: path(l), class: 'over' }));
const label = (x, y, text, o = {}) => s('g', { class: `lb${o.on ? ' on' : ''}${o.tap ? ' tap' : ''}`, onclick: o.tap ?? (() => {}), role: o.tap ? 'button' : null, tabindex: o.tap ? 0 : null, 'aria-label': o.tap ? text : null, onkeydown: (e) => o.tap && (e.key === 'Enter' || e.key === ' ') && o.tap() },
  o.pole ? s('path', { d: `M${x} ${y}V${y - o.pole}`, class: 'pole' }) : null, s('circle', { cx: x, cy: y, r: o.r ?? 5 }), s('text', { x: x + (o.pole ? 0 : (o.r ?? 5) + 5), y: y - (o.pole ? o.pole + 8 : -5), 'text-anchor': o.pole ? 'middle' : 'start' }, text));

const RAD = Math.PI / 180, merc = (lat) => (1 - Math.log(Math.tan(Math.PI / 4 + lat * RAD / 2)) / Math.PI) / 2;
export function MapView(show, dispatch) {
  const m = D.maps[show.image], [W, H] = m.size, K = 512 * 2 ** m.zoom, at = ([lon, lat]) => [W / 2 + (lon - m.center[0]) / 360 * K, H / 2 + (merc(lat) - merc(m.center[1])) * K], mpp = 40075016 * Math.cos(m.center[1] * RAD) / K, k = [];
  if (show.route) k.push(line(D.route.map(at), 'route'));
  if (show.sees && show.image === 'view') { const [x, y] = at(D.photo.cam), a = (d) => [x + 900 * Math.sin(d * RAD), y - 900 * Math.cos(d * RAD)], b = D.photo.bearing, f = D.photo.hfov / 2; k.push(s('path', { d: path([a(b - f), [x, y], a(b + f)]), class: 'edge' }), label(x, y, 'Taken here', { r: 7, on: true })); } else if (show.sees) { const [x, y] = at(D.photo.cam), R = 900, a = (d) => [x + R * Math.sin(d * RAD), y - R * Math.cos(d * RAD)], b = D.photo.bearing, f = D.photo.hfov / 2, y1 = Math.min(y, H / 2 + 190); k.push(s('path', { d: path([[x, y], a(b - f), a(b + f)]) + 'Z', class: 'cone' }), y > y1 ? label(W / 2 - 60, y1 - 30, 'Taken 3 mi south', { r: 5 }) : null); }
  for (const n of show.marks ?? []) { const [x, y] = at(D.places[n]); k.push(label(x, y, n, { on: n === show.chosen, r: n === show.chosen ? 8 : 6, tap: () => dispatch('place', { id: n }) })); }
  if (show.drawing?.corners) { const q = show.drawing.corners.map(at); if (q.length > 1) k.push(line(show.drawing.open ? q : [...q, q[0]], 'route')); k.push(...q.map(([x, y]) => s('circle', { cx: x, cy: y, r: 9, class: 'grip' }))); }
  if (show.mark) { const [x, y] = at(show.mark); k.push(s('circle', { cx: x, cy: y, r: 11, class: 'grip' })); }
  if (show.me) { const [x, y] = at(show.me.at); k.push(s('circle', { cx: x, cy: y, r: Math.max(16, show.me.error_m / mpp), class: 'err' }), s('circle', { cx: x, cy: y, r: 8, class: 'me' })); }
  if (show.edge) { const y = H / 2 + (merc(46.6201) - merc(m.center[1])) * K; k.push(s('rect', { x: -400, y, width: W + 800, height: H, class: 'beyond' }), s('path', { d: `M-400 ${y}H${W + 400}`, class: 'border' })); }
  if (show.frame || show.poly) { const o = ([a, b]) => [W / 2 + a * 1000 / mpp, H / 2 - b * 1000 / mpp], [fw, fh] = show.frame ?? [], q = (show.poly ?? [[-fw / 2, fh / 2], [fw / 2, fh / 2], [fw / 2, -fh / 2], [-fw / 2, -fh / 2]]).map(o), d = path(q);
    k.push(s('path', { 'fill-rule': 'evenodd', d: `M-400-400h${W + 800}v${H + 800}h${-W - 800}z` + (show.open ? '' : d + 'Z'), class: show.open ? 'dim light' : 'dim' }), s('path', { d: d + (show.open ? '' : 'Z'), class: `frame${show.warn ? ' warn' : ''}` }));
    if (show.open || show.grips) k.push(...q.map(([x, y], i) => s('circle', { cx: x, cy: y, r: show.open && !i ? 13 : 9, class: 'grip' })));
    if (show.grips && show.frame) k.push(...q.map(([x, y], i) => { const [u, v] = q[(i + 1) % 4]; return s('circle', { cx: (x + u) / 2, cy: (y + v) / 2, r: 7, class: 'grip' }); })); }
  const inner = h('div', { class: 'geo', style: `width:${W}px;height:${H}px` }, h('img', { src: pic(`map-${show.image}`), alt: '', draggable: 'false' }), show.viewshed ? h('img', { src: pic('viewshed'), alt: '', class: 'lay' }) : null, show.board != null ? h('img', { src: pic('board-on-map'), alt: '', class: 'lay', style: `opacity:${show.board}` }) : null, s('svg', { viewBox: `0 0 ${W} ${H}` }, k));
  const box = h('div', { class: 'fill' }, inner, show.cross ? h('div', { class: 'cross' }) : null, h('small', { class: 'credit' }, '© OpenStreetMap'));
  const all = show.poly?.flat() ?? show.frame?.map((v) => v / 2) ?? [], need = all.length ? 2 * Math.max(...all.map(Math.abs)) * 1000 / mpp + 40 : 0;
  new ResizeObserver(() => { const w = box.clientWidth, t = box.clientHeight; inner.style.setProperty('--k', need ? Math.min(w, t) / need : Math.max(w / W, t / H, 1)); }).observe(box);
  return box;
}
export function PhotoView(show, dispatch) {
  const P = D.photo, B = D.board, board = show.picture === 'board', px = ([x, y]) => [x * 1200, y * 900], k = [], sh = show.shift ?? [0, 0];
  if (show.ridges) k.push(s('g', { transform: `translate(${sh[0] * 1200} ${sh[1] * 900})`, class: 'ridges' }, line(P.skyline.map(px), 'ridge sky'), P.ridges.map((l) => line(l.map(px), 'ridge'))));
  if (show.skyline) { const n = Math.round(P.skyline.length * 0.52), a = P.skyline.slice(0, n), b = P.skyline.slice(n - 1); k.push(line(a.map(px), 'found')); if (show.skyline === 'drawn') k.push(line(b.map(([x, y], i) => px([x, y + 0.004 * Math.sin(i / 5)])), 'stroke')); }
  if (show.route) { const R = board ? B.route.map((p) => [...p, 1]) : P.route, runs = []; for (const p of R) { if (runs.at(-1)?.seen !== p[2]) runs.push({ seen: p[2], l: runs.length ? [runs.at(-1).l.at(-1)] : [] }); runs.at(-1).l.push(px(p)); } for (const r of runs) if (r.l.length > 1) k.push(line(r.l, r.seen ? 'route' : 'route behind')); }
  if (show.drawing) k.push(s('path', { d: path([[300, 318], [380, 350], [430, 392], [395, 432], [300, 440], [205, 414], [160, 380], [215, 335]]) + 'Z', class: 'area' }), label(300, 385, 'Snowfield', { r: 8 }));
  const [mx, my] = px((board ? B : P).at.me);
  if (show.me === 'seen') k.push(s('ellipse', { cx: mx, cy: my, rx: board ? 46 : 34, ry: board ? 38 : 20, class: 'err' }), s('circle', { cx: mx, cy: my, r: 20, class: 'me' }));
  if (show.me === 'hidden') k.push(s('circle', { cx: 395, cy: 655, r: 20, class: 'me pale' }));
  if (show.me === 'outside') k.push(s('path', { d: 'M330 1290 m0-430 l34-54 h-68z', transform: 'rotate(180 330 833)', class: 'arrow' }), s('text', { x: 380, y: 850, class: 'far' }, 'You, 0.8 mi'));
  const up = { 'Mount Rainier': 60, 'Camp Muir': 135, 'Little Tahoma': 60, 'Panorama Point': 60 };
  for (const n of show.names ?? []) { const [x, y] = px(P.at[n]); k.push(label(x, y, n, { pole: up[n] ?? 60, r: 9, on: n === show.chosen, tap: n === 'Panorama Point' ? () => dispatch('place', { id: n }) : null })); }
  if (show.corners) { const q = (show.corners === 'default' ? [[0.06, 0.07], [0.94, 0.07], [0.94, 0.93], [0.06, 0.93]] : B.quad).map(px); k.push(s('path', { d: `M0 0H1200V900H0z${path(q)}Z`, 'fill-rule': 'evenodd', class: 'dim' }), s('path', { d: path(q) + 'Z', class: 'frame' }), q.map(([x, y]) => s('circle', { cx: x, cy: y, r: 30, class: 'grip' }))); }
  const svg = s('svg', { viewBox: '0 0 1200 900', onclick: () => show.draws && dispatch('draw', {}) }, k);
  if (show.drag) { let a = null, o = [...sh]; const g = svg.querySelector('.ridges'), f = () => 1200 / svg.getBoundingClientRect().width; svg.style.touchAction = 'none'; svg.style.cursor = 'grab';
    svg.addEventListener('pointerdown', (e) => { a = [e.clientX, e.clientY]; svg.setPointerCapture(e.pointerId); }); svg.addEventListener('pointermove', (e) => { if (a) g.setAttribute('transform', `translate(${o[0] * 1200 + (e.clientX - a[0]) * f()} ${o[1] * 900 + (e.clientY - a[1]) * f()})`); }); svg.addEventListener('pointerup', (e) => { if (a) o = [o[0] + (e.clientX - a[0]) * f() / 1200, o[1] + (e.clientY - a[1]) * f() / 900]; a = null; }); }
  return h('div', { class: 'fill shot' }, h('div', { class: 'photo' }, h('img', { src: pic(show.picture), alt: '', draggable: 'false' }), svg));
}
export function CameraView(show, dispatch) {
  if (!show.picture) return h('div', { class: 'fill shot' });
  const v = PhotoView({ picture: show.picture, corners: show.corners ? 'found' : null }, dispatch); v.classList.add('camera');
  if (show.level) v.append(h('div', { class: 'level' }));
  v.append(h('div', { class: 'badge' }, show.picture === 'board' ? 'Map found' : show.bearing != null ? `${show.bearing}° north` : 'No position'));
  return v;
}
/** Small pictures; the part after # picks a different look, so that a full library needs only two pictures. */
export function thumb(name) { const [n, look] = name.split('#'); return h('img', { class: `thumb ${look ?? ''}`, src: pic(n), alt: '', loading: 'lazy' }); }
