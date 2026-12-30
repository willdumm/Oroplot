import { initial, handle, view, currentFit, jacobian } from './core.js';
import { SIZE, drawBoard, truePixel, trueGround } from './board.js';
import { Surface, metres } from './render.js';
import { Pane, crosshair, pin } from './panes.js';
import { makeMap, warp } from './map.js';

const $ = (id) => document.getElementById(id), css = (n) => getComputedStyle(document.documentElement).getPropertyValue(`--${n}`).trim();
const load = async (f) => { const r = await fetch(f); if (!r.ok) throw new Error(`${f}: ${r.status}`); return r.json(); };
const MASK = (() => { const q = [[330, 330], [2110, 250], [2190, 1500], [250, 1440]]; return q.flatMap((a, i) => { const b = q[(i + 1) % 4]; return Array.from({ length: 12 }, (_, k) => [a[0] + (b[0] - a[0]) * k / 12, a[1] + (b[1] - a[1]) * k / 12]); }); })();

async function main() {
  const [file, strings, data, scenarios] = await Promise.all(['screen.json', 'strings.json', 'data.json', 'scenarios.json'].map(load));
  const board = drawBoard(data), drawMap = makeMap(data);
  let state = initial(SIZE), v = view(state), fitNow = null, leader = null, since = performance.now();
  const ui = { show: 'both', sheet: false, linked: true, overlay: 0.7, selected: null, selected_off: false, fit_key: 'fit_unchecked' };
  const log = []; let sides = []; // how each side of the pair in progress was picked

  const host = {
    enter: () => dispatch('primary'), haptic: () => navigator.vibrate?.(10),
    hit: (pane, p) => { const w = (q) => (pane === photo ? q.px : q.m); return v.pairs.find((q) => { const [x, y] = pane.toScreen(w(q)); return Math.abs(x - p[0]) < 20 && p[1] > y - 40 && p[1] < y + 8; })?.id ?? null; },
    tapPair: (id) => dispatch('select', { id }),
    picked: (pane, w) => { sides.push('hold'); const s = 2 / pane.view.s; dispatch(pane === photo ? 'pickImage' : 'pickGround', pane === photo ? { px: w, s: s * scaleHere(w) } : { m: w, s }); },
    // The picture moved first leads; the other follows until the user corrects it.
    moved: (pane) => { if (!fitNow || !ui.linked || ui.show !== 'both') return; leader ??= pane; if (leader === pane) follow(); other(pane).paint(); },
  };
  const scaleHere = (px) => { if (!fitNow) return 1.6; const [j] = jacobian(fitNow.forward, px); return Math.hypot(j[1] + j[2], j[0] - j[3]) / 2; };
  /** Where, how large and how turned the other pane must be to show the same place the same way round. */
  function matching(from) {
    const px = from === photo ? photo.view.c : fitNow.inverse(ground.view.c), [j, m] = jacobian(fitNow.forward, px);
    const turn = Math.atan2(j[1] + j[2], j[0] - j[3]), k = Math.hypot(j[1] + j[2], j[0] - j[3]) / 2;
    return from === photo ? { c: m, s: photo.view.s / k, r: photo.view.r + turn } : { c: px, s: ground.view.s * k, r: ground.view.r - turn };
  }
  const other = (p) => (p === photo ? ground : photo);
  const follow = (glide) => { if (fitNow && leader) other(leader)[glide ? 'glide' : 'set'](matching(leader)); };

  const marks = (c, pane) => {
    if (pane.inLens) { crosshair(c, pane, '#b83a20'); return; }
    const key = pane === photo ? 'px' : 'm';
    if (fitNow && pane !== photo && ui.show === 'both') for (const p of v.pairs) if (!p.off && p.error_m != null) { // where the fit puts the photo's point
      const a = pane.toScreen(p.m), b = pane.toScreen(fitNow.forward(p.px)); c.setTransform(pane.dpr, 0, 0, pane.dpr, 0, 0); c.strokeStyle = '#1450a3'; c.lineWidth = 2; c.beginPath(); c.moveTo(...a); c.lineTo(...b); c.stroke();
    }
    if (ui.show === 'both') crosshair(c, pane, '#b83a20', !!v.pending[key]); // dim once this side is set
    for (const p of v.pairs) pin(c, pane, p[key], p.n, { color: p.selected ? '#b83a20' : '#1450a3', off: p.off, ring: p.flagged });
    if (v.pending[key]) pin(c, pane, v.pending[key], '?', { color: '#b83a20' });
  };
  const photo = new Pane({
    flip: 1, host, view: { c: [1200, 880], s: 0.2, r: 0, span: [2150, 1350] }, limits: [0.08, 6], bounds: [[0, 0], SIZE],
    draw: (c, p) => { c.setTransform(1, 0, 0, 1, 0, 0); c.fillStyle = '#23251f'; c.fillRect(0, 0, c.canvas.width, c.canvas.height); p.transform(c); c.drawImage(board, 0, 0); marks(c, p); },
  });
  const ground = new Pane({
    flip: -1, host, view: { c: [0, 120], s: 0.1, r: 0, span: [3400, 2600] }, limits: [0.06, 4], bounds: [[-2600, -2200], [2600, 2200]],
    draw: (c, p) => {
      drawMap(c, p);
      if (ui.show === 'second' && fitNow) { c.save(); c.setTransform(p.dpr, 0, 0, p.dpr, 0, 0); c.beginPath(); MASK.forEach((q, i) => c[i ? 'lineTo' : 'moveTo'](...p.toScreen(fitNow.forward(q)))); c.closePath(); c.clip(); warp(c, p, board, SIZE, fitNow.forward, ui.overlay); c.restore(); }
      const [x, y] = p.toScreen(data.here); c.setTransform(p.dpr, 0, 0, p.dpr, 0, 0); c.beginPath(); c.arc(x, y, 7, 0, 7); c.fillStyle = '#1b74e8'; c.fill(); c.strokeStyle = '#fff'; c.lineWidth = 2.5; c.stroke();
      marks(c, p);
    },
  });

  const screen = new Surface($('screen'), file, strings, { PicturePane: () => photo.canvas, GroundPane: () => ground.canvas }, dispatch);
  function dispatch(name, ctx = {}) {
    if (name === 'set') { ui[ctx.key] = ctx.value; if (ctx.key === 'linked') { leader = photo; if (ctx.value) follow(true); } if (ctx.key === 'show' && ctx.value === 'second' && fitNow) ground.glide({ ...matching(photo), s: Math.min(ground.size[0] / 3600, ground.size[1] / 2600) * 1.1, c: fitNow.forward([1220, 880]) }); return redraw(); }
    if (name === 'locate') { ground.glide({ c: data.here, s: Math.max(ground.view.s, 0.5) }, true); return; }
    if (name === 'cancel') { reset(); return; }
    let e = { type: name, ...ctx };
    if (name === 'primary') {
      if (ui.show !== 'both') return;
      const px = [...photo.view.c], s = Math.hypot(2 / ground.view.s, 2 / photo.view.s * scaleHere(px));
      e = { type: v.primary.key, id: v.primary.key === 'move' ? state.selected : undefined, px, m: [...ground.view.c], s };
      // One side already held: the other crosshair completes the pair.
      if (state.pending.px) e = { type: 'pickGround', m: e.m, s: 2 / ground.view.s }; else if (state.pending.m) e = { type: 'pickImage', px, s: 2 / photo.view.s * scaleHere(px) };
      sides.push('crosshair');
    }
    const before = state; state = handle(state, e);
    if (state === before) return;
    if (state.nextId > before.nextId) record(state.pairs.at(-1));
    if (!state.pending.px && !state.pending.m) sides = [];
    if (name === 'select') { const p = state.pairs.find((q) => q.id === state.selected); if (p) { leader = null; photo.glide({ c: p.px, s: Math.max(photo.view.s, 0.7) }); const m = fitNow && matchingAt(p.px); ground.glide({ c: p.m, s: m ? m.s * Math.max(photo.view.s, 0.7) / photo.view.s : Math.max(ground.view.s, 0.45), r: m ? m.r : ground.view.r }); } }
    else leader = null;
    redraw();
    if (name === 'accept') toast('Accepted. In the app, the photo is now a map layer.');
  }
  const matchingAt = (px) => { const keep = photo.view.c; photo.view.c = px; const m = matching(photo); photo.view.c = keep; return m; };
  function redraw() {
    v = view(state); fitNow = currentFit(state);
    const s = state.pairs.find((p) => p.id === state.selected);
    Object.assign(ui, { selected: s?.id ?? null, selected_off: s?.off ?? false, fit_key: v.fit?.error_m == null ? 'fit_unchecked' : 'fit_error' });
    if (!v.can.preview) ui.show = 'both';
    screen.render({ view: v, ui: { ...ui } }); photo.paint(); ground.paint(); readout();
  }
  function reset() { state = initial(SIZE); log.length = 0; sides = []; since = performance.now(); leader = null; ui.sheet = false; ui.show = 'both'; for (const p of [photo, ground]) { p.fitted = false; p.view = { ...p.home, c: [...p.home.c] }; p.resize(); } redraw(); }

  // ---------- test readout: not part of the app ----------
  function record(p) { const now = performance.now(), t = truePixel(p.m); log.push({ mode: new Set(sides).size > 1 ? 'both' : sides[0], n: log.length + 1, px: Math.hypot(t[0] - p.px[0], t[1] - p.px[1]), m: Math.hypot(...trueGround(p.px).map((x, i) => x - p.m[i])), s: (now - since) / 1000 }); since = now; }
  const median = (a) => { const b = [...a].sort((x, y) => x - y), k = b.length >> 1; return b.length % 2 ? b[k] : (b[k - 1] + b[k]) / 2; };
  /** True error of the fit over the whole board, which only this simulated photo can tell. */
  function trueError() { if (!fitNow) return null; const e = []; for (let i = 1; i < 10; i++) for (let j = 1; j < 8; j++) { const px = [300 + i * 185, 320 + j * 140], a = fitNow.forward(px), b = trueGround(px); e.push((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2); } return Math.sqrt(e.reduce((x, y) => x + y) / e.length); }
  const rows = () => ['crosshair', 'hold', 'both'].map((m) => { const l = log.filter((r) => r.mode === m); return { m, n: l.length, px: l.length ? median(l.map((r) => r.px)) : null, d: l.length ? median(l.map((r) => r.m)) : null, s: l.length ? median(l.map((r) => r.s)) : null }; });
  function readout() {
    const f = (x, d, u) => (x == null ? '–' : `${x.toFixed(d)}${u}`), t = trueError();
    $('modes').tBodies[0].replaceChildren(...rows().map((r) => { const tr = document.createElement('tr'); for (const x of [{ crosshair: 'Crosshair', hold: 'Hold', both: 'One of each' }[r.m], r.n, f(r.px, 1, ' px'), f(r.d, 0, ' m'), f(r.s, 0, ' s')]) { const td = document.createElement('td'); td.textContent = x; tr.append(td); } return tr; }));
    $('truth').textContent = t == null ? 'Add two pairs to see how far off the whole board is.' : `Whole board: really ${metres(t)} off${v.fit.error_m == null ? '; the app cannot tell yet' : `; the app says ${metres(v.fit.error_m)}`}.`;
  }
  let toastTimer; function toast(m) { $('toast').textContent = m; $('toast').hidden = false; clearTimeout(toastTimer); toastTimer = setTimeout(() => { $('toast').hidden = true; }, 3500); }
  $('copy').addEventListener('click', async () => {
    const t = trueError(), text = [`Pair picker test, ${innerWidth}x${innerHeight} at ${devicePixelRatio}x`, ...log.map((r) => `${r.n}. ${r.mode}: ${r.px.toFixed(1)} px, ${r.m.toFixed(0)} m, ${r.s.toFixed(0)} s`), t == null ? '' : `Board: true ${t.toFixed(0)} m, shown ${v.fit.error_m?.toFixed(0) ?? '-'} m, ${v.fit.method}`].filter(Boolean).join('\n');
    try { await navigator.clipboard.writeText(text); toast('Results copied'); } catch { $('copied').hidden = false; $('copied').value = text; $('copied').select(); }
  });
  $('reset').addEventListener('click', () => { reset(); $('panel').classList.remove('open'); });
  const togglePanel = () => $('panel').classList.toggle('open'); $('openPanel').addEventListener('click', togglePanel); $('closePanel').addEventListener('click', togglePanel);
  $('states').append(...Object.entries(scenarios).map(([k, s]) => { const a = document.createElement('a'); a.href = `#${k}`; a.textContent = s.title; return a; }));
  function openState() {
    const k = location.hash.slice(1), s = scenarios[k]; if (!s) return;
    reset(); state = s.events.reduce(handle, initial(SIZE)); redraw();
    const p = v.pairs.find((q) => q.selected); if (p) { photo.set({ c: p.px, s: 0.7 }); const m = matching(photo); ground.set({ c: p.m, s: m.s, r: m.r }); } else if (fitNow) { leader = photo; follow(); }
    for (const a of $('states').children) a.setAttribute('aria-current', a.hash === location.hash ? 'true' : 'false'); $('panel').classList.remove('open');
  }
  addEventListener('hashchange', openState);

  // Divider between the two pictures
  redraw(); await new Promise((r) => requestAnimationFrame(r));
  const div = document.querySelector('.divider'), panes = document.querySelector('.panes'); let drag = false;
  const share = (x) => panes.style.setProperty('--share', Math.min(0.75, Math.max(0.25, x)));
  const wide = () => getComputedStyle(panes).flexDirection === 'row';
  div.addEventListener('pointerdown', (e) => { drag = true; div.setPointerCapture(e.pointerId); }); div.addEventListener('pointerup', () => { drag = false; });
  div.addEventListener('pointermove', (e) => { if (!drag) return; const r = panes.getBoundingClientRect(); share(wide() ? (e.clientX - r.left) / r.width : (e.clientY - r.top) / r.height); });
  div.addEventListener('keydown', (e) => { const d = { ArrowUp: -0.05, ArrowLeft: -0.05, ArrowDown: 0.05, ArrowRight: 0.05 }[e.key]; if (d) { share(Number(panes.style.getPropertyValue('--share') || 0.5) + d); e.preventDefault(); } });
  $('loading').remove(); openState();
  window.proto = { photo, ground, get state() { return state; }, get view() { return v; }, dispatch, truePixel, data };
}
main().catch((e) => { $('loading').textContent = `The prototype could not start: ${e.message}`; console.error(e); });
