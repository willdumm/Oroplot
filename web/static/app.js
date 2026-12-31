// Monoplot front-end: wires the photo, terrain and map panes, the sidebar and the engine worker together.
import { Engine, IS_MOCK } from './client.js';
import { greyAt, loadPhoto, photoOf, readExif } from './photo.js';
import { isClip, openClip, decodeClip, readStillExtras } from './clip.js';
import { fixError, gpsTrack } from './pair.js';
import { MapView } from './mapview.js';
import { paintOverlay, hitTest, hitRidge } from './overlay.js';
import { SourcesPanel } from './sources.js';
import { clamp, distColor, fmtDist, hfovFrom35mm, wrap180, wrap360 } from './geo.js';
import { initTerrainUI } from './terrainui.js';
import { PoseControl, offsetEN, enOffset } from './posecontrol.js';
import { PaneView } from './view.js';
import { TraceTool } from './trace.js';

const $ = (id) => document.getElementById(id);
const STORE_KEY = 'monoplot.features.v1';
const DEFAULT_FOV = 65;
const TUNE = [
  { k: 'yaw', label: 'Yaw', min: -15, max: 15, step: 0.1, unit: '°' },
  { k: 'pitch', label: 'Pitch', min: -8, max: 8, step: 0.1, unit: '°' },
  { k: 'roll', label: 'Roll', min: -8, max: 8, step: 0.1, unit: '°' },
  { k: 'fov', label: 'FOV', min: -20, max: 20, step: 0.1, unit: '°' },
  { k: 'alt', label: 'Alt', min: -150, max: 150, step: 1, unit: ' m' },
  { k: 'e', label: 'East', min: -100, max: 100, step: 1, unit: ' m' },
  { k: 'n', label: 'North', min: -100, max: 100, step: 1, unit: ' m' },
];
let T3 = null; // 3D terrain view (terrainui.js), created at the end of this file

const S = {
  photo: null,
  // The clip whose middle frame is the photo: {duration, frames, tracked, down, gpsAge, gps, focal, busy}.
  clip: null,
  // A second photo of the scene: {ready, sizes, extras, exif (each of both photos), hfov, track, focal}.
  pair: null,
  prior: null, yaw: 0, yawUnknown: true, hfov: DEFAULT_FOV, alt: null, gps: null,
  raw: null, rows: null, hints: null, erased: null, camera: null, tune: { yaw: 0, pitch: 0, roll: 0, fov: 0, alt: 0 },
  model: null, proj: null, features: { type: 'FeatureCollection', features: [] },
  control: [], pending: null, hover: null,
  // Near-ridge hints: {ridge: [[lon, lat, alt], …] (render's world points), stroke: [[x, y], …], dist_m}.
  ridgeHints: [],
  photoMode: null, // null | 'erase' | 'guide' | 'ctrl-photo' | 'ridge'
  mapMode: 'view', poseMode: false, moveMode: false, blinkOff: false, solving: false,
  result: null, // {text, low}: the last solve in one line
  skyUncertain: false, skyHidden: false, // skyHidden: the page, not the user, turned the skyline line off
};

// ---------- small UI helpers ----------
let noticeTimer;
function notify(msg, kind = 'warn', ms = 0) {
  const n = $('notice');
  clearTimeout(noticeTimer);
  if (!msg) { n.hidden = true; return; }
  $('noticeText').textContent = msg; n.className = `notice ${kind}`; n.hidden = false;
  if (ms) noticeTimer = setTimeout(() => { n.hidden = true; }, ms);
}
$('noticeClose').addEventListener('click', () => notify(''));
const fmt = (v, d = 1) => (v == null || Number.isNaN(v) ? '-' : v.toFixed(d));
function fillKv(dl, pairs) {
  dl.replaceChildren();
  for (const [k, v] of pairs) {
    const dt = document.createElement('dt'), dd = document.createElement('dd');
    dt.textContent = k; dd.textContent = v;
    dl.append(dt, dd);
  }
}
const busy = (btn, on) => { btn.disabled = on; btn.dataset.busy = on ? '1' : ''; };

// ---------- engine ----------
let engine = null, sourcesPanel = null, readyText = '', sourceIdx = [];
try {
  engine = new Engine();
  sourcesPanel = new SourcesPanel({
    call: (op, args) => call(op, args),
    notify,
    onApplied: (r) => {
      sourceIdx = sourcesPanel.payload().idx;
      showSources(r);
      // The DEM changed: previous solve/render may no longer match.
      S.model = null; paint();
      checkGround();
      if (S.camera) { scheduleRefresh({ render: true, project: true }, 0); notify('Terrain sources changed. The model was re-rendered; solve again if the alignment looks off.', 'info', 8000); }
    },
  });
  const initSrc = sourcesPanel.payload();
  sourceIdx = initSrc.idx;
  engine.request('init', { sources: initSrc.sources }, { onProgress: (m) => { $('engineStatus').textContent = `engine: ${m}`; } })
    .then((r) => {
      sourcesPanel.applyResult(r, sourceIdx);
      const bad = showSources(r);
      if (bad.length) notify(`Terrain source not available: ${bad.map((s) => `${s.name} (${s.error})`).join('; ')}. It is tried again at each solve; until it opens, terrain may be missing.`, 'warn');
    })
    .catch((e) => engineDown(e));
} catch (e) { engineDown(e); }
/** Shows the state of the terrain sources in the engine chip; returns those that failed. */
function showSources(r) {
  const bad = (r?.sources ?? []).filter((s) => !s.ok);
  readyText = `engine: ready${IS_MOCK ? ' (mock)' : ''}${r?.max_zoom ? ` · z${r.max_zoom}` : ''}${bad.length ? ` · ${bad.length} source${bad.length > 1 ? 's' : ''} failed` : ''}`;
  $('engineStatus').textContent = readyText;
  return bad;
}
function engineDown(e) {
  const s = $('engineStatus');
  s.textContent = 'engine: failed'; s.classList.add('bad');
  notify(`The terrain engine could not start (${e.message}). Detecting and aligning will not work.`, 'error');
}
// Tile-fetch progress of overlay refreshes (can take many seconds on cold caches) shows in the engine chip.
function engineProgress(m) {
  if (readyText) $('engineStatus').textContent = m ? `engine: ${m}` : readyText;
}
const call = (op, args, opts) => {
  if (!engine) return Promise.reject(new Error('engine not available'));
  return engine.request(op, args, opts).then((r) => {
    // A solve reopened a terrain source that had failed.
    if (r?.sources && ['solve', 'clip_register', 'pair_register'].includes(op)) { sourcesPanel.applyResult(r.sources, sourceIdx); showSources(r.sources); }
    return r;
  });
};

// ---------- what is possible now ----------
/** Everything in the sidebar that depends on the state: what is enabled, what the buttons say, what comes next. */
function syncUI() {
  const p = !!S.photo, loc = p && !!S.prior, n = S.ridgeHints.length;
  $('placeBtn').disabled = !p;
  $('solveBtn').disabled = !(loc && S.rows) || S.solving;
  $('secClip').hidden = !S.clip; $('clipBtn').disabled = !(loc && S.clip?.tracked) || S.solving;
  $('secPair').hidden = !p || !!S.clip; $('pairBtn').disabled = !(loc && S.pair?.ready) || S.solving;
  $('pairThumb').hidden = $('pairBox').hidden = !S.pair?.ready; $('pairHint').hidden = !!S.pair?.ready;
  $('pairOpen').textContent = S.pair ? 'Use another photo' : 'Add a photo'; $('pairInput').disabled = S.solving || (!!S.pair && !S.pair.ready);
  $('solveBtn').textContent = n ? `Solve with ${n} ridge${n > 1 ? 's' : ''}` : S.camera && !S.camera.manual ? 'Solve again' : 'Solve camera';
  $('resolveBtn').hidden = !(S.camera && S.rows); $('resolveBtn').disabled = S.solving;
  $('ridgeAdd').disabled = !S.model?.ridges?.length; $('ctrlAdd').disabled = !loc; $('poseBtn').disabled = !loc;
  for (const id of ['guideBtn', 'eraseBtn', 'restoreBtn']) $(id).disabled = !S.rows;
  $('detectBtn').hidden = !p || !!S.rows; // only after a failed detection: "Start over" gives the detected line back
  $('exportBtn').disabled = !p;
  $('dropHint').hidden = p; $('legend').hidden = !S.model; $('photoBox').hidden = !p;
  $('ridgeHint').textContent = !S.camera ? 'After a solve, for ridgelines that miss the photo.'
    : !n ? 'Click a coloured line that misses, then trace the edge it belongs on.'
    : n === 1 ? 'One ridge alone can pull a good pose away. Match one or two more, at least one of them near.'
    : S.ridgeHints.every((h) => h.dist_m > 3000) ? 'All of these are far away. A near ridge pins the position better.' : 'Ready to solve again.';
  const adjusted = Object.values(S.tune).some((v) => Math.abs(v || 0) > 1e-6);
  $('resultBox').hidden = !S.result;
  if (S.result) {
    $('resultLine').textContent = S.result.text + (adjusted ? ' · adjusted by hand' : '');
    $('resultLine').classList.toggle('bad', S.result.low);
  }
  $('nextHint').textContent = !p ? 'Open a photo to begin.' : !loc ? 'Next: click the map where the photo was taken.'
    : S.clip && !S.camera ? 'Check the speed range, then solve from the clip.'
    : S.pair?.ready && !S.camera ? 'Check the distance range, then solve from both photos.'
    : !S.rows ? '' : !S.camera ? 'Check the orange skyline, then solve.' : '';
  $('nextHint').hidden = !$('nextHint').textContent;
}

// ---------- panes ----------
const work = $('work');
/** Shows or hides the panes beside the photo. */
function setPanes({ map: m = !$('mapPane').hidden, terrain: t = !$('terrPane').hidden }) {
  $('mapPane').hidden = !m; $('terrPane').hidden = !t;
  $('aside').hidden = $('divider').hidden = !(m || t);
  work.classList.toggle('split', m || t);
  $('mapBtn').setAttribute('aria-pressed', String(m)); $('terrBtn').setAttribute('aria-pressed', String(t));
  if (!m && S.mapMode !== 'view' && !(S.mapMode === 'pick' && t)) cancelAll();
  if (t && linked) terrView.set(photoView);
  T3?.refresh();
}
$('mapBtn').addEventListener('click', () => setPanes({ map: $('mapPane').hidden }));
$('terrBtn').addEventListener('click', () => setPanes({ terrain: $('terrPane').hidden }));
$('sideBtn').addEventListener('click', () => {
  const hide = document.body.classList.toggle('no-side');
  $('sideBtn').setAttribute('aria-pressed', String(!hide));
});
/** Splits the window sideways or into rows, whichever shows the photo larger. */
function layoutPanes() {
  const w = work.clientWidth, h = work.clientHeight, a = S.photo ? S.photo.W / S.photo.H : 4 / 3;
  work.classList.toggle('stack', Math.min(w / a, h / 2) > Math.min(w / 2 / a, h));
}
new ResizeObserver(layoutPanes).observe(work);
$('divider').addEventListener('pointerdown', (e) => { e.preventDefault(); $('divider').setPointerCapture(e.pointerId); });
$('divider').addEventListener('pointermove', (e) => {
  if (!$('divider').hasPointerCapture(e.pointerId)) return;
  const r = work.getBoundingClientRect();
  const f = work.classList.contains('stack') ? (e.clientY - r.top) / r.height : (e.clientX - r.left) / r.width;
  work.style.setProperty('--split', clamp(f * 100, 15, 85).toFixed(1));
});
$('divider').addEventListener('dblclick', () => work.style.removeProperty('--split'));
addEventListener('pointerdown', (e) => { if (!e.target.closest?.('#layers')) $('layers').open = false; });

// ---------- modes ----------
// At most one is on: a photo tool, a map tool, or adjusting the pose. Without one, dragging pans the view.
const MODE_TEXT = {
  erase: 'Brush over trees, clouds and anything that is not the skyline.',
  'ctrl-photo': 'Click a recognisable spot in the photo.',
  pose: 'Drag turns the camera. Shift+drag rolls, Alt+drag moves, Alt+wheel changes the view angle. Arrows nudge.',
  place: 'Click the map where the photo was taken.',
  pick: 'Now click the same spot on the map or the 3D terrain.',
  point: 'Click the map to add points.',
  line: 'Click the map to add vertices, double-click to finish.',
  polygon: 'Click the map to add corners, double-click to finish.',
  delete: 'Click a drawing on the map or in the photo to delete it.',
};
function syncModes() {
  const m = S.photoMode || (S.poseMode ? 'pose' : S.mapMode === 'view' ? null : S.mapMode), draft = m === 'line' || m === 'polygon', traces = m === 'guide' || m === 'ridge';
  $('modebar').hidden = !m;
  $('modeText').textContent = m === 'ridge' && !ridgePick ? 'Click a coloured ridgeline in the photo.' : traces ? traceText(m) : MODE_TEXT[m] || '';
  $('brushRow').hidden = m !== 'erase'; $('moveBtn').hidden = m !== 'pose'; $('finishBtn').hidden = !draft && !trace.canFinish;
  $('segBtn').hidden = !traces; $('undoBtn').hidden = !(trace.segments && trace.pts);
  $('modeDone').textContent = draft || m === 'pick' || (m === 'ridge' && ridgePick) || (trace.segments && trace.pts) ? 'Cancel' : 'Done';
  const press = (id, on) => $(id).setAttribute('aria-pressed', String(on));
  press('guideBtn', m === 'guide'); press('eraseBtn', m === 'erase'); press('ridgeAdd', m === 'ridge');
  press('ctrlAdd', m === 'ctrl-photo' || m === 'pick'); press('poseBtn', m === 'pose'); press('placeBtn', m === 'place'); press('moveBtn', S.moveMode); press('segBtn', trace.segments);
  document.querySelectorAll('#drawTools [data-tool]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.tool === m)));
  $('tuneBox').hidden = m !== 'pose';
  for (const el of [stage, $('terrSurface')]) {
    el.classList.toggle('posing', m === 'pose');
    el.classList.toggle('picking', el === stage ? m === 'ctrl-photo' : m === 'pick');
  }
  stage.classList.toggle('erasing', m === 'erase'); stage.classList.toggle('tool', traces);
}
function traceText(m) {
  const along = m === 'ridge' ? 'the edge where the photo shows this ridge' : 'the real skyline where the line is wrong';
  return trace.segments ? `Click along ${along}. Double-click to finish.`
    : m === 'ridge' ? `Now hold and trace ${along}.` : `Stroke roughly along ${along}.`;
}
/** Turns a mode on (or off, when it already is). `kind`: 'photoMode' | 'mapMode' | 'poseMode'. */
function toggleMode(kind, value) {
  const was = S[kind] === value;
  cancelAll();
  if (was) return;
  if (kind === 'mapMode') { setPanes({ map: true }); setMapMode(value); } else { S[kind] = value; if (value === 'guide' || value === 'erase') restoreSkyline(); syncModes(); paint(); }
  work.focus({ preventScroll: true });
}
$('modeDone').addEventListener('click', cancelAll);

// ---------- photo panel ----------
// ---------- photo panel ----------
const photoCanvas = $('photoCanvas'), overlay = $('overlayCanvas'), stage = $('stage'), lines = $('t3dLines');
let paintQueued = false, photoDirty = false, sharpen = 0, photoMoving = false, ridgePick = null, linked = true;
const showOpts = () => ({
  showSkyline: $('showSky').checked,
  showModel: $('showModel').checked && !S.blinkOff && !S.posing, // stale while a pose gesture is in progress
  showDrawings: $('showDraw').checked && !S.posing,
  modelOpacity: Number($('modelOpacity').value),
  swipe: Number($('swipe').value),
});

function paint() {
  if (paintQueued) return;
  paintQueued = true;
  requestAnimationFrame(() => {
    paintQueued = false;
    if (!S.photo) return;
    if (photoDirty) { photoDirty = false; paintPhoto(); }
    paintOn(overlay, photoView, S.photoMode === 'erase' && eraserPos != null ? { x: eraserPos, r: Number($('brushSize').value) } : null);
    if (!$('terrPane').hidden) paintOn(lines, terrView, null, { swipe: 1 });
  });
}
/** Sizes a canvas to its pane and returns [context, view rectangle, device pixel ratio], cleared; null while the pane has no size. */
function paneContext(cv, view) {
  const r = view.rect(), dpr = window.devicePixelRatio || 1; if (!r) return null;
  const cw = Math.round(view.el.clientWidth * dpr), ch = Math.round(view.el.clientHeight * dpr);
  if (cv.width !== cw || cv.height !== ch) { cv.width = cw; cv.height = ch; }
  const ctx = cv.getContext('2d');
  ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.clearRect(0, 0, cw, ch);
  return [ctx, r, dpr];
}
function paintPhoto() {
  const c = paneContext(photoCanvas, photoView); if (!c || !$('showPhoto').checked) return;
  const [g, r, dpr] = c, src = r.k * dpr > 1 ? S.photo.full : S.photo.work; // full resolution once the working size is enlarged
  // Smooth scaling of a full-size photo can take a good part of a second without a GPU: only once the view rests.
  g.imageSmoothingQuality = photoMoving ? 'low' : 'high';
  clearTimeout(sharpen);
  if (photoMoving) sharpen = setTimeout(() => { photoMoving = false; photoDirty = true; paint(); }, 200);
  g.drawImage(src, r.left * dpr, r.top * dpr, r.width * dpr, r.height * dpr);
}
function paintOn(cv, view, eraser, extra) {
  const c = paneContext(cv, view); if (!c) return;
  const [ctx, r, dpr] = c, { W, H } = S.photo;
  paintOverlay(ctx, r.k * dpr, {
    W, H, detected: S.rows, hints: S.hints, trace: trace.pts && { pts: trace.tip ? [...trace.pts, trace.tip] : trace.pts, points: trace.segments ? trace.pts.length : 0, ridge: S.photoMode === 'ridge' }, model: S.model, proj: S.proj, control: S.control,
    pendingControl: S.pending, hoverId: S.hover, ridgeHints: S.ridgeHints, ridgeHover,
  }, { ...showOpts(), ...extra, unit: dpr, eraser, ox: r.left * dpr, oy: r.top * dpr });
}

// View zoom. The photo and the terrain move together unless unlinked.
function viewChanged(view, fromUser) {
  if (fromUser && linked && !$('terrPane').hidden) (view === photoView ? terrView : photoView).set(view);
  view.el.classList.toggle('zoomed', view.z > 1);
  if (view === photoView) photoDirty = photoMoving = true;
  T3?.layout(); paint();
}
const viewSize = () => S.photo && { W: S.photo.W, H: S.photo.H };
/** Alt+wheel changes the camera's view angle while adjusting the pose; every other wheel zooms the view. */
const claimsWheel = (e) => S.poseMode && e.altKey;
const photoView = new PaneView(stage, {
  size: viewSize, onChange: viewChanged, claimsWheel, cancelTool: () => cancelStroke(),
  claimsDrag: () => S.poseMode || S.photoMode === 'erase' || trace.claimsDrag,
});
const terrView = new PaneView($('terrSurface'), {
  size: viewSize, onChange: viewChanged, claimsWheel, cancelTool: () => cancelStroke(), claimsDrag: () => S.poseMode,
});
for (const box of document.querySelectorAll('.zoombar')) {
  const view = box.dataset.view === 'photo' ? photoView : terrView;
  for (const [text, label, fn] of [['−', 'Zoom out', () => view.zoomBy(1 / 1.5)], ['+', 'Zoom in', () => view.zoomBy(1.5)], ['Fit', 'Show the whole photo', () => view.fit()]]) {
    const b = document.createElement('button');
    Object.assign(b, { type: 'button', className: 'btn small', textContent: text, title: label }); b.setAttribute('aria-label', label);
    b.addEventListener('click', fn); box.append(b);
  }
}
$('linkBtn').addEventListener('click', () => {
  linked = !linked; $('linkBtn').setAttribute('aria-pressed', String(linked));
  if (linked) terrView.set(photoView);
});
$('showSky').addEventListener('input', () => { S.skyHidden = false; });
/** Hides a doubtful skyline that a solve from motion did not need, until it is worked on or used. */
function hideUnusedSkyline() {
  if (S.skyUncertain && $('showSky').checked) { $('showSky').checked = false; S.skyHidden = true; }
}
function restoreSkyline() {
  if (S.skyHidden) { $('showSky').checked = true; S.skyHidden = false; paint(); }
}
for (const id of ['showSky', 'showModel', 'showDraw', 'modelOpacity', 'swipe']) $(id).addEventListener('input', paint);
$('showPhoto').addEventListener('input', () => { photoDirty = true; paint(); });

let blinkTimer = null;
$('blinkBtn').addEventListener('click', () => {
  const on = $('blinkBtn').getAttribute('aria-pressed') !== 'true';
  $('blinkBtn').setAttribute('aria-pressed', String(on));
  clearInterval(blinkTimer); S.blinkOff = false;
  if (on) blinkTimer = setInterval(() => { S.blinkOff = !S.blinkOff; T3?.layout(); paint(); }, 600);
  T3?.layout(); paint();
});

function buildLegend() {
  const lg = $('legend');
  const stops = [500, 1000, 2000, 5000, 10000, 20000, 50000];
  const pos = (d) => (Math.log(d / 500) / Math.log(100)) * 100;
  lg.style.background = `linear-gradient(90deg, ${stops.map((d) => `${distColor(d)} ${pos(d).toFixed(1)}%`).join(', ')})`;
  for (const d of [500, 2000, 10000, 50000]) {
    const s = document.createElement('span');
    s.textContent = fmtDist(d); s.style.left = `${pos(d)}%`;
    lg.append(s);
  }
}
buildLegend();

// Pointer position on the photo -> working-image px
const toWork = (e) => photoView.toWork(e);

// The line being drawn over the photo: a part of the skyline, or the edge a picked ridge belongs on.
const trace = new TraceTool(overlay, {
  active: () => !!S.photo && ((S.photoMode === 'guide' && !!S.rows) || (S.photoMode === 'ridge' && !!ridgePick)),
  toWork, size: viewSize,
  onChange: (pointsChanged) => { if (pointsChanged) syncModes(); paint(); },
  onFinish: (pts) => (S.photoMode === 'ridge' ? finishRidge(pts) : finishGuide(pts)),
});
$('segBtn').addEventListener('click', () => { trace.segments = !trace.segments; work.focus({ preventScroll: true }); });
$('undoBtn').addEventListener('click', () => trace.undo());

// Eraser: erased columns stay empty (and lose their hints) until Restore or a fresh Detect.
let eraserPos = null, erasing = false, beforeErase = null;
function eraseAt(x) {
  if (!S.rows) return;
  const r = Number($('brushSize').value);
  for (let i = Math.max(0, Math.round(x - r)); i <= Math.min(S.rows.length - 1, Math.round(x + r)); i++) {
    S.rows[i] = null; S.erased[i] = 1; S.hints[i] = null;
  }
}
// Guide: a rough stroke along the real skyline. Its columns become hints (rows the engine keeps the
// skyline near), and the whole width is detected again with every hint so far.
/** Per-column rows of a stroke (working px), linearly interpolated between its points. */
function strokeColumns(pts, W) {
  const out = new Map();
  for (let i = 0; i < pts.length; i++) {
    const [x0, y0] = pts[i], [x1, y1] = pts[Math.min(i + 1, pts.length - 1)];
    const a = Math.max(0, Math.ceil(Math.min(x0, x1))), b = Math.min(W - 1, Math.floor(Math.max(x0, x1)));
    for (let c = a; c <= b; c++) out.set(c, x1 === x0 ? (y0 + y1) / 2 : y0 + ((c - x0) / (x1 - x0)) * (y1 - y0));
  }
  return out;
}
function finishGuide(pts) {
  const cols = strokeColumns(pts, S.photo.W);
  if (cols.size < 2) return;
  for (const [c, y] of cols) { S.hints[c] = y; S.erased[c] = 0; }
  paint();
  runDetect(true);
}
// Ridge: click a model ridgeline, then trace the edge the photo shows for it. Two gestures, so
// that the way from the misplaced line to the edge is not part of the stroke.
let ridgeHover = null;
function finishRidge(stroke) {
  const xs = stroke.map((p) => p[0]);
  if (Math.max(...xs) - Math.min(...xs) < 15) {
    notify('Trace a longer stretch of the edge, sideways across the photo, for the highlighted ridge.', 'warn'); return;
  }
  S.ridgeHints.push({ ridge: ridgePick.world, stroke, dist_m: ridgePick.dist_m });
  ridgePick = null; ridgeHover = null;
  notify(''); syncModes(); syncControls();
}
overlay.addEventListener('pointerdown', (e) => {
  if (!S.photo || S.photoMode !== 'erase') return;
  beforeErase = { rows: S.rows.slice(), erased: S.erased.slice(), hints: S.hints.slice() };
  erasing = true; overlay.setPointerCapture(e.pointerId);
  eraserPos = toWork(e)[0]; eraseAt(eraserPos); paint();
});
overlay.addEventListener('pointermove', (e) => {
  if (!S.photo) return;
  const [x, y, k] = toWork(e);
  if (S.photoMode === 'guide') return;
  if (S.photoMode === 'ridge') {
    if (!ridgePick) { ridgeHover = hitRidge(S.model, x, y, 14 / k); paint(); }
    return;
  }
  if (S.photoMode === 'erase') {
    eraserPos = x; if (erasing) eraseAt(x); paint(); return;
  }
  if (e.pointerType === 'touch') return;
  const id = hitTest(S.proj, x, y, 10 / k);
  if (id !== S.hover) setHover(id);
});
overlay.addEventListener('pointerup', () => { erasing = false; });

/** Forgets the stroke or pose drag in progress: a second finger came down to move the view. */
function cancelStroke() {
  if (erasing && beforeErase) Object.assign(S, beforeErase);
  trace.interrupt(); erasing = false; poseControls.forEach((c) => c.cancel()); paint();
}
overlay.addEventListener('pointercancel', cancelStroke);
overlay.addEventListener('pointerleave', () => { eraserPos = null; if (S.hover) setHover(null); paint(); });
overlay.addEventListener('click', (e) => {
  if (!S.photo) return;
  const [x, y, k] = toWork(e);
  if (S.photoMode === 'ridge') {
    if (ridgePick) return;
    ridgePick = ridgeHover = hitRidge(S.model, x, y, 14 / k);
    notify(ridgePick ? '' : 'Click one of the coloured ridgelines.', 'info', 3000);
    syncModes(); paint();
  } else if (S.photoMode === 'ctrl-photo') {
    if (x < 0 || y < 0 || x > S.photo.W || y > S.photo.H) return;
    S.pending = [x, y]; S.photoMode = null;
    if ($('mapPane').hidden && $('terrPane').hidden) setPanes({ map: true });
    setMapMode('pick'); paint();
  } else if (S.mapMode === 'delete') {
    const id = hitTest(S.proj, x, y, 12 / k);
    if (id) deleteFeature(id);
  }
});

$('eraseBtn').addEventListener('click', () => toggleMode('photoMode', 'erase'));
$('guideBtn').addEventListener('click', () => toggleMode('photoMode', 'guide'));

// Adjusting the pose by hand: drags on the photo or the terrain pane turn the camera.
const poseOpts = {
  getCamera: currentCamera, setCamera: setPose,
  isActive: () => S.poseMode && !!S.photo && !!S.camera,
  mode: () => (S.moveMode ? 'move' : 'look'), keyTarget: work,
};
const poseControls = [
  new PoseControl(overlay, { ...poseOpts, toWork }),
  new PoseControl(lines, { ...poseOpts, toWork: (e) => terrView.toWork(e), keys: false }),
];
$('poseBtn').addEventListener('click', async () => {
  if (S.poseMode) { cancelAll(); return; }
  if (!(await ensureCamera())) return;
  toggleMode('poseMode', true); updateAgl(); $('tuneBox').scrollIntoView({ block: 'nearest' });
  // Something has to show the pose while it is dragged (the model lines only follow afterwards).
  if ($('terrPane').hidden && Number($('t3dBlend').value) === 0) setPanes({ terrain: true });
});
$('moveBtn').addEventListener('click', () => { S.moveMode = !S.moveMode; syncModes(); });
$('restoreBtn').addEventListener('click', () => {
  restoreSkyline();
  if (!S.raw) return;
  S.rows = S.raw.slice(); S.hints.fill(null); S.erased.fill(0); paint();
});

// ---------- map ----------
let map = null;
function setMapMode(m) { S.mapMode = m; map?.setMode(m); syncModes(); }

function setHover(id) {
  S.hover = id; map?.setHover(id); paint();
}

try {
  map = new MapView($('map'), {
    onCameraMove: (lon, lat, final) => {
      S.prior.lon = lon; S.prior.lat = lat; syncLocation(false);
      if (S.camera) setPose({ ...currentCamera(), lon, lat }, final);
      if (final) checkGround();
    },
    onHeading: (yaw, final) => {
      S.yaw = yaw; S.yawUnknown = false; syncLocation(false);
      if (S.camera) setPose({ ...currentCamera(), yaw }, final);
    },
    onPlace: (lon, lat) => { placeCamera(lon, lat); setMapMode('view'); },
    onPick: finishControl,
    onHover: setHover,
    onDelete: deleteFeature,
    onDraw: addFeature,
    onDraftChange: () => {},
    onError: (m) => notify(m, 'error', 7000),
  });
} catch (e) {
  notify(`The map could not start (${e.message}).`, 'error');
}

// ---------- location ----------
function priorForMap() {
  return { lon: S.prior.lon, lat: S.prior.lat, yaw: S.yawUnknown ? null : S.yaw, hfov: S.hfov };
}
function placeCamera(lon, lat) {
  const first = !S.prior;
  S.prior = { lon, lat };
  map?.setPrior(priorForMap());
  if (first) map?.flyTo(lon, lat, 11);
  syncLocation(false);
  checkGround();
  T3?.refresh();
}
function syncLocation(pushToMap = true) {
  const p = S.prior;
  $('locPos').textContent = p ? `${p.lat.toFixed(5)}, ${p.lon.toFixed(5)}` : 'not set';
  $('yawNum').value = S.yawUnknown ? '' : S.yaw.toFixed(0);
  syncSearch();
  $('fovNum').value = S.hfov.toFixed(1);
  $('altNum').value = S.alt == null ? '' : Math.round(S.alt);
  $('placeBtn').textContent = p ? 'Move' : 'Set on map';
  if (p && pushToMap) map?.updatePrior({ yaw: S.yawUnknown ? null : S.yaw, hfov: S.hfov });
  syncUI();
}
/** Without a heading, all directions are searched whatever is chosen. */
function syncSearch() {
  $('searchRange').disabled = S.yawUnknown;
  if (S.yawUnknown) $('searchRange').value = 180;
}
let groundTok = 0, groundTimer;
function checkGround() {
  clearTimeout(groundTimer);
  groundTimer = setTimeout(async () => {
    if (!S.prior) return;
    const tok = ++groundTok;
    $('locElev').textContent = '';
    try {
      const r = await call('elevation', { lon: S.prior.lon, lat: S.prior.lat });
      if (tok !== groundTok) return;
      if (r.elev == null) {
        $('locElev').textContent = '· no terrain data here';
        notify('This location is outside the terrain coverage. Move the camera marker onto land covered by the terrain data.', 'warn');
      } else {
        $('locElev').textContent = `· ground ${Math.round(r.elev)} m`;
        if ($('noticeText').textContent.includes('outside the terrain coverage')) notify('');
      }
    } catch (e) { if (tok === groundTok) $('locElev').textContent = ''; }
  }, 250);
}
$('placeBtn').addEventListener('click', () => toggleMode('mapMode', 'place'));
$('yawNum').addEventListener('input', (e) => {
  const v = parseFloat(e.target.value);
  S.yawUnknown = !Number.isFinite(v);
  if (!S.yawUnknown) S.yaw = wrap360(v);
  map?.updatePrior({ yaw: S.yawUnknown ? null : S.yaw }); syncSearch();
});
$('fovNum').addEventListener('input', (e) => {
  const v = parseFloat(e.target.value); if (!Number.isFinite(v)) return;
  S.hfov = clamp(v, 10, 120);
  $('fovSrc').textContent = 'set by hand'; $('fovSrc').title = '';
  map?.updatePrior({ hfov: S.hfov });
});
$('altNum').addEventListener('input', (e) => { const v = parseFloat(e.target.value); S.alt = Number.isFinite(v) ? v : null; });

// ---------- photo loading ----------
let openSeq = 0;
/** Opens a photo, two photos of one scene, or a clip with or without its still photo. */
async function onFiles(files) {
  const list = [...(files ?? [])], clip = list.find(isClip);
  if (clip) await onClip(clip, list.find((f) => !isClip(f)));
  else if (await onFile(list[0]) && list[1]) await onSecondPhoto(list[1]);
}
/** Opens a photo; whether it did. */
async function onFile(file) {
  if (!file) return false;
  const seq = ++openSeq;
  // HEIC from some platforms has an empty MIME type, so only reject files that are clearly not images.
  if (file.type && !file.type.startsWith('image/') && !/\.(jpe?g|png|webp|heic|heif|avif)$/i.test(file.name)) {
    notify('That does not look like an image file.', 'error'); return false;
  }
  notify('Reading photo…', 'info');
  let photo;
  try { photo = await loadPhoto(file); } catch (e) { if (seq === openSeq) notify(e.message, 'error'); return false; }
  if (seq !== openSeq) return false;
  showPhoto(photo);
  return true;
}
/** Makes `photo` the open photo, with a new start: `clip` is the clip it is a frame of, if any. */
function showPhoto(photo, clip = null) {
  notify('');
  cancelAll();
  restoreSkyline(); S.skyUncertain = false;
  S.photo = photo; S.clip = clip; S.pair = null; $('pairInfo').textContent = '';
  Object.assign(S, { raw: null, rows: null, hints: null, erased: null, camera: null, model: null, proj: null, control: [], ridgeHints: [], pending: null, hover: null, result: null });
  S.tune = { yaw: 0, pitch: 0, roll: 0, fov: 0, alt: 0 };
  layoutPanes(); T3?.reset(); photoView.fit(); terrView.fit();
  map?.setSolved(null); syncControls();

  const x = photo.exif;
  fillKv($('photoInfo'), [
    ['Size', `${photo.fullW}×${photo.fullH} px (working ${photo.W}×${photo.H})`],
    ['Camera', [x.make, x.model].filter(Boolean).join(' ') || 'unknown'],
    ['Taken', x.date && !Number.isNaN(+x.date) ? x.date.toLocaleString() : 'unknown'],
    ['GPS', x.gps ? `${x.gps.lat.toFixed(5)}, ${x.gps.lon.toFixed(5)}` : 'none in photo'],
    ['Heading', x.heading != null ? `${x.heading.toFixed(0)}°` : 'none in photo'],
    ['Focal (35mm)', x.f35 ? `${x.f35} mm` : 'none in photo'],
  ]);

  S.hfov = x.hfov ? clamp(x.hfov, 10, 120) : DEFAULT_FOV;
  fovSource(x.hfov ? 'from the photo' : 'a guess', x.hfov ? `From the photo's focal length (${x.f35} mm equivalent).` : `No focal length in the photo, using the default ${DEFAULT_FOV}°.`);
  lensFov(photo);
  S.alt = x.alt;
  // The photo's own GPS fix: a soft prior for the solver, kept even if the marker is moved.
  S.gps = x.gps && Number.isFinite(x.alt) ? { lon: x.gps.lon, lat: x.gps.lat, alt: x.alt } : null;
  S.yawUnknown = x.heading == null; S.yaw = x.heading ?? 0;
  if (x.gps) {
    S.prior = { lon: x.gps.lon, lat: x.gps.lat };
    map?.setPrior(priorForMap()); map?.flyTo(x.gps.lon, x.gps.lat, 11);
      checkGround();
  } else {
    S.prior = null; map?.setPrior(null);
    toggleMode('mapMode', 'place');
  }
  $('locElev').textContent = '';
  syncLocation();
  T3?.refresh();
  runDetect(false);
}
/** Where the view angle comes from: a short note, with the details on hover. */
function fovSource(short, long) { $('fovSrc').textContent = short; $('fovSrc').title = long; }
/**
 * Refines the FOV from the lens focal and the engine's phone sensor table (`lens_focal`).
 * The 35 mm-equivalent FOV set on load stays when the engine is unavailable, the camera is
 * not in the table, or the user has changed the FOV meanwhile.
 */
function lensFov(photo) {
  const fov0 = S.hfov;
  call('lens_focal', { width: photo.W, height: photo.H, ...photo.exif.lens }).then((r) => {
    if (!r || r.source !== 'table' || S.photo !== photo || S.hfov !== fov0) return;
    S.hfov = clamp(r.hfov_deg, 10, 120);
    $('fovNum').value = S.hfov.toFixed(1);
    const zoom = r.lens.zoom > 1 ? `, ${r.lens.zoom}× digital zoom` : '';
    fovSource('from the lens', `From the ${r.lens.model} ${r.lens.camera} camera's lens (${photo.exif.lens.focal_mm ?? '?'} mm on a ${r.lens.sensor_width_mm} mm wide sensor${zoom}).`);
    if (S.prior) map?.updatePrior({ hfov: S.hfov });
  }).catch(() => { /* keep the 35 mm-equivalent FOV */ });
}
/** Tracks a clip frame by frame in the engine, and opens its middle frame as the photo. */
async function onClip(file, still) {
  const seq = ++openSeq, stale = () => seq !== openSeq;
  notify('Reading clip…', 'info');
  let clip = null;
  try {
    const video = await openClip(file), n = video.samples.length;
    if (stale()) return;
    await call('clip_start');
    await decodeClip(video, {
      onPicture: async (canvas) => {
        const photo = photoOf(canvas);
        const [exif, extras] = still
          ? await Promise.all([readExif(still, photo.W, photo.H), readStillExtras(still, photo.W, photo.H)])
          : [await readExif(null, photo.W, photo.H), { down: null, gpsAge: null }];
        if (stale()) throw new Error('stopped');
        if (!exif.gps && video.gps) { exif.gps = { lon: video.gps.lon, lat: video.gps.lat }; exif.alt = video.gps.alt; }
        clip = { duration: video.duration, frames: n, tracked: false, focal: null, gps: exif.gps, ...extras };
        showPhoto({ ...photo, exif }, clip);
        if (!exif.hfov) {
          S.hfov = hfovFrom35mm(26, photo.W, photo.H, 4032, 3024); $('fovNum').value = S.hfov.toFixed(1);
          fovSource('a guess', 'As for a phone\'s main camera (26 mm equivalent). Open the clip together with its still photo to read the lens, or set the angle.');
          syncUI();
        }
      },
      onFrame: async ({ index, width, height, grey }) => {
        if (stale()) throw new Error('stopped');
        await call('clip_frame', { width, height, grey: grey.buffer }, { transfer: [grey.buffer] });
        if (stale()) return;
        const text = `Tracking frame ${index + 1} of ${n}…`;
        if (clip) $('clipInfo').textContent = text; else notify(text, 'info');
      },
    });
    if (stale()) return;
    clip.tracked = true;
    $('clipInfo').textContent = `${n} frames, ${video.duration.toFixed(1)} s`;
    syncUI();
  } catch (e) {
    if (stale()) return;
    $('clipInfo').textContent = 'not usable';
    notify(e.message, 'error');
  }
}
$('clipBtn').addEventListener('click', () => {
  const { clip, photo } = S;
  if (!clip?.tracked || !S.prior || S.solving) return;
  const speed = [Number($('speedMin').value), Number($('speedMax').value)];
  if (!(speed[0] > 0 && speed[1] > speed[0])) { notify('Give a speed range: two numbers above 0, the smaller first.', 'warn'); return; }
  solveFromMotion({
    what: 'clip',
    advice: 'Check the position, the view angle and the speed range.',
    solve: async () => {
      const focal = focalFor(S.hfov, photo.fullW);
      if (clip.focal !== focal) { clip.focal = null; await call('clip_solve', { focal_px: focal }); clip.focal = focal; }
    },
    register: (opts) => call('clip_register', {
      // The fix's age counts only while the start is still the fix.
      lon: S.prior.lon, lat: S.prior.lat, alt: S.alt, gps_age: atFix(clip.gps) ? clamp(Math.abs(clip.gpsAge ?? 0), 0, 60) : 0,
      radius: Number($('locMode').value) || null, duration: clip.duration, speed, gravity: clip.down,
    }, opts),
    scale: { name: 'Speed', unit: 'm/s', range: speed, of: (s) => s.speed_m_s },
  });
});
const focalFor = (hfov, width) => width / 2 / Math.tan((hfov * Math.PI) / 360);
/** Whether the starting position is still this GPS fix. */
const atFix = (gps) => !!gps && S.prior.lon === gps.lon && S.prior.lat === gps.lat;
/**
 * Runs a solve from motion and shows its camera. `what` names its input; `solve` works out the
 * camera's movement and `register` places it on the terrain; `scale` is the quantity whose
 * range sets the scene's scale; `costMax` is the highest cost of a solution to trust.
 */
async function solveFromMotion({ what, advice, solve, register, scale, costMax = Infinity }) {
  const { photo } = S, { W, H } = photo, t0 = performance.now(), prog = $('progress');
  cancelAll();
  S.solving = true; syncUI();
  prog.hidden = false; prog.textContent = 'Working out the camera\'s movement…';
  try {
    await solve();
    if (S.photo !== photo) return;
    prog.textContent = 'Matching the scene to the terrain…';
    const r = await register({ onProgress: (m) => { prog.textContent = m; } });
    if (S.photo !== photo) return;
    S.model = null;
    S.camera = { ...r.camera, width: W, height: H };
    S.tune = { yaw: 0, pitch: 0, roll: 0, fov: 0, alt: 0, e: 0, n: 0 };
    showMotionResult(r, what, scale, costMax, performance.now() - t0);
    map?.setSolved(S.camera); T3?.poseChanged(currentCamera());
    $('showModel').checked = true; hideUnusedSkyline(); T3?.refresh();
    scheduleRefresh({ render: true, project: true }, 0);
  } catch (e) {
    if (S.photo === photo) notify(`The ${what} could not be solved: ${e.message}. ${advice}`, 'error');
  } finally { S.solving = false; prog.hidden = true; syncUI(); }
}
function showMotionResult(r, what, { name, unit, range, of }, costMax, ms) {
  const c = S.camera, best = r.solutions[0], found = `${fmt(of(best), 0)} ${unit}`;
  fillKv($('resultKv'), [
    ['Position', `${c.lat.toFixed(5)}, ${c.lon.toFixed(5)}`],
    ['Altitude', `${fmt(c.alt, 0)} m`],
    ['Heading', `${fmt(c.yaw, 1)}°`],
    ['Pitch', `${fmt(c.pitch, 1)}°`],
    ['Roll', `${fmt(c.roll, 1)}°`],
    ['FOV', `${fmt(c.hfov_deg, 1)}°`],
    [name, found],
    ['From the start', `${fmt(best.offset_from_prior_m, 0)} m`],
    ['Time', `${(ms / 1000).toFixed(1)} s`],
  ]);
  buildTune();
  // At an end of the range the scale was held by the range, not found from the terrain.
  const atEnd = of(best) < range[0] * 1.02 || of(best) > range[1] * 0.98;
  const rival = r.solutions.find((s) => Math.abs(wrap180(s.yaw - best.yaw)) > 15 && s.cost < 1.3 * best.cost);
  const poor = best.cost > costMax, low = atEnd || poor || !!rival;
  notify(rival ? `Low confidence: heading ${fmt(rival.yaw, 0)}° fits almost as well as ${fmt(best.yaw, 0)}°. Check the overlay, the view angle and the position.`
    : poor ? 'Low confidence: the scene fits the terrain poorly. Check the overlay, the view angle and the position.'
    : atEnd ? `Low confidence: the solution's ${name.toLowerCase()} (${found}) is at the end of the range. Check the overlay, or widen the range and solve again.` : '', 'warn');
  S.result = { low, text: `${low ? 'Low confidence' : `Solved from the ${what}`} · ${found} · heading ${fmt(c.yaw, 0)}°` };
  syncUI();
}

// ---------- a second photo ----------
/** Longest side (px) at which the photos are matched (the engine's pair::MATCH_SIZE). */
const MATCH_SIZE = 1600;
/** Taken as the error (m) of a place set by hand. */
const PLACED_ERROR = 100;
/** A pair's registration cost from which it is not to be trusted: right ones were below 66. */
const PAIR_COST_MAX = 70;

/** Finds the features of the open photo and of this one, for a solve from both. */
async function onSecondPhoto(file) {
  const { photo } = S;
  if (!file || !photo || S.clip || S.solving) return;
  const pair = { ready: false, focal: null }, stale = () => S.photo !== photo || S.pair !== pair;
  S.pair = pair; $('pairInfo').textContent = 'reading…'; syncUI();
  try {
    const other = await loadPhoto(file);
    if (stale()) return;
    $('pairInfo').textContent = 'finding features…';
    const extras = await Promise.all([photo, other].map((p) => readStillExtras(p.file, p.W, p.H)));
    if (stale()) return;
    await call('pair_start');
    const sizes = [];
    for (const p of [photo, other]) {
      const { width, height, grey } = greyAt(p, MATCH_SIZE);
      sizes.push([width, height]);
      await call('pair_photo', { width, height, grey: grey.buffer }, { transfer: [grey.buffer] });
      if (stale()) return;
    }
    other.full.close?.(); // a large bitmap that is not needed again
    const lens = await call('lens_focal', { width: other.W, height: other.H, ...other.exif.lens }).catch(() => null);
    if (stale()) return;
    Object.assign(pair, { ready: true, sizes, extras, exif: [photo.exif, other.exif], hfov: lens?.hfov_deg ?? other.exif.hfov ?? null });
    const thumb = $('pairThumb');
    thumb.width = other.W; thumb.height = other.H; thumb.getContext('2d').drawImage(other.work, 0, 0);
    const track = pair.track = gpsTrack(pair.exif, pair.extras);
    $('distMin').value = track ? track.range[0] : ''; $('distMax').value = track ? track.range[1] : '';
    $('distHint').textContent = track
      ? `Between the places where the photos were taken: ${fmt(track.metres, 0)} m by their GPS, ${track.limit ? `but the time between them allows ${fmt(track.limit, 0)} m at most` : `give or take ${fmt(track.error, 0)} m`}. It sets the scale of the scene.`
      : 'Between the places where the photos were taken; it sets the scale of the scene. The photos do not both have GPS, so give a range.';
    $('pairInfo').textContent = file.name;
  } catch (e) {
    if (stale()) return;
    S.pair = null; $('pairInfo').textContent = '';
    notify(`The second photo could not be used: ${e.message}`, 'error');
  }
  syncUI();
}
/** Each photo's focal length (px) at the size it was matched at. */
function pairFocals({ exif: [a, b], sizes: [[wa, ha], [wb, hb]], hfov }) {
  const fa = focalFor(S.hfov, wa);
  // The same lens: also when the view angle was set by hand.
  const same = ['lens_model', 'focal_mm', 'f35', 'digital_zoom'].every((k) => a.lens[k] === b.lens[k]);
  return [fa, same || !hfov ? (fa * Math.max(wb, hb)) / Math.max(wa, ha) : focalFor(hfov, wb)];
}
$('pairInput').addEventListener('change', (e) => { onSecondPhoto(e.target.files[0]); e.target.value = ''; });
$('pairBtn').addEventListener('click', () => {
  const { pair } = S;
  if (!pair?.ready || !S.prior || S.solving) return;
  const distance = [Number($('distMin').value), Number($('distMax').value)];
  if (!(distance[0] > 0 && distance[1] > distance[0])) { notify('Give a range for the distance between the photos: two numbers above 0, the smaller first.', 'warn'); return; }
  solveFromMotion({
    what: 'photo pair',
    advice: 'Check that both photos show the same scene from different places, and check the position, the view angle and the distance.',
    solve: async () => {
      const focal = pairFocals(pair);
      if (String(pair.focal) !== String(focal)) { pair.focal = null; await call('pair_solve', { focal_px: focal }); pair.focal = focal; }
    },
    register: (opts) => {
      const { track, extras, exif: [a] } = pair, { lon, lat } = S.prior;
      // The way to the second photo counts from the start, wherever that was moved to; one
      // that GPS cannot tell from none gives no direction.
      const known = !!track?.known;
      const [east, north] = track?.step ?? [0, 0];
      return call('pair_register', {
        lon, lat, alt: S.alt, altitude: $('altMode').value,
        // The search reaches four times this far.
        accuracy: Math.max(atFix(a.gps) ? fixError(extras[0]) : PLACED_ERROR, Number($('locMode').value) / 4),
        second: known ? offsetEN(lon, lat, east, north) : null,
        direction_accuracy: known ? (Math.atan(track.error / track.metres) * 180) / Math.PI : 0,
        distance, gravity: extras.map((x) => x.down),
      }, opts);
    },
    scale: { name: 'Distance', unit: 'm', range: distance, of: (s) => s.baseline_m },
    costMax: PAIR_COST_MAX,
  });
});
// Cleared after use, so that the same file can be opened again.
for (const id of ['fileInput', 'clipInput']) $(id).addEventListener('change', (e) => { onFiles(e.target.files); e.target.value = ''; });
let dragDepth = 0;
addEventListener('dragenter', (e) => { e.preventDefault(); dragDepth++; document.body.classList.add('dragging'); });
addEventListener('dragleave', () => { if (--dragDepth <= 0) { dragDepth = 0; document.body.classList.remove('dragging'); } });
addEventListener('dragover', (e) => e.preventDefault());
addEventListener('drop', (e) => {
  e.preventDefault(); dragDepth = 0; document.body.classList.remove('dragging');
  onFiles(e.dataTransfer?.files);
});

// ---------- detect ----------
let detectSeq = 0;
/** Detects the skyline: fresh (clears hints and erased columns), or with the current hints. */
async function runDetect(withHints) {
  if (!S.photo) { notify('Choose a photo first.', 'warn'); return; }
  const seq = ++detectSeq, btn = $('detectBtn'); busy(btn, true);
  $('skyInfo').textContent = '';
  $('progress').hidden = false; $('progress').textContent = withHints ? 'Re-detecting with your guide…' : 'Detecting skyline…';
  try {
    const { W, H, work } = S.photo;
    if (!withHints || !S.hints) { S.hints = new Array(W).fill(null); S.erased = new Uint8Array(W); }
    const hints = withHints ? S.hints.map((y) => (y == null ? null : Math.round(y * 10) / 10)) : undefined;
    const img = work.getContext('2d').getImageData(0, 0, W, H);
    const r = await call('detect', { width: W, height: H, rgba: img.data.buffer, hints }, { transfer: [img.data.buffer], onProgress: (m) => { $('progress').textContent = m; } });
    if (seq !== detectSeq) return; // a newer stroke started another detection
    if (!withHints) S.raw = r.rows;
    S.skyUncertain = !withHints && !!r.uncertain;
    S.rows = r.rows.map((y, i) => (S.erased[i] ? null : y));
    const n = S.rows.filter((v) => v != null).length;
    $('skyInfo').textContent = `${Math.round((100 * n) / W)}% of the width${r.uncertain ? ', uncertain' : ''}`;
    if (withHints) notify('');
    else if (r.uncertain) notify('The skyline looks uncertain (haze or cloud). Use "Redraw part" to stroke roughly along the real skyline, and erase where it is not visible.', 'warn');
    else if (n < W * 0.2) notify('Little skyline was found. Use "Redraw part" to stroke along it, or try a photo with a clearer horizon.', 'warn');
    syncUI();
    paint();
  } catch (e) {
    notify(`Skyline detection failed: ${e.message}`, 'error');
  } finally {
    if (seq === detectSeq) { busy(btn, false); $('progress').hidden = true; }
  }
}
$('detectBtn').addEventListener('click', () => runDetect(false));

// ---------- control points ----------
/** The pending photo pixel gets its world point (from a map or 3D-view click) with its σ (m) from the click's scale. */
function finishControl(lon, lat, sigmaM) {
  if (!S.pending) return;
  S.control.push({ px: S.pending, lon, lat, sigmaM }); S.pending = null;
  setMapMode('view'); notify('');
  syncControls();
}
function syncControls() {
  const ol = $('ctrlList'); ol.replaceChildren();
  S.control.forEach((c, i) => {
    const li = document.createElement('li');
    li.append(`${c.lat.toFixed(4)}, ${c.lon.toFixed(4)}${c.sigmaM ? ` ±${fmt(c.sigmaM, 0)} m` : ''} `);
    const b = document.createElement('button');
    b.type = 'button'; b.className = 'btn small'; b.textContent = 'Delete'; b.setAttribute('aria-label', `Delete control point ${i + 1}`);
    b.addEventListener('click', () => { S.control.splice(i, 1); syncControls(); });
    li.append(b); ol.append(li);
  });
  const rl = $('ridgeList'); rl.replaceChildren();
  S.ridgeHints.forEach((h, i) => {
    const li = document.createElement('li');
    li.append(`Ridge R${i + 1}, ${fmtDist(h.dist_m)} away `);
    const b = document.createElement('button');
    b.type = 'button'; b.className = 'btn small'; b.textContent = 'Delete'; b.setAttribute('aria-label', `Delete ridge R${i + 1}`);
    b.addEventListener('click', () => { S.ridgeHints.splice(i, 1); syncControls(); });
    li.append(b); rl.append(li);
  });
  map?.setControls(S.control);
  syncUI(); paint();
}
$('ridgeAdd').addEventListener('click', () => {
  toggleMode('photoMode', 'ridge');
  $('showModel').checked = true;
});
$('ctrlAdd').addEventListener('click', () => { if (S.pending) cancelAll(); else toggleMode('photoMode', 'ctrl-photo'); });

// ---------- solve ----------
const controlArgs = () => S.control.map((c) => ({ px: c.px, lon: c.lon, lat: c.lat, alt: null, map_sigma_m: c.sigmaM || 0 }));
/** Ridge hints and the pose their ridges are shown at (where the solve pairs them first). */
function ridgeArgs() {
  const cam = currentCamera();
  if (!S.ridgeHints.length || !cam) return {};
  const { W, H } = S.photo;
  return {
    ridges: S.ridgeHints.map((h) => ({ ridge: h.ridge, stroke: h.stroke })),
    ridge_camera: { lon: cam.lon, lat: cam.lat, alt: cam.alt, yaw: cam.yaw, pitch: cam.pitch, roll: cam.roll, hfov_deg: cam.hfov_deg, width: W, height: H },
  };
}
/** Every fourth column of the skyline; a column's middle is half a pixel from its left edge. */
function skylinePoints() {
  const pts = [];
  for (let x = 0; x < S.rows.length; x += 4) if (S.rows[x] != null) pts.push([x + 0.5, S.rows[x]]);
  return pts;
}

$('solveBtn').addEventListener('click', async () => {
  if (!S.prior || !S.rows || S.solving) return;
  cancelAll(); restoreSkyline();
  const skyline = skylinePoints();
  if (skyline.length < 20 && S.control.length < 3 && !S.ridgeHints.length) {
    notify('There is too little skyline left to solve. Re-detect or restore erased columns.', 'warn'); return;
  }
  const { W, H } = S.photo, photo = S.photo;
  S.solving = true; syncUI();
  const prior = {
    lon: S.prior.lon, lat: S.prior.lat, alt: S.alt, yaw: S.yawUnknown ? null : S.yaw,
    pitch: 0, roll: 0, hfov_deg: S.hfov, width: W, height: H,
  };
  const prog = $('progress'); prog.hidden = false;
  const radius = Number($('locMode').value);
  prog.textContent = radius ? 'Searching the camera location (this takes a while)…' : $('altMode').value === 'search' ? 'Searching the camera height (this takes a while)…' : 'Starting solve…';
  try {
    const r = await call('solve', {
      prior, skyline, gps: S.gps,
      control: controlArgs(), ...ridgeArgs(),
      yaw_search_deg: S.yawUnknown ? 180 : Number($('searchRange').value),
      altitude: $('altMode').value, location_radius_m: radius,
    }, { onProgress: (m) => { prog.textContent = m; } });
    if (S.photo !== photo) return; // another photo was opened meanwhile
    S.model = null; // drawn from the old pose; the refresh below brings the new one
    S.camera = { ...r.camera, width: W, height: H };
    S.tune = { yaw: 0, pitch: 0, roll: 0, fov: 0, alt: 0, e: 0, n: 0 };
    showResult(r);
    map?.setSolved(S.camera); T3?.poseChanged(currentCamera());
    $('showModel').checked = true; T3?.refresh();
    scheduleRefresh({ render: true, project: true }, 0);
  } catch (e) {
    const msg = String(e.message || e);
    if (/coverage|outside|elevation|dem|tile/i.test(msg)) {
      notify(`No terrain data for this location (${msg}). Move the camera marker to an area covered by the terrain data.`, 'error');
    } else {
      notify(`Alignment failed: ${msg}. Try correcting the camera position, setting the heading, erasing trees and clouds from the skyline, or adding control points.`, 'error');
    }
  } finally { S.solving = false; prog.hidden = true; syncUI(); }
});

function showResult(r) {
  const c = S.camera;
  fillKv($('resultKv'), [
    ['Position', `${c.lat.toFixed(5)}, ${c.lon.toFixed(5)}`],
    ['Altitude', `${fmt(c.alt, 0)} m`],
    ...(r.location_searched ? [['Moved', `${fmt(r.moved_m, 0)} m from the start (searched)`]] : []),
    ['Above ground', r.agl_m == null ? '-' : `${fmt(r.agl_m, 0)} m${r.height_searched ? ' (searched)' : ''}`],
    ['Heading', `${fmt(c.yaw, 1)}°`],
    ['Pitch', `${fmt(c.pitch, 1)}°`],
    ['Roll', `${fmt(c.roll, 1)}°`],
    ['FOV', `${fmt(c.hfov_deg, 1)}°`],
    ['Misfit', `${fmt(r.misfit_px, 1)} px`],
    ...(r.extra_map_sigma_m > 0 ? [['Map error', `about ${fmt(r.extra_map_sigma_m, 0)} m beyond the clicks (from the points' misfits)`]] : []),
    ...(r.ridge_fits?.hints || []).map((h, i) => [`Ridge R${i + 1}`, h.paired ? `${fmt(h.rms_px, 1)} px off, over ${h.paired} of ${h.samples} samples` : 'not under its stroke']),
    // inliers: control points kept when there are any, else the skyline points the engine used (it subsamples).
    [S.control.length ? 'Control points kept' : 'Skyline points used', r.inliers == null ? '-' : S.control.length ? `${r.inliers} / ${S.control.length}` : String(r.inliers)],
    ['Time', r.ms != null ? `${(r.ms / 1000).toFixed(1)} s solving, ${((r.fetch_ms || 0) / 1000).toFixed(1)} s fetching terrain` : '-'],
  ]);
  buildTune();
  let low = true;
  const frac = r.inliers == null || !S.control.length ? 1 : r.inliers / S.control.length;
  // A point missed by many times the error its click and map σ allow: the pose (often a
  // wrong place found by the search) disagrees with it, or the point itself is wrong.
  // px is null when the point is behind the camera.
  const bad = (r.point_misfits || []).map((m, i) => ({ ...m, i })).filter(m => m.px == null || (m.px > 5 * m.sigma_px && m.px > 10));
  // A ridge that does not reach its stroke at the solution: usually the wrong ridgeline was dragged.
  const badRidges = (r.ridge_fits?.hints || []).map((h, i) => ({ ...h, i })).filter(h => h.paired < 3 || h.rms_px > 25);
  if (badRidges.length) {
    notify(`Low confidence: ridge ${badRidges.map(h => `R${h.i + 1}`).join(', ')} does not fit the edge you traced. It may be a different ridge: delete it and solve again, or match another line.`, 'warn');
  } else if (r.ridge_fits && !r.ridge_fits.converged) {
    notify('Low confidence: the ridge pairing did not settle; this is the best pose it passed through. Check the overlay, then solve again from here or add another ridge.', 'warn');
  } else if (bad.length) {
    const list = bad.map(m => `point ${m.i + 1} by ${m.px == null ? 'a lot (it is behind the camera)' : `${fmt(m.px, 0)} px`}, against a σ of ${fmt(m.sigma_px, 0)} px`).join('; ');
    notify(`Low confidence: the solution misses ${list}. The search may have found the wrong place, or the point's map location or pixel is off. Check the points, narrow the search radius, or add a point further away.`, 'warn');
  } else if (r.misfit_px > 8 || frac < 0.5) {
    notify(`Low confidence: the model skyline only loosely matches (misfit ${fmt(r.misfit_px, 1)} px${S.control.length ? `, ${r.inliers} of ${S.control.length} control points kept` : ''}). Check the overlay, fix the skyline or location and solve again, or adjust it by hand.`, 'warn');
  } else {
    low = false; notify('');
  }
  S.result = { low, text: `${low ? 'Low confidence' : 'Solved'} · ${S.control.length ? 'points' : 'misfit'} ${fmt(r.misfit_px, 1)} px${S.control.length ? ' off' : ''} · heading ${fmt(c.yaw, 0)}°` };
  syncUI();
}

// ---------- fine-tune & refresh ----------
// The pose is the solved (or manual starting) camera S.camera plus the offsets in S.tune; east/north are metres.
function currentCamera() {
  const c = S.camera; if (!c) return null;
  const t = S.tune, [lon, lat] = t.e || t.n ? offsetEN(c.lon, c.lat, t.e || 0, t.n || 0) : [c.lon, c.lat];
  return { ...c, lon, lat, yaw: wrap360(c.yaw + t.yaw), pitch: c.pitch + t.pitch, roll: c.roll + t.roll, hfov_deg: clamp(c.hfov_deg + t.fov, 5, 150), alt: c.alt + t.alt };
}
const tuneUI = {};
function buildTune() {
  const box = $('tune'); box.replaceChildren(); const c = S.camera;
  const abs = { yaw: c.yaw, pitch: c.pitch, roll: c.roll, fov: c.hfov_deg, alt: c.alt, e: 0, n: 0 };
  for (const t of TUNE) {
    const lab = document.createElement('label'); lab.textContent = t.label; lab.htmlFor = `tune-${t.k}`;
    const inp = document.createElement('input');
    Object.assign(inp, { type: 'range', id: `tune-${t.k}`, min: t.min, max: t.max, step: t.step, value: S.tune[t.k] ?? 0 });
    const num = document.createElement('input'), unit = document.createElement('span');
    Object.assign(num, { type: 'number', step: t.step }); num.setAttribute('aria-label', `${t.label}, exact value`);
    unit.textContent = t.unit.trim();
    const show = () => { if (document.activeElement !== num) num.value = (abs[t.k] + (S.tune[t.k] ?? 0)).toFixed(['alt', 'e', 'n'].includes(t.k) ? 0 : 1); };
    show();
    inp.addEventListener('input', () => { S.tune[t.k] = Number(inp.value); show(); poseUpdated(true); });
    num.addEventListener('input', () => {
      const v = parseFloat(num.value); if (!Number.isFinite(v)) return;
      S.tune[t.k] = t.k === 'yaw' || t.k === 'roll' ? wrap180(v - abs[t.k]) : v - abs[t.k];
      syncTune(); poseUpdated(true);
    });
    tuneUI[t.k] = { inp, show, t };
    box.append(lab, inp, num, unit);
  }
  $('tuneReset').textContent = c.manual ? 'Reset to start' : 'Reset to solved';
}
// Show the tune offsets in the sliders (widening a range when a gesture went past it).
function syncTune() {
  for (const { inp, show, t } of Object.values(tuneUI)) {
    const v = S.tune[t.k] ?? 0;
    inp.min = Math.min(t.min, Math.floor(v)); inp.max = Math.max(t.max, Math.ceil(v)); inp.value = v; show();
  }
}
let aglTimer = 0, aglTok = 0;
/** The camera's height over the engine's DEM (the one solving and picking use), while adjusting by hand. */
function updateAgl() {
  clearTimeout(aglTimer);
  const tok = ++aglTok;
  aglTimer = setTimeout(async () => {
    const cam = currentCamera(); if (!cam || !S.poseMode) return;
    const g = await call('elevation', { lon: cam.lon, lat: cam.lat }).then((r) => r.elev).catch(() => null);
    if (tok === aglTok) $('t3dAgl').textContent = g == null ? '' : `${(cam.alt - g).toFixed(1)} m above ground`;
  }, 200);
}
// Everything that follows the pose: map cone, 3D view, and (debounced) the engine's model lines.
function poseUpdated(final) {
  const cam = currentCamera();
  map?.setSolved(cam);
  T3?.poseChanged(cam);
  S.posing = !final;
  if (final) { syncPriorFromPose(cam); syncUI(); updateAgl(); paint(); }
  scheduleRefresh({ render: true, project: true });
}
/** Set the pose from a full Camera JSON (gestures, keys, the 3D panel). */
function setPose(cam, final = true) {
  const b = S.camera; if (!b) return;
  const [e, n] = enOffset(b.lon, b.lat, cam.lon, cam.lat);
  Object.assign(S.tune, {
    yaw: wrap180(cam.yaw - b.yaw), pitch: cam.pitch - b.pitch, roll: wrap180(cam.roll - b.roll),
    fov: cam.hfov_deg - b.hfov_deg, alt: cam.alt - b.alt, e, n,
  });
  syncTune();
  poseUpdated(final);
}
// The prior (marker, heading, FOV, altitude) follows the pose, so "Solve camera" starts from what the user aligned.
function syncPriorFromPose(c) {
  if (!S.prior || !c) return;
  Object.assign(S.prior, { lon: c.lon, lat: c.lat });
  S.yaw = c.yaw; S.yawUnknown = false; S.hfov = c.hfov_deg; S.alt = c.alt;
  map?.setPrior(priorForMap());
  syncLocation(false);
}
/** Manual alignment with no solve yet: start from the prior (GPS and heading). */
async function ensureCamera() {
  if (S.camera) return true;
  if (!S.prior || !S.photo) return false;
  let ground = null;
  try { ground = (await call('elevation', { lon: S.prior.lon, lat: S.prior.lat })).elev; } catch { /* no terrain yet */ }
  let alt = S.alt;
  // A GPS altitude can be off by tens of metres; one below the ground would put the camera inside the terrain.
  const buried = alt != null && ground != null && alt < ground + 1.6;
  if (alt == null || buried) alt = (ground ?? 0) + 1.6;
  if (S.camera) return true;
  if (buried) notify(`The photo's GPS altitude (${fmt(S.alt, 0)} m) is below the ground here, so the camera starts at eye height.`, 'info', 6000);
  const { W, H } = S.photo;
  S.camera = { lon: S.prior.lon, lat: S.prior.lat, alt, yaw: S.yawUnknown ? 0 : S.yaw, pitch: 0, roll: 0, hfov_deg: S.hfov, width: W, height: H, manual: true };
  S.tune = { yaw: 0, pitch: 0, roll: 0, fov: 0, alt: 0, e: 0, n: 0 };
  fillKv($('resultKv'), [['Pose', 'manual, from the GPS position and heading'], ['Altitude', `${fmt(alt, 0)} m`], ['Heading', S.yawUnknown ? 'unknown (north)' : `${fmt(S.yaw, 1)}°`], ['FOV', `${fmt(S.hfov, 1)}°`]]);
  S.result = { low: false, text: 'Not solved: starting pose' };
  syncUI(); buildTune(); map?.setSolved(S.camera);
  scheduleRefresh({ render: true, project: true }, 0);
  if (S.yawUnknown) notify('No heading known: the view starts facing north. Use "Adjust by hand" and drag until it matches.', 'info', 8000);
  return true;
}
$('tuneReset').addEventListener('click', resetPose);
function resetPose() {
  S.tune = { yaw: 0, pitch: 0, roll: 0, fov: 0, alt: 0, e: 0, n: 0 };
  buildTune(); poseUpdated(true);
  scheduleRefresh({ render: true, project: true }, 0);
}
/** Re-run the solver with the current pose as the prior and a narrow search. */
async function resolveHere() {
  if (!S.camera || !S.rows || S.solving) return;
  const skyline = skylinePoints();
  if (skyline.length < 20 && S.control.length < 3 && !S.ridgeHints.length) { notify('There is too little skyline left to solve.', 'warn'); return; }
  cancelAll(); restoreSkyline();
  const cam = currentCamera(), { W, H } = S.photo, photo = S.photo;
  S.solving = true; syncUI();
  const prog = $('progress'); prog.hidden = false; prog.textContent = 'Refining from the current pose…';
  try {
    const r = await call('solve', {
      prior: { lon: cam.lon, lat: cam.lat, alt: cam.alt, yaw: cam.yaw, pitch: cam.pitch, roll: cam.roll, hfov_deg: cam.hfov_deg, width: W, height: H },
      skyline, control: controlArgs(), ...ridgeArgs(),
      yaw_search_deg: 5, pitch_search_deg: 5, altitude: 'ground',
      // Fewer points would search for the position away from the pose set by hand; ridge
      // hints are solved by the point solver.
      solver: S.control.length >= 3 || S.ridgeHints.length ? 'auto' : 'classic',
    }, { onProgress: (m) => { prog.textContent = m; } });
    if (S.photo !== photo) return;
    S.model = null;
    S.camera = { ...r.camera, width: W, height: H };
    S.tune = { yaw: 0, pitch: 0, roll: 0, fov: 0, alt: 0, e: 0, n: 0 };
    showResult(r);
    poseUpdated(true);
    scheduleRefresh({ render: true, project: true }, 0);
  } catch (e) { notify(`Refining failed: ${e.message}`, 'error'); }
  finally { S.solving = false; prog.hidden = true; syncUI(); }
}
$('resolveBtn').addEventListener('click', resolveHere);

// Debounced, coalescing refresh: at most one render/project in flight; the newest camera wins.
const R = { render: false, project: false, timer: null, promise: null };
function scheduleRefresh({ render = false, project = true } = {}, delay = 140) {
  R.render ||= render; R.project ||= project;
  clearTimeout(R.timer);
  R.timer = setTimeout(runRefresh, delay);
}
function runRefresh() {
  if (R.promise) return R.promise;
  const p = (async () => {
    await null; // always yield once so R.promise is set before the loop can finish
    try {
      while (R.render || R.project) {
        const cam = currentCamera();
        const doRender = R.render, doProject = R.project;
        R.render = R.project = false;
        if (!cam) break;
        if (doRender) { S.model = await call('render', { camera: cam }, { onProgress: engineProgress }); syncUI(); paint(); }
        if (doProject) {
          S.proj = S.features.features.length
            ? await call('project', { camera: cam, geojson: S.features, drape: true }, { onProgress: engineProgress })
            : { features: [] };
          paint();
        }
      }
    } catch (e) {
      notify(`Could not update the overlay: ${e.message}`, 'error', 6000);
    } finally { R.promise = null; engineProgress(null); }
  })();
  R.promise = p;
  return p;
}

// ---------- drawings ----------
function loadFeatures() {
  try {
    const fc = JSON.parse(localStorage.getItem(STORE_KEY));
    if (fc?.type === 'FeatureCollection' && Array.isArray(fc.features)) {
      fc.features = fc.features.filter((f) => f?.geometry && f.properties?.id);
      return fc;
    }
  } catch { /* ignore */ }
  return { type: 'FeatureCollection', features: [] };
}
function saveFeatures() {
  try { localStorage.setItem(STORE_KEY, JSON.stringify(S.features)); } catch { /* storage may be unavailable */ }
}
function featuresChanged() {
  saveFeatures();
  map?.setFeatures(S.features);
  const f = S.features.features, n = (t) => f.filter((x) => x.geometry.type === t).length;
  $('featCount').textContent = f.length
    ? `${f.length} feature${f.length > 1 ? 's' : ''} (${n('Point')} point, ${n('LineString')} line, ${n('Polygon')} polygon). Hover one to highlight it in both views.`
    : 'Draw on the map; it appears in the photo.';
  if (S.hover && !f.some((x) => x.properties.id === S.hover)) setHover(null);
  scheduleRefresh({ project: true }, 60);
}
function addFeature(feature) {
  const id = `f${Date.now().toString(36)}${Math.random().toString(36).slice(2, 6)}`;
  S.features.features.push({ ...feature, id, properties: { ...feature.properties, id } });
  featuresChanged();
}
function deleteFeature(id) {
  S.features.features = S.features.features.filter((f) => f.properties.id !== id);
  featuresChanged();
}
$('drawTools').addEventListener('click', (e) => {
  const b = e.target.closest('button'); if (!b) return;
  if (b.id === 'clearBtn') {
    if (S.features.features.length && confirm('Delete all drawings?')) { S.features.features = []; featuresChanged(); }
    return;
  }
  toggleMode('mapMode', b.dataset.tool);
});
$('finishBtn').addEventListener('click', () => (trace.pts ? trace.finish() : map?.finishDraft()));

/** Back to plain viewing: every tool off, unfinished strokes and points dropped. */
function cancelAll() {
  S.pending = null; S.photoMode = null; S.poseMode = false;
  eraserPos = null; ridgeHover = null; ridgePick = null; trace.clear();
  setMapMode('view'); notify(''); paint();
}
addEventListener('keydown', (e) => {
  if (/^(INPUT|SELECT|TEXTAREA)$/.test(document.activeElement?.tagName) && document.activeElement.type !== 'range') return;
  if (e.ctrlKey || e.metaKey || e.altKey || $('srcDialog').open) return;
  if (e.key === 'Escape') cancelAll();
  else if (e.key === 'Enter' && (S.mapMode === 'line' || S.mapMode === 'polygon')) map?.finishDraft();
  else if (e.key === 'Enter' && trace.canFinish) { e.preventDefault(); trace.finish(); }
  else if (e.key === 'Backspace') trace.undo();
  else if (e.key === 'm') $('mapBtn').click();
  else if (e.key === 't') $('terrBtn').click();
  else if (e.key === 'c') $('sideBtn').click();
  else if (e.key === '0') photoView.fit();
  else if (S.poseMode) return; // +/- change the view angle there
  else if (e.key === '+' || e.key === '=') photoView.zoomBy(1.25);
  else if (e.key === '-') photoView.zoomBy(1 / 1.25);
});

// ---------- export ----------
$('exportBtn').addEventListener('click', async () => {
  if (!S.photo) return;
  const btn = $('exportBtn'); busy(btn, true);
  try {
    clearTimeout(R.timer);
    if (S.camera) { scheduleRefresh({ project: true }, 0); await runRefresh(); }
    const full = $('exportFull').checked;
    const { W, H, fullW, fullH } = S.photo, w = full ? fullW : W, h = full ? fullH : H;
    const c = document.createElement('canvas'); c.width = w; c.height = h;
    const g = c.getContext('2d');
    g.drawImage(full ? S.photo.full : S.photo.work, 0, 0, w, h);
    paintOverlay(g, w / W, { W, H, proj: S.proj }, { showDrawings: true, forExport: true, unit: Math.max(1, w / 1000) });
    const fs = Math.max(11, Math.round(h * 0.018)), pad = Math.round(fs * 0.5);
    g.font = `${fs}px system-ui, sans-serif`; g.textBaseline = 'alphabetic';
    const text = 'Terrain © Mapterhorn', tw = g.measureText(text).width;
    g.fillStyle = 'rgba(0,0,0,0.55)'; g.fillRect(w - tw - pad * 3, h - fs - pad * 2, tw + pad * 3, fs + pad * 2);
    g.fillStyle = '#fff'; g.textAlign = 'right'; g.fillText(text, w - pad * 1.5, h - pad * 1.2);
    const blob = await new Promise((res) => c.toBlob(res, 'image/png'));
    if (!blob) throw new Error('the browser could not encode the image');
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob); a.download = 'monoplot.png'; document.body.append(a); a.click(); a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 10000);
  } catch (e) { notify(`Export failed: ${e.message}`, 'error'); } finally { busy(btn, false); }
});

// ---------- init ----------
S.features = loadFeatures();
map?.setFeatures(S.features);
featuresChanged();
try {
  T3 = initTerrainUI({
    S, $, notify, getCamera: currentCamera, ensureCamera, finishControl, photoView, terrView,
    wanted: () => !$('terrPane').hidden,
    unproject: (camera, px) => call('unproject', { camera, px }).then((r) => r.hit),
  });
} catch (e) { console.error('3D terrain view unavailable', e); }
setMapMode('view');
syncUI();
