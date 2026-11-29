// Photo-panel UI for the 3D terrain view: toggle, display mode (overlay, side by side, 3D only), style, opacity,
// height, reset / re-solve, attribution, and the pose gestures. Owns the Terrain3D instance (created on demand, destroyed when not in use).
import { Terrain3D, STYLE_KINDS } from './terrain3d.js';
import { PoseControl } from './posecontrol.js';
import { clickSigma } from './geo.js';

function h(tag, props = {}, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(props)) {
    if (k === 'class') e.className = v; else if (k === 'text') e.textContent = v; else if (k === 'html') e.innerHTML = v;
    else e.setAttribute(k, v);
  }
  e.append(...kids);
  return e;
}

/**
 * api: { S, $, notify, busy, paint(), getCamera(), setCamera(cam, final), ensureCamera(): Promise<bool>,
 *        resetPose(), resolveHere(btn), setStep(n), finishControl(lon, lat, sigmaM), unproject(cam, px), elevation(lon, lat) }
 * Returns { syncVis, stepChanged, poseChanged, reset, linesCanvas }.
 */
export function initTerrainUI(api) {
  const { S, $, notify } = api;
  const stageInner = $('stageInner'), overlay = $('overlayCanvas'), stage = $('stage');
  const MODES = [{ id: 'overlay', label: 'Overlay' }, { id: 'split', label: 'Side by side' }, { id: 'only', label: '3D only' }];
  const MODE_KEY = 'terrapic.t3dMode', STACK_BELOW = 560; // stage width (px) under which the two panes stack
  let t3 = null, starting = false, styleKind = 'shaded', moveMode = false, aglTimer = 0, aglTok = 0, mode = 'overlay';
  try { const m = localStorage.getItem(MODE_KEY); if (MODES.some((x) => x.id === m)) mode = m; } catch { /* storage may be unavailable */ }

  // ---- DOM ----
  const toggle = h('input', { type: 'checkbox', id: 't3dOn' });
  $('showPhoto').closest('label').after(h('label', { class: 'check', title: 'Render the terrain model in 3D from the current pose' }, toggle, ' 3D terrain'));

  const modeBtns = MODES.map((k) => h('button', { type: 'button', class: 'btn small', 'data-mode': k.id, 'aria-pressed': String(k.id === mode), text: k.label }));
  const styleBtns = STYLE_KINDS.map((k) => h('button', { type: 'button', class: 'btn small', 'data-style': k.id, 'aria-pressed': String(k.id === styleKind), text: k.label }));
  const opacity = h('input', { type: 'range', id: 't3dOpacity', min: 0, max: 1, step: 0.05, value: 0.6, 'aria-label': 'Photo / terrain mix' });
  const alt = h('input', { type: 'number', id: 't3dAlt', step: 1, 'aria-label': 'Camera altitude in metres' });
  const agl = h('span', { class: 'hint', id: 't3dAgl' });
  const moveBtn = h('button', { type: 'button', class: 'btn small', id: 't3dMove', 'aria-pressed': 'false', title: 'Drag moves the camera instead of turning it (or hold Alt)', text: 'Move mode' });
  const resetBtn = h('button', { type: 'button', class: 'btn small', id: 't3dReset', text: 'Reset to solved' });
  const solveBtn = h('button', { type: 'button', class: 'btn small', id: 't3dResolve', title: 'Run the solver with this pose as the prior (heading and pitch within 5 degrees)', text: 'Re-solve from here' });
  const status = h('span', { class: 'hint', id: 't3dStatus' });
  const mix = h('label', { class: 'slim' }, 'Photo', opacity, 'Terrain');
  const bar = h('div', { class: 'panel-head sub t3d-bar', id: 't3dBar', hidden: '' },
    h('span', { class: 'seg', role: 'group', 'aria-label': 'Display mode' }, ...modeBtns),
    h('span', { class: 'seg', role: 'group', 'aria-label': '3D style' }, ...styleBtns),
    mix,
    moveBtn,
    h('label', { class: 'slim' }, 'Height', alt, ' m'), agl,
    resetBtn, solveBtn, status);
  const help = h('p', { class: 'hint t3d-help', id: 't3dHelp', hidden: '',
    text: 'Drag: turn the camera. Shift+drag or two-finger twist: roll. Alt+drag or Move mode: move the camera. Wheel or pinch: zoom. Arrows: nudge (Shift = fine, Alt = move), Q/E roll, PgUp/PgDn height.' });
  $('compareBar').after(bar, help);

  const host = h('div', { class: 't3d-host', id: 't3dHost', hidden: '' });
  const attrib = h('div', { class: 't3d-attrib', id: 't3dAttrib', hidden: '' });
  // Side by side: the 3D render moves into its own pane next to the photo; the lines canvas carries the gestures.
  const lines = h('canvas', { class: 't3d-lines', id: 't3dLines' });
  const pane = h('div', { class: 't3d-pane', id: 't3dPane', hidden: '' }, lines);
  overlay.before(host);
  stageInner.append(attrib);
  stage.append(pane);
  stage.tabIndex = 0;

  // ---- gestures ----
  const poseOpts = {
    getCamera: () => api.getCamera(),
    setCamera: (cam, final) => api.setCamera(cam, final),
    isActive: () => S.step === 3 && !!S.photo && !S.photoMode && !!api.getCamera(),
    size: () => ({ W: S.photo.W, H: S.photo.H }),
    mode: () => (moveMode ? 'move' : 'look'),
    deadZone: () => !!S.pending,
    keyTarget: stage,
  };
  const pc = new PoseControl(overlay, poseOpts);
  const pcPane = new PoseControl(lines, { ...poseOpts, keys: false });

  // ---- picking a control point's world point on the 3D view ----
  // Only where the 3D view is a surface apart from the photo: the pane (side by side) or the whole stage (3D only).
  // In overlay the click is the photo pick itself (same pixel, and the render comes from the pose being checked).
  const separate = () => !!t3 && (mode === 'split' || mode === 'only');
  /** `px`: photo pixel; `screenW`: CSS width of the clicked view (for the click's σ). */
  async function pickAt(px, screenW) {
    const cam = api.getCamera();
    if (!cam || !S.pending) return;
    try {
      const hit = await api.unproject(cam, px);
      if (!S.pending) return;
      if (!hit) { notify('That is sky: click the terrain.', 'info', 3000); return; }
      // A hit at the camera's own spot means the ray started inside the terrain (camera below the DEM).
      const dist = Math.hypot((hit.lon - cam.lon) * Math.cos(cam.lat * Math.PI / 180), hit.lat - cam.lat) * 111320;
      if (dist < 5) { notify('The camera is inside the terrain here: raise the height, then click again.', 'info', 4000); return; }
      // Across the view, a screen pixel spans the distance times its angle.
      api.finishControl(hit.lon, hit.lat, clickSigma((dist * cam.hfov_deg * Math.PI) / 180 / screenW));
    } catch (e) { notify(`Could not read the terrain there (${e.message}).`, 'warn', 5000); }
  }
  let down = null;
  const dragged = (e) => down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4; // a drag turns the camera, it does not pick
  const pickEvent = (e, el) => {
    const r = el.getBoundingClientRect();
    pickAt([((e.clientX - r.left) / r.width) * S.photo.W, ((e.clientY - r.top) / r.height) * S.photo.H], r.width);
  };
  for (const el of [lines, overlay]) el.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; }, true);
  lines.addEventListener('click', (e) => { if (S.pending && separate() && !dragged(e)) pickEvent(e, lines); });
  function syncPicking() { stage.classList.toggle('picking3d', !!S.pending && separate()); }

  // ---- lifecycle ----
  const wanted = () => toggle.checked && S.step === 3 && !!S.photo && !!S.prior;

  function setAttribution() {
    const kind = STYLE_KINDS.find((k) => k.id === styleKind);
    attrib.innerHTML = kind.attr.join(' · ');
  }

  async function create() {
    if (t3 || starting) return;
    starting = true;
    try {
      if (!(await api.ensureCamera())) { toggle.checked = false; return; }
      if (!wanted()) return;
      host.hidden = false; attrib.hidden = false; setAttribution();
      status.textContent = 'loading terrain…';
      t3 = new Terrain3D(host, {
        style: styleKind,
        onError: (m) => notify(m, 'warn', 6000),
        onIdle: () => { status.textContent = ''; updateAgl(); },
      });
      window.__t3d = t3; // debugging handle
      poseChanged(api.getCamera()); // also fills the height box
    } catch (e) {
      destroy(); toggle.checked = false;
      notify(`The 3D terrain view could not start (${e.message}). WebGL may be unavailable.`, 'error');
    } finally { starting = false; refresh(); }
  }
  function destroy() {
    if (t3) { try { t3.destroy(); } catch { /* already gone */ } t3 = null; }
    window.__t3d = null;
    host.hidden = true; attrib.hidden = true;
    host.replaceChildren();
  }

  function refresh() {
    const want = wanted();
    if (want && !t3) create();
    else if (!want && t3) destroy();
    bar.hidden = !want; help.hidden = !want;
    applyMode(want); syncPicking();
    const posing = S.step === 3 && !!S.photo && !S.photoMode && !!api.getCamera();
    stage.classList.toggle('posing', posing);
    syncVis();
  }

  /** Lay out the stage for the display mode: the host sits over the photo (overlay, 3D only) or in its own pane. */
  function applyMode(want = wanted()) {
    const split = want && mode === 'split';
    stage.classList.toggle('t3d-split', split);
    stage.classList.toggle('t3d-only', want && mode === 'only');
    stage.classList.toggle('t3d-stack', split && stage.clientWidth < STACK_BELOW);
    pane.hidden = !split;
    if (S.photo) pane.style.aspectRatio = `${S.photo.W} / ${S.photo.H}`;
    if (split) { if (host.parentNode !== pane) { pane.prepend(host); pane.append(attrib); } }
    else if (host.parentNode !== stageInner) { overlay.before(host); stageInner.append(attrib); }
    mix.hidden = mode !== 'overlay';
    syncPicking();
    syncVis();
    api.paint();
  }
  new ResizeObserver(() => { if (!pane.hidden) applyMode(); }).observe(stage);

  function syncVis() {
    const op = mode === 'overlay' ? Number(opacity.value) : 1, sw = mode === 'overlay' ? Number($('swipe').value) : 1;
    host.style.opacity = String(op);
    host.style.clipPath = sw < 1 ? `inset(0 ${((1 - sw) * 100).toFixed(1)}% 0 0)` : '';
    host.style.visibility = S.blinkOff ? 'hidden' : '';
  }

  function updateAgl() {
    clearTimeout(aglTimer);
    const tok = ++aglTok;
    aglTimer = setTimeout(async () => {
      const cam = api.getCamera();
      if (!t3 || !cam) { agl.textContent = ''; return; }
      // The engine's DEM (the one solving and picking use), not the coarser one this view draws.
      const g = await api.elevation(cam.lon, cam.lat).catch(() => null);
      if (tok !== aglTok) return;
      agl.textContent = g == null ? '' : `(${(cam.alt - g).toFixed(1)} m above ground)`;
    }, 200);
  }

  function poseChanged(cam) {
    if (!cam) return;
    t3?.setCamera(cam);
    if (document.activeElement !== alt) alt.value = cam.alt.toFixed(1);
    resetBtn.textContent = S.camera?.manual ? 'Reset to start' : 'Reset to solved';
    if (t3) updateAgl();
  }

  // ---- events ----
  toggle.addEventListener('change', () => {
    if (toggle.checked && S.step !== 3) {
      if (S.unlocked >= 3 && S.photo && S.prior) api.setStep(3);
      else { toggle.checked = false; notify('Choose a photo and set its location first.', 'info', 4000); return; }
    }
    refresh();
  });
  opacity.addEventListener('input', syncVis);
  modeBtns.forEach((b) => b.addEventListener('click', () => {
    mode = b.dataset.mode;
    modeBtns.forEach((x) => x.setAttribute('aria-pressed', String(x === b)));
    try { localStorage.setItem(MODE_KEY, mode); } catch { /* storage may be unavailable */ }
    applyMode();
  }));
  styleBtns.forEach((b) => b.addEventListener('click', () => {
    styleKind = b.dataset.style;
    styleBtns.forEach((x) => x.setAttribute('aria-pressed', String(x === b)));
    setAttribution(); t3?.setStyle(styleKind);
  }));
  moveBtn.addEventListener('click', () => {
    moveMode = !moveMode; moveBtn.setAttribute('aria-pressed', String(moveMode));
  });
  alt.addEventListener('input', () => {
    const v = parseFloat(alt.value), cam = api.getCamera();
    if (Number.isFinite(v) && cam) api.setCamera({ ...cam, alt: v }, true);
  });
  resetBtn.addEventListener('click', () => api.resetPose());
  solveBtn.addEventListener('click', () => api.resolveHere(solveBtn));
  $('swipe').addEventListener('input', syncVis);

  return {
    syncVis,
    /** The canvas over the 3D pane (side by side) for the page to paint the lines on, else null. */
    linesCanvas: () => (pane.hidden ? null : lines),
    syncPicking,
    /** 3D only: a click on the overlay (over the 3D view) while a point is pending; true when it was taken. */
    pickFromOverlay(e) {
      if (mode !== 'only' || !separate() || !S.photo) return false;
      if (!dragged(e)) pickEvent(e, overlay);
      return true;
    },
    stepChanged: refresh,
    poseChanged,
    /** The photo was replaced: drop the view and start over. */
    reset() { toggle.checked = false; destroy(); refresh(); },
  };
}
