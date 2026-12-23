// The 3D terrain view, drawn from the camera pose: in its own pane beside the photo, and optionally laid over the photo.
// Owns the Terrain3D instances (created on demand, destroyed when not shown) and picking of control points on the terrain pane.
import { Terrain3D, STYLE_KINDS } from './terrain3d.js';
import { clickSigma } from './geo.js';

/** One Terrain3D behind the canvases of a pane, following the pane's view zoom. */
class TerrainLayer {
  constructor(surface, view, attrib, { onError, onIdle }) {
    this.view = view; this.attrib = attrib; this.cb = { onError, onIdle }; this.t3 = null;
    this.clip = document.createElement('div'); this.clip.className = 't3d-clip'; this.clip.hidden = true;
    surface.querySelector('canvas:last-of-type').before(this.clip); // under the lines
  }
  start(style, cam) {
    if (this.t3) return;
    const host = document.createElement('div'); host.className = 't3d-host';
    this.clip.replaceChildren(host); this.clip.hidden = false;
    this.t3 = new Terrain3D(host, { style, ...this.cb });
    this.setStyle(style); this.layout(); this.t3.setCamera(cam);
  }
  stop() {
    try { this.t3?.destroy(); } catch { /* already gone */ }
    this.t3 = null; this.clip.hidden = true; this.clip.replaceChildren(); this.attrib.hidden = true;
  }
  setStyle(kind) {
    this.attrib.innerHTML = STYLE_KINDS.find((k) => k.id === kind).attr.join(' · '); this.attrib.hidden = false;
    if (this.t3.kind !== kind) this.t3.setStyle(kind);
  }
  /** Follow the view; `swipe` keeps only that share of the photo's width. */
  layout(swipe = 1) {
    const r = this.view.rect(); if (!r || !this.t3) return;
    const w = this.view.el.clientWidth, h = this.view.el.clientHeight, px = (v) => `${Math.max(0, v).toFixed(2)}px`;
    this.t3.setView(r, w, h);
    this.clip.style.clipPath = `inset(${px(r.top)} ${px(w - r.left - r.width * swipe)} ${px(h - r.top - r.height)} ${px(r.left)})`;
  }
}

/**
 * api: { S, $, notify, getCamera(), ensureCamera(): Promise<bool>, finishControl(lon, lat, sigmaM), unproject(cam, px),
 *        photoView, terrView: PaneView, wanted(): bool (the terrain pane is open) }
 */
export function initTerrainUI(api) {
  const { S, $, notify } = api, blend = $('t3dBlend'), styleSel = $('t3dStyle'), status = $('t3dStatus');
  for (const k of STYLE_KINDS) styleSel.append(new Option(k.label, k.id));
  const onError = (m) => notify(m, 'warn', 6000);
  const pane = new TerrainLayer($('terrSurface'), api.terrView, $('t3dAttrib'), { onError, onIdle: () => { status.textContent = ''; } });
  const over = new TerrainLayer($('stage'), api.photoView, $('blendAttrib'), { onError });
  const layers = [[pane, () => api.wanted()], [over, () => Number(blend.value) > 0]];
  let starting = false;

  /** Starts and stops the two layers to match what is asked for and whether there is a pose to draw from. */
  async function refresh() {
    const any = layers.some(([, want]) => want());
    if (any && !api.getCamera() && S.photo && S.prior) {
      if (starting) return;
      starting = true;
      try { await api.ensureCamera(); } finally { starting = false; }
    }
    const cam = api.getCamera();
    for (const [l, want] of layers) {
      if (!want() || !cam || !S.photo) { l.stop(); continue; }
      if (l.t3) continue;
      try {
        if (l === pane) status.textContent = 'loading terrain…';
        l.start(styleSel.value, cam);
      } catch (e) {
        l.stop(); notify(`The 3D terrain view could not start (${e.message}). WebGL may be unavailable.`, 'error');
      }
    }
    if (!cam && api.wanted()) status.textContent = S.photo ? 'Set the position first' : 'Open a photo first';
    window.__t3d = pane.t3; // debugging handle
    layout();
  }
  function layout() {
    pane.layout(); over.layout(Number($('swipe').value));
    over.clip.style.opacity = blend.value;
    over.clip.style.visibility = S.blinkOff ? 'hidden' : '';
  }
  blend.addEventListener('input', refresh);
  $('swipe').addEventListener('input', layout);
  styleSel.addEventListener('change', () => { for (const [l] of layers) if (l.t3) l.setStyle(styleSel.value); });

  // A control point's world point, picked on the terrain pane.
  $('t3dLines').addEventListener('click', async (e) => {
    const cam = api.getCamera();
    if (!cam || !S.pending || !pane.t3) return;
    const [x, y, k] = api.terrView.toWork(e);
    if (x < 0 || y < 0 || x > S.photo.W || y > S.photo.H) return;
    try {
      const hit = await api.unproject(cam, [x, y]);
      if (!S.pending) return;
      if (!hit) { notify('That is sky: click the terrain.', 'info', 3000); return; }
      // A hit at the camera's own spot means the ray started inside the terrain (camera below the DEM).
      const dist = Math.hypot((hit.lon - cam.lon) * Math.cos(cam.lat * Math.PI / 180), hit.lat - cam.lat) * 111320;
      if (dist < 5) { notify('The camera is inside the terrain here: raise its altitude, then click again.', 'info', 4000); return; }
      // Across the view, a screen pixel spans the distance times its angle.
      api.finishControl(hit.lon, hit.lat, clickSigma((dist * cam.hfov_deg * Math.PI) / 180 / (S.photo.W * k)));
    } catch (err) { notify(`Could not read the terrain there (${err.message}).`, 'warn', 5000); }
  });

  return {
    refresh, layout,
    poseChanged(cam) { for (const [l] of layers) l.t3?.setCamera(cam); },
    /** The photo was replaced: drop the views and start over from the new one's pose. */
    reset() { for (const [l] of layers) l.stop(); blend.value = 0; },
  };
}
