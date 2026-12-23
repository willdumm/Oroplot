// MapLibre map: camera prior (marker, view-cone, heading handle), solved cone, drawing tools.
import { bearingTo, clickSigma, conePolygon, destination, metersPerPixel } from './geo.js';

const STYLE = 'https://tiles.openfreemap.org/styles/liberty';
const EMPTY = { type: 'FeatureCollection', features: [] };
const MAPTERHORN = '<a href="https://mapterhorn.com" target="_blank" rel="noopener">Terrain: Mapterhorn</a>';

const RASTER_ATTR = {
  satellite: 'Imagery &copy; <a href="https://www.esri.com" target="_blank" rel="noopener">Esri</a>, Maxar, Earthstar Geographics and the GIS User Community',
  topo: 'Map data &copy; <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a> contributors, SRTM | Map style &copy; <a href="https://opentopomap.org" target="_blank" rel="noopener">OpenTopoMap</a> (<a href="https://creativecommons.org/licenses/by-sa/3.0/" target="_blank" rel="noopener">CC-BY-SA</a>)',
};
/** Base layers: 'streets' is the vector style; the others are raster sources shown beneath the overlays. */
const BASES = [
  { id: 'streets', label: 'Streets' },
  { id: 'satellite', label: 'Satellite', tiles: ['https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}'], tileSize: 256, maxzoom: 19 },
  { id: 'topo', label: 'Topo', tiles: ['a', 'b', 'c'].map((s) => `https://${s}.tile.opentopomap.org/{z}/{x}/{y}.png`), tileSize: 256, maxzoom: 17 },
];
const BASE_KEY = 'monoplot.baseLayer';

function el(cls, html = '') {
  const d = document.createElement('div');
  d.className = cls; d.innerHTML = html;
  return d;
}

const CAM_SVG = '<svg viewBox="0 0 24 24" width="20" height="20" fill="none" stroke="#fff" stroke-width="2" stroke-linejoin="round"><path d="M3 8h4l2-3h6l2 3h4v11H3z"/><circle cx="12" cy="13" r="3.5"/></svg>';

export class MapView {
  #map; #h; #prior = null; #solved = null; #features = EMPTY; #hover = null;
  #mode = 'view'; #draft = []; #cursor = null; #ready = false; #queue = []; #errored = false;
  #camMarker; #handleMarker; #ctrlMarkers = []; #base = 'streets'; #vectorLayers = []; #baseBtns = new Map();

  constructor(container, handlers) {
    this.#h = handlers;
    const ml = window.maplibregl;
    this.#map = new ml.Map({
      container, style: STYLE, center: [8.0, 46.5], zoom: 5, attributionControl: false,
      dragRotate: false, pitchWithRotate: false, touchPitch: false,
    });
    const m = this.#map;
    m.touchZoomRotate.disableRotation();
    m.addControl(new ml.NavigationControl({ showCompass: false }), 'top-right');
    try { const b = localStorage.getItem(BASE_KEY); if (BASES.some((x) => x.id === b)) this.#base = b; } catch { /* storage unavailable */ }
    m.addControl(this.#switcher(), 'top-left');
    m.addControl(new ml.ScaleControl(), 'bottom-left');
    m.addControl(new ml.AttributionControl({ compact: true, customAttribution: [MAPTERHORN] }), 'bottom-right');

    this.#camMarker = new ml.Marker({ element: el('cam-marker', CAM_SVG), draggable: true });
    this.#handleMarker = new ml.Marker({ element: el('heading-handle'), draggable: true });
    this.#camMarker.on('drag', () => {
      const { lng, lat } = this.#camMarker.getLngLat();
      Object.assign(this.#prior, { lon: lng, lat });
      this.#refreshCones();
      this.#h.onCameraMove?.(lng, lat, false);
    });
    this.#camMarker.on('dragend', () => {
      const { lng, lat } = this.#camMarker.getLngLat();
      this.#h.onCameraMove?.(lng, lat, true);
    });
    this.#handleMarker.on('drag', () => {
      const p = this.#prior, ll = this.#handleMarker.getLngLat();
      p.yaw = bearingTo([p.lon, p.lat], [ll.lng, ll.lat]);
      this.#refreshCones(true);
      this.#h.onHeading?.(p.yaw, false);
    });
    this.#handleMarker.on('dragend', () => { this.#refreshCones(); this.#h.onHeading?.(this.#prior.yaw, true); });

    m.on('load', () => this.#onLoad());
    m.on('zoom', () => this.#refreshCones());
    m.on('resize', () => this.#refreshCones()); // their size follows the pane's
    m.on('error', (e) => {
      if (this.#errored || this.#ready) return;
      if (e?.error && !m.isStyleLoaded()) { this.#errored = true; this.#h.onError?.('The base map could not be loaded. Check your connection.'); }
    });
    m.on('click', (e) => this.#onClick(e));
    m.on('dblclick', (e) => { if (this.#drawing()) { e.preventDefault(); this.finishDraft(); } });
    m.on('mousemove', (e) => this.#onMove(e));
    m.on('mouseout', () => { if (!this.#drawing()) this.#h.onHover?.(null); });
  }

  #drawing() { return ['point', 'line', 'polygon'].includes(this.#mode); }
  #when(fn) { this.#ready ? fn() : this.#queue.push(fn); }

  #onLoad() {
    const m = this.#map;
    for (const id of ['drawings', 'draft', 'cone', 'solved', 'solvedpt']) m.addSource(id, { type: 'geojson', data: EMPTY });
    const col = '#ff3d81', hot = '#e6c800';
    const polyF = ['==', ['geometry-type'], 'Polygon'];
    const lineF = ['any', ['==', ['geometry-type'], 'LineString'], polyF];
    const ptF = ['==', ['geometry-type'], 'Point'];
    const add = (l) => m.addLayer(l);
    // Raster bases go beneath the whole vector style; the overlays below stay on top of everything.
    this.#vectorLayers = m.getStyle().layers.map(({ id, type, layout }) => ({ id, type, hidden: layout?.visibility === 'none' }));
    const bottom = this.#vectorLayers[0]?.id;
    for (const b of BASES.filter((x) => x.tiles)) {
      m.addSource(b.id, { type: 'raster', tiles: b.tiles, tileSize: b.tileSize, maxzoom: b.maxzoom, attribution: RASTER_ATTR[b.id] });
      m.addLayer({ id: `base-${b.id}`, type: 'raster', source: b.id, layout: { visibility: 'none' } }, bottom);
    }
    add({ id: 'cone-fill', type: 'fill', source: 'cone', paint: { 'fill-color': '#2f6fed', 'fill-opacity': 0.16 } });
    add({ id: 'cone-line', type: 'line', source: 'cone', paint: { 'line-color': '#2f6fed', 'line-width': 2, 'line-dasharray': [2, 2] } });
    add({ id: 'sol-fill', type: 'fill', source: 'solved', paint: { 'fill-color': '#1ea672', 'fill-opacity': 0.22 } });
    add({ id: 'sol-line', type: 'line', source: 'solved', paint: { 'line-color': '#1ea672', 'line-width': 2.5 } });
    add({ id: 'sol-pt', type: 'circle', source: 'solvedpt', paint: { 'circle-radius': 6, 'circle-color': '#1ea672', 'circle-stroke-color': '#fff', 'circle-stroke-width': 2 } });
    add({ id: 'drw-fill', type: 'fill', source: 'drawings', filter: polyF, paint: { 'fill-color': col, 'fill-opacity': 0.2 } });
    add({ id: 'drw-line', type: 'line', source: 'drawings', filter: lineF, paint: { 'line-color': col, 'line-width': 3 } });
    add({ id: 'drw-pt', type: 'circle', source: 'drawings', filter: ptF, paint: { 'circle-radius': 7, 'circle-color': col, 'circle-stroke-color': '#fff', 'circle-stroke-width': 2 } });
    const hl = ['==', ['get', 'id'], ''];
    add({ id: 'hl-fill', type: 'fill', source: 'drawings', filter: ['all', polyF, hl], paint: { 'fill-color': hot, 'fill-opacity': 0.3 } });
    add({ id: 'hl-line', type: 'line', source: 'drawings', filter: ['all', lineF, hl], paint: { 'line-color': hot, 'line-width': 5 } });
    add({ id: 'hl-pt', type: 'circle', source: 'drawings', filter: ['all', ptF, hl], paint: { 'circle-radius': 10, 'circle-color': hot, 'circle-stroke-color': '#fff', 'circle-stroke-width': 2 } });
    add({ id: 'draft-line', type: 'line', source: 'draft', filter: lineF, paint: { 'line-color': col, 'line-width': 2.5, 'line-dasharray': [2, 1.5] } });
    add({ id: 'draft-pt', type: 'circle', source: 'draft', filter: ptF, paint: { 'circle-radius': 5, 'circle-color': '#fff', 'circle-stroke-color': col, 'circle-stroke-width': 2 } });
    this.#ready = true;
    this.#applyBase();
    this.#queue.splice(0).forEach((f) => f());
  }

  // ---- base layers ----
  /** A small control with one toggle button per base layer. */
  #switcher() {
    const box = el('maplibregl-ctrl base-switch');
    box.setAttribute('role', 'group'); box.setAttribute('aria-label', 'Base map');
    for (const b of BASES) {
      const btn = document.createElement('button');
      btn.type = 'button'; btn.textContent = b.label;
      btn.addEventListener('click', () => this.setBase(b.id));
      this.#baseBtns.set(b.id, btn); box.appendChild(btn);
    }
    this.#syncBtns();
    return { onAdd: () => box, onRemove: () => box.remove() };
  }

  #syncBtns() { for (const [id, btn] of this.#baseBtns) btn.setAttribute('aria-pressed', String(id === this.#base)); }

  /** Show one base layer. Satellite keeps the vector labels on top; topo and satellite hide the vector fills. */
  #applyBase() {
    const m = this.#map, raster = this.#base !== 'streets';
    const vis = (id, on) => m.setLayoutProperty(id, 'visibility', on ? 'visible' : 'none');
    for (const b of BASES.filter((x) => x.tiles)) vis(`base-${b.id}`, b.id === this.#base);
    for (const { id, type, hidden } of this.#vectorLayers) vis(id, !hidden && (type === 'symbol' ? this.#base !== 'topo' : !raster));
  }

  get base() { return this.#base; }
  setBase(id) {
    if (!BASES.some((b) => b.id === id)) return;
    this.#base = id; this.#syncBtns();
    try { localStorage.setItem(BASE_KEY, id); } catch { /* storage unavailable */ }
    this.#when(() => this.#applyBase());
  }

  // ---- camera prior ----
  /** prior: {lon, lat, yaw|null, hfov} or null. */
  setPrior(p) {
    this.#prior = p ? { ...p } : null;
    if (!p) { this.#camMarker.remove(); this.#handleMarker.remove(); this.#when(() => this.#map.getSource('cone').setData(EMPTY)); return; }
    this.#camMarker.setLngLat([p.lon, p.lat]).addTo(this.#map);
    this.#when(() => this.#refreshCones());
  }
  updatePrior(p) { if (this.#prior) { Object.assign(this.#prior, p); this.#refreshCones(); } }

  #radius(frac = 1) {
    const m = this.#map, c = m.getContainer();
    const lat = this.#prior?.lat ?? m.getCenter().lat;
    return metersPerPixel(lat, m.getZoom()) * Math.min(c.clientWidth, c.clientHeight) * 0.3 * frac;
  }

  #refreshCones(dragging = false) {
    const p = this.#prior, m = this.#map;
    if (!this.#ready) return;
    if (p) {
      const r = this.#radius();
      m.getSource('cone').setData(conePolygon(p.lon, p.lat, p.yaw, p.hfov, r));
      if (!dragging) this.#handleMarker.setLngLat(destination(p.lon, p.lat, p.yaw ?? 0, r)).addTo(m);
      this.#handleMarker.getElement().classList.toggle('unknown', p.yaw == null);
    }
    const s = this.#solved;
    if (s) {
      m.getSource('solved').setData(conePolygon(s.lon, s.lat, s.yaw, s.hfov_deg, this.#radius(0.8)));
      m.getSource('solvedpt').setData({ type: 'Feature', properties: {}, geometry: { type: 'Point', coordinates: [s.lon, s.lat] } });
    } else { m.getSource('solved').setData(EMPTY); m.getSource('solvedpt').setData(EMPTY); }
  }

  setSolved(cam) { this.#solved = cam ? { ...cam } : null; this.#when(() => this.#refreshCones()); }
  flyTo(lon, lat, zoom = 11) { this.#map.flyTo({ center: [lon, lat], zoom: Math.max(this.#map.getZoom(), zoom), duration: 800 }); }

  // ---- drawings ----
  setFeatures(fc) { this.#features = fc; this.#when(() => this.#map.getSource('drawings').setData(fc)); }
  setHover(id) {
    this.#hover = id;
    this.#when(() => {
      for (const l of ['hl-fill', 'hl-line', 'hl-pt']) {
        const f = this.#map.getFilter(l);
        this.#map.setFilter(l, [f[0], f[1], ['==', ['get', 'id'], id ?? '']]);
      }
    });
  }

  setControls(list) {
    this.#ctrlMarkers.forEach((m) => m.remove());
    this.#ctrlMarkers = list.map((c, i) => new window.maplibregl.Marker({ element: el('ctrl-marker', String(i + 1)) }).setLngLat([c.lon, c.lat]).addTo(this.#map));
  }

  setMode(mode) {
    this.#mode = mode;
    this.cancelDraft();
    const c = this.#map.getCanvas();
    c.style.cursor = ['place', 'point', 'line', 'polygon', 'pick'].includes(mode) ? 'crosshair' : mode === 'delete' ? 'not-allowed' : '';
    mode === 'line' || mode === 'polygon' ? this.#map.doubleClickZoom.disable() : this.#map.doubleClickZoom.enable();
  }
  get mode() { return this.#mode; }

  #hit(point) {
    if (!this.#ready) return null;
    const r = 6;
    const hits = this.#map.queryRenderedFeatures([[point.x - r, point.y - r], [point.x + r, point.y + r]], { layers: ['drw-pt', 'drw-line', 'drw-fill'] });
    return hits.length ? hits[0].properties.id : null;
  }

  #onMove(e) {
    if (this.#drawing()) {
      if (this.#draft.length) { this.#cursor = [e.lngLat.lng, e.lngLat.lat]; this.#drawDraft(); }
      return;
    }
    const id = this.#hit(e.point);
    this.#map.getCanvas().style.cursor = this.#mode === 'delete' ? (id ? 'pointer' : 'not-allowed') : this.#mode === 'pick' ? 'crosshair' : id ? 'pointer' : '';
    if (id !== this.#hover) this.#h.onHover?.(id);
  }

  #onClick(e) {
    const ll = [e.lngLat.lng, e.lngLat.lat];
    switch (this.#mode) {
      case 'place': this.#h.onPlace?.(ll[0], ll[1]); break;
      case 'pick': this.#h.onPick?.(ll[0], ll[1], clickSigma(metersPerPixel(ll[1], this.#map.getZoom()))); break;
      case 'delete': { const id = this.#hit(e.point); if (id) this.#h.onDelete?.(id); break; }
      case 'point': this.#h.onDraw?.({ type: 'Feature', properties: {}, geometry: { type: 'Point', coordinates: ll } }); break;
      case 'line': case 'polygon': this.#draft.push(ll); this.#drawDraft(); break;
      default: break;
    }
  }

  #drawDraft() {
    const pts = [...this.#draft];
    const feats = pts.map((c) => ({ type: 'Feature', properties: {}, geometry: { type: 'Point', coordinates: c } }));
    const path = this.#cursor ? [...pts, this.#cursor] : pts;
    if (path.length > 1) {
      const loop = this.#mode === 'polygon' && path.length > 2 ? [...path, path[0]] : path;
      feats.push({ type: 'Feature', properties: {}, geometry: { type: 'LineString', coordinates: loop } });
    }
    this.#map.getSource('draft').setData({ type: 'FeatureCollection', features: feats });
    this.#h.onDraftChange?.(this.#draft.length);
  }

  finishDraft() {
    const d = this.#draft.filter((c, i, a) => !i || c[0] !== a[i - 1][0] || c[1] !== a[i - 1][1]);
    const min = this.#mode === 'polygon' ? 3 : 2;
    if (d.length >= min) {
      const geometry = this.#mode === 'polygon'
        ? { type: 'Polygon', coordinates: [[...d, d[0]]] }
        : { type: 'LineString', coordinates: d };
      this.#draft = []; this.#cursor = null; this.#drawDraft();
      this.#h.onDraw?.({ type: 'Feature', properties: {}, geometry });
    } else if (this.#draft.length) {
      this.#h.onError?.(`A ${this.#mode} needs at least ${min} points.`);
    }
  }
  cancelDraft() {
    this.#draft = []; this.#cursor = null;
    if (this.#ready) this.#drawDraft();
  }
}
