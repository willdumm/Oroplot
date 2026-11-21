// "Terrain sources" settings: ordered DEM source list, persisted in localStorage, applied via the worker.
const KEY = 'monoplot.sources.v1';
const $ = (id) => document.getElementById(id);

export const DEFAULT_SOURCES = () => [
  { name: 'Mapterhorn regional (high-res)', kind: 'mapterhorn-regional', encoding: 'terrarium', enabled: true },
  { name: 'Mapterhorn planet', kind: 'pmtiles-url', url: 'https://download.mapterhorn.com/planet.pmtiles', encoding: 'terrarium', enabled: true },
];

function load() {
  try {
    const v = JSON.parse(localStorage.getItem(KEY));
    if (Array.isArray(v) && v.length) return v.filter((s) => s && s.kind && s.name);
  } catch { /* ignore */ }
  return DEFAULT_SOURCES();
}

export class SourcesPanel {
  /** call(op,args) talks to the engine; onApplied() runs after sources were changed successfully. */
  constructor({ call, onApplied, notify }) {
    this.call = call; this.onApplied = onApplied; this.notify = notify;
    this.list = load();
    this.status = []; // parallel to this.list: {ok, error, min_zoom, max_zoom} | null
    this.dirty = false;
    this.#wire();
    this.#render();
  }

  /** Sources in worker format. Entries that cannot be used yet (file not re-selected) are skipped. */
  payload() {
    const idx = [], sources = [];
    this.list.forEach((s, i) => {
      if (s.kind === 'pmtiles-file' && !s.file) return;
      const { fileName, ...rest } = s;
      sources.push(rest); idx.push(i);
    });
    return { sources, idx };
  }

  #save() {
    try {
      localStorage.setItem(KEY, JSON.stringify(this.list.map(({ file, ...s }) => ({ ...s, fileName: file?.name ?? s.fileName }))));
    } catch { /* storage unavailable */ }
  }

  /** Feed a worker result ({sources:[...]}) back into the status column. */
  applyResult(result, idx) {
    this.status = this.list.map(() => null);
    const res = result?.sources || [];
    if (res.length === idx.length) res.forEach((r, k) => { this.status[idx[k]] = r; });
    else { let j = 0; idx.forEach((i) => { if (this.list[i].enabled && res[j]) this.status[i] = res[j++]; }); } // worker listed enabled sources only
    this.#render();
  }

  async init() { // used at start-up through app.js's own init request; here only for re-apply
    return this.apply();
  }

  async apply() {
    const { sources, idx } = this.payload();
    $('srcMsg').textContent = 'Applying…';
    try {
      const r = await this.call('set_sources', { sources });
      this.applyResult(r, idx);
      this.dirty = false;
      const bad = (r.sources || []).filter((s) => !s.ok).length;
      $('srcMsg').textContent = bad ? `${bad} source${bad > 1 ? 's' : ''} failed, see below.` : 'Applied.';
      this.onApplied?.(r);
    } catch (e) {
      $('srcMsg').textContent = `Could not apply: ${e.message}`;
    }
  }

  #changed() { this.dirty = true; this.#save(); this.#render(); $('srcMsg').textContent = 'Not applied yet.'; }

  #wire() {
    $('srcBtn').addEventListener('click', () => $('srcDialog').showModal());
    $('srcApply').addEventListener('click', () => this.apply());
    $('srcReset').addEventListener('click', () => { this.list = DEFAULT_SOURCES(); this.status = []; this.#changed(); this.apply(); });
    const kind = $('addKind');
    const sync = () => document.querySelectorAll('#srcAddBox [data-for]').forEach((e) => { e.hidden = !e.dataset.for.split(' ').includes(kind.value); });
    kind.addEventListener('change', sync); sync();
    $('addGo').addEventListener('click', () => {
      const k = kind.value, name = $('addName').value.trim(), url = $('addUrl').value.trim();
      const file = $('addFile').files[0];
      const err = (m) => { $('srcMsg').textContent = m; };
      if (k !== 'pmtiles-file' && !/^https?:\/\//.test(url)) return err('Enter an http(s) URL.');
      if (k === 'xyz' && !(url.includes('{z}') && url.includes('{x}') && url.includes('{y}'))) return err('An XYZ template must contain {z}, {x} and {y}.');
      if (k === 'pmtiles-file' && !file) return err('Choose a .pmtiles file.');
      const s = { name: name || file?.name || url.split('/').pop() || 'Custom DEM', kind: k, encoding: $('addEnc').value, enabled: true };
      if (k === 'pmtiles-file') { s.file = file; s.fileName = file.name; } else s.url = url;
      if (k === 'xyz') {
        s.min_zoom = Number($('addMin').value); s.max_zoom = Number($('addMax').value); s.tile_size = Number($('addTile').value);
        if (!(s.min_zoom <= s.max_zoom)) return err('Min zoom must not exceed max zoom.');
      }
      this.list.unshift(s); // user sources take priority over the defaults
      this.status.unshift(null);
      $('addName').value = ''; $('addUrl').value = ''; $('addFile').value = '';
      this.#changed();
    });
  }

  #render() {
    const ol = $('srcList'); ol.replaceChildren();
    this.list.forEach((s, i) => {
      const li = document.createElement('li'); li.className = s.enabled ? '' : 'off';
      const head = document.createElement('div'); head.className = 'head';
      const cb = document.createElement('input'); cb.type = 'checkbox'; cb.checked = s.enabled; cb.setAttribute('aria-label', `Enable ${s.name}`);
      cb.addEventListener('change', () => { s.enabled = cb.checked; this.#changed(); });
      const name = document.createElement('span'); name.className = 'name'; name.textContent = s.name;
      const btn = (label, aria, fn, disabled) => {
        const b = document.createElement('button'); b.type = 'button'; b.className = 'btn small'; b.textContent = label;
        b.setAttribute('aria-label', `${aria} ${s.name}`); b.disabled = !!disabled; b.addEventListener('click', fn); return b;
      };
      const move = (d) => () => { const j = i + d; [this.list[i], this.list[j]] = [this.list[j], this.list[i]]; [this.status[i], this.status[j]] = [this.status[j], this.status[i]]; this.#changed(); };
      head.append(cb, name,
        btn('Up', 'Move up', move(-1), i === 0), btn('Down', 'Move down', move(1), i === this.list.length - 1),
        btn('Remove', 'Remove', () => { this.list.splice(i, 1); this.status.splice(i, 1); this.#changed(); }));
      const detail = document.createElement('div'); detail.className = 'url';
      const enc = s.encoding === 'mapbox' ? 'Mapbox Terrain-RGB' : 'Terrarium';
      detail.textContent = `${{ 'pmtiles-url': 'PMTiles', 'pmtiles-file': 'Local file', xyz: 'XYZ', 'mapterhorn-regional': 'Built-in regional archives' }[s.kind] || s.kind} · ${enc}`
        + (s.url ? ` · ${s.url}` : '') + (s.kind === 'xyz' ? ` · z${s.min_zoom}-${s.max_zoom}, ${s.tile_size}px` : '');
      li.append(head, detail);
      const st = document.createElement('div'); st.className = 'st';
      if (s.kind === 'pmtiles-file' && !s.file) {
        st.className = 'st bad'; st.append(`Re-select "${s.fileName || s.name}" after reload: `);
        const f = document.createElement('input'); f.type = 'file'; f.accept = '.pmtiles'; f.setAttribute('aria-label', `Re-select file for ${s.name}`);
        f.addEventListener('change', () => { if (f.files[0]) { s.file = f.files[0]; s.fileName = s.file.name; this.#changed(); } });
        st.append(f);
      } else {
        const r = this.status[i];
        if (r && r.enabled === false) st.textContent = 'disabled';
        else if (r) { st.textContent = r.ok ? `OK, zoom ${r.min_zoom}-${r.max_zoom}` : `Error: ${r.error || 'failed to open'}`; if (!r.ok) st.className = 'st bad'; }
        else if (s.enabled) { st.textContent = this.dirty ? 'not applied' : ''; }
        else st.textContent = 'disabled';
      }
      li.append(st); ol.append(li);
    });
  }
}
