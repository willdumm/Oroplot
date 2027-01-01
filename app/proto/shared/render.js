// Draws an A2UI screen file with plain web controls. It covers only what app/ui/catalog.json uses.
// iOS and Android have their own renderer over the same files; this one is for the gallery.
export function metres(m) { return m == null ? '' : m < 10 ? `${m.toFixed(0)} m` : m < 1000 ? `${Math.round(m / (m < 100 ? 1 : 10)) * (m < 100 ? 1 : 10)} m` : `${(m / 1000).toFixed(1)} km`; }

const feet = (m) => m / 0.3048, comma = (n) => n.toLocaleString('en-US');
/** US units, as the gallery shows them; the app follows the phone's setting. */
export function miles(m) { if (m == null) return ''; const f = feet(m); return f < 1000 ? `${f < 20 ? Math.round(f) : Math.round(f / 10) * 10} ft` : `${(m / 1609.344).toFixed(1)} mi`; }
let far = metres, high = (m) => `${comma(Math.round(m))} m`;
export const useUS = () => { far = miles; high = (m) => `${comma(Math.round(feet(m)))} ft`; };
const size = (b) => (b == null ? '…' : b < 1e9 ? `${Math.round(b / 1e6)} MB` : `${Math.round(b / 1e9)} GB`);

/** Value of a literal, a binding {"@path"} or a call {"@call"}; `scope` is the list item's path. */
export function resolve(v, model, scope, strings) {
  if (Array.isArray(v)) return v.map((x) => resolve(x, model, scope, strings));
  if (v == null || typeof v !== 'object') return v;
  if ('@path' in v) return v['@path'].split('/').filter(Boolean).reduce((o, k) => o?.[k], v['@path'][0] === '/' ? model : scope);
  if ('@call' in v) {
    const a = resolve(v.args, model, scope, strings);
    switch (v['@call']) {
      case 't': { const s = strings[`${a.group}.${a.key}`]; return s == null ? `[${a.group}.${a.key}]` : s.replace(/\{(\w+)\}/g, (_, k) => a[k] ?? ''); }
      case 'distance': return far(a.metres);
      case 'height': return a.metres == null ? '' : high(a.metres);
      case 'size': return size(a.bytes);
      case 'date': return a.day ? new Date(`${a.day}T12:00`).toLocaleDateString('en-US', { dateStyle: 'medium' }) : '';
      case 'eq': return (a.value ?? null) === (a.to ?? null);
      case 'has': return a.value != null;
      case 'not': return !a.value;
      case 'all': return a.values.every(Boolean);
      default: throw new Error(`unknown function ${v['@call']}`);
    }
  }
  return Object.fromEntries(Object.entries(v).map(([k, x]) => [k, resolve(x, model, scope, strings)]));
}

const ICON = {
  undo: 'M9 14 4 9l5-5M4 9h10a6 6 0 0 1 0 12h-3', redo: 'm15 14 5-5-5-5M20 9H10a6 6 0 0 0 0 12h3', layers: 'm12 3 9 5-9 5-9-5 9-5M3 13l9 5 9-5',
  locate: 'M12 2v4M12 18v4M2 12h4M18 12h4M12 6a6 6 0 1 0 0 12 6 6 0 0 0 0-12', link: 'M10 14a4 4 0 0 0 6 0l3-3a4 4 0 0 0-6-6l-1 1M14 10a4 4 0 0 0-6 0l-3 3a4 4 0 0 0 6 6l1-1',
  trash: 'M4 7h16M9 7V4h6v3M6 7l1 13h10l1-13', eye: 'M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12',
  search: 'M10.5 4a6.5 6.5 0 1 0 0 13 6.5 6.5 0 0 0 0-13M15.5 15.5 21 21', record: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18M12 9a3 3 0 1 0 0 6 3 3 0 0 0 0-6', close: 'M6 6l12 12M18 6 6 18', share: 'M12 15V3M7 8l5-5 5 5M5 12v8h14v-8', check: 'm4 12 5 6L20 6', plus: 'M12 5v14M5 12h14', minus: 'M5 12h14',
  camera: 'M3 7h4l2-3h6l2 3h4v13H3zM12 9.5a4 4 0 1 0 0 8 4 4 0 0 0 0-8', photo: 'M3 5h18v14H3zM3 17l5-6 4 4 3-3 6 6M16 9h.01', file: 'M6 3h8l4 4v14H6zM14 3v5h4', map: 'm3 6 6-2 6 2 6-2v14l-6 2-6-2-6 2zM9 4v14M15 6v14', draw: 'm4 20 1-5L16 4l4 4L9 19zM14 6l4 4', line: 'M5 19 10 9l5 5 4-9', area: 'm5 8 8-4 7 7-4 8-10 1z', pin: 'M12 21s7-6 7-11a7 7 0 0 0-14 0c0 5 7 11 7 11M12 8a2 2 0 1 0 0 4 2 2 0 0 0 0-4', erase: 'm8 20-5-5L14 4l6 6L10 20zM8 20h12M9 9l6 6',
  more: 'M5 11a1 1 0 1 0 0 2 1 1 0 0 0 0-2M12 11a1 1 0 1 0 0 2 1 1 0 0 0 0-2M19 11a1 1 0 1 0 0 2 1 1 0 0 0 0-2', settings: 'M4 7h9M17 7h3M15 5v4M4 17h3M11 17h9M9 15v4', import: 'M12 3v12M7 10l5 5 5-5M4 15v5h16v-5', globe: 'M12 3a9 9 0 1 0 0 18 9 9 0 0 0 0-18M3 12h18M12 3c-6 6-6 12 0 18M12 3c6 6 6 12 0 18', rect: 'M4 6h16v12H4z',
  download: 'M12 3v12M7 10l5 5 5-5M4 20h16', left: 'm14 5-7 7 7 7', right: 'm10 5 7 7-7 7', up: 'm5 14 7-7 7 7', down: 'm5 10 7 7 7-7', skyline: 'M2 18 8 8l4 5 4-8 6 13', points: 'M7 8h.01M17 16h.01M7 4a4 4 0 1 0 0 8 4 4 0 0 0 0-8M17 12a4 4 0 1 0 0 8 4 4 0 0 0 0-8', ridge: 'M2 14c5 0 5-7 10-7s5 8 10 8M2 20c6 0 8-4 20-2', hand: 'M12 3v18M3 12h18M9 6l3-3 3 3M9 18l3 3 3-3M6 9l-3 3 3 3M18 9l3 3-3 3',
};
export const h = (tag, props = {}, ...kids) => { const e = document.createElement(tag); for (const [k, v] of Object.entries(props)) if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (v === true) e.setAttribute(k, ''); else if (v != null && v !== false) e.setAttribute(k, v); e.append(...kids.flat().filter((x) => x != null)); return e; };
const icon = (n) => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); s.setAttribute('viewBox', '0 0 24 24'); s.setAttribute('aria-hidden', 'true'); const p = document.createElementNS(s.namespaceURI, 'path'); p.setAttribute('d', ICON[n]); s.append(p); return s; };

/** Keeps native panes across redraws; everything else is rebuilt from the model. `native` maps component name to (props) => element. */
export class Surface {
  constructor(root, file, strings, native, dispatch, tabs = []) {
    this.tabs = tabs;
    this.root = root; this.byId = Object.fromEntries(file.updateComponents.components.map((c) => [c.id, c]));
    this.strings = strings; this.native = native; this.dispatch = dispatch; this.live = '';
  }
  render(model) {
    const focus = document.activeElement?.dataset?.key, scroll = this.root.querySelector('.strip')?.scrollLeft;
    this.model = model;
    const next = this.#make('root');
    if (this.root.firstChild) this.#patch(this.root.firstChild, next); else this.root.append(next);
    if (scroll != null) { const s = this.root.querySelector('.strip'); if (s) s.scrollLeft = this.count === model.view.pairs?.length ? scroll : 1e6; }
    this.count = model.view.pairs?.length;
    { const on = this.root.querySelector('.chip[aria-pressed=true]'), s = on?.parentElement; if (s) s.scrollLeft = on.offsetLeft - s.offsetLeft - (s.clientWidth - on.offsetWidth) / 2; }
    if (focus && document.activeElement?.dataset?.key !== focus) this.root.querySelector(`[data-key="${focus}"]`)?.focus({ preventScroll: true });
  }
  /** Replaces the parts of the screen that changed, keeping `data-keep` elements (canvases, the slider being dragged). */
  #patch(a, b) {
    if (a.dataset?.keep && a.dataset.keep === b.dataset?.keep) { for (const n of b.getAttributeNames()) if (a.getAttribute(n) !== b.getAttribute(n)) a.setAttribute(n, b.getAttribute(n)); this.#kids(a, b); return; }
    if (a.isEqualNode?.(b) && !b.querySelector?.('[data-keep]') && a.nodeType === 3) return;
    a.replaceWith(b);
  }
  #kids(a, b) {
    const A = [...a.childNodes].filter((n) => !n.dataset?.native), B = [...b.childNodes];
    B.forEach((n, i) => { if (A[i]) this.#patch(A[i], n); else a.append(n); });
    A.slice(B.length).forEach((n) => n.remove());
  }
  #make(id, scope, key = id) {
    const c = this.byId[id], get = (v) => resolve(v, this.model, scope, this.strings), P = (k) => get(c[k]);
    if (c.visible !== undefined && !P('visible')) return null;
    const kids = () => (Array.isArray(c.children) ? c.children.map((k) => this.#make(k, scope)) : (get({ '@path': c.children.path }) ?? []).map((item, i) => this.#make(c.children.componentId, item, `${c.children.componentId}-${i}`)));
    const one = (k) => (c[k] ? this.#make(c[k], scope) : null);
    const send = (k) => () => { const { name, context } = c[k].event; this.dispatch(name, get(context ?? {})); }, act = send('action'), word = (k) => this.strings[`common.${k}`];
    const close = () => h('button', { type: 'button', class: 'btn plain icon', 'data-key': `${key}-close`, 'aria-label': word('close'), title: word('close'), onclick: send('close') }, icon('close'));
    const back = () => (!c.back ? null : c.cancels ? h('button', { type: 'button', class: 'btn text', 'data-key': 'back', onclick: send('back') }, h('span', {}, word('cancel'))) : h('button', { type: 'button', class: 'btn text icon', 'data-key': 'back', 'aria-label': word('back'), title: word('back'), onclick: send('back') }, icon('left')));
    switch (c.component) {
      case 'Screen': return h('div', { class: `screen${c.bleed ? ' bleed' : ''}${c.dark ? ' dark' : ''}`, 'data-keep': key }, h('header', { 'data-keep': 'bar' }, h('span', { 'data-keep': 'lead' }, back(), one('leading')), h('h2', {}, P('title')), h('span', { 'data-keep': 'trail' }, one('trailing'))), ...kids().map((k, i) => h('div', { class: 'slot', 'data-keep': `slot${i}` }, k)), c.tab ? h('nav', { class: 'tabs' }, this.tabs.map((n) => h('button', { type: 'button', 'aria-current': n === c.tab ? 'page' : null, onclick: () => this.dispatch('tab', { id: n }) }, icon({ map: 'map', pictures: 'photo', settings: 'settings' }[n]), this.strings[`tab.${n}`]))) : null);
      case 'PanePair': return h('div', { class: `panes only-${P('only') ?? 'both'}`, 'data-keep': key }, one('first'), h('div', { class: 'divider', role: 'separator', tabindex: 0, 'aria-label': 'Resize', 'data-keep': 'divider' }), one('second'));
      case 'PicturePane': case 'GroundPane': {
        const name = c.component, e = h('section', { class: 'pane', 'aria-label': P('label'), 'data-keep': key }, h('span', { class: 'tag' }, P('label')), h('div', { class: 'tools', 'data-keep': `${key}-tools` }, kids()));
        if (!this.root.querySelector(`[data-keep="${key}"]`)) queueMicrotask(() => { const el = this.root.querySelector(`[data-keep="${key}"]`); const n = this.native[name](el); n.dataset.native = '1'; el.prepend(n); });
        return e;
      }
      case 'Strip': return h('div', { class: 'strip', role: 'group', 'aria-label': P('label') }, kids());
      case 'List': return h('div', { class: 'list', role: 'radiogroup', 'aria-label': P('label') }, kids());
      case 'PairChip': return h('button', { type: 'button', 'data-key': key, class: `chip${P('flagged') ? ' flagged' : ''}${P('off') ? ' off' : ''}`, 'aria-pressed': String(!!P('selected')), 'aria-label': `${P('label')} ${P('detail')}`, onclick: act }, h('b', {}, String(P('number'))), P('detail') ? h('span', {}, P('detail')) : null);
      case 'Prompt': return h('div', { class: 'prompt', 'data-keep': key, 'data-tone': P('tone') ?? 'none' }, h('p', { role: 'status' }, P('text')), h('span', { 'data-keep': 'fit' }, one('trailing')));
      case 'ActionBar': return h('div', { class: 'actions', 'data-keep': key }, kids().filter(Boolean).map((k) => h('span', { class: k.classList.contains('primary') || k.classList.contains('slider') ? 'wide' : '' }, k)));
      case 'Button': return h('button', { type: 'button', 'data-key': key, class: `btn ${c.variant ?? 'plain'}${c.iconOnly ? ' icon' : ''}`, 'aria-label': c.iconOnly ? P('label') : null, title: c.iconOnly ? P('label') : null, 'aria-pressed': c.pressed === undefined ? null : String(!!P('pressed')), disabled: c.enabled !== undefined && !P('enabled'), onclick: act }, c.icon ? icon(c.icon) : null, c.iconOnly ? null : h('span', {}, P('label')));
      case 'Sheet': return P('open') ? h('div', { class: 'sheet', role: 'dialog', 'aria-label': P('title') }, h('div', { class: 'grab' }), h('header', {}, h('h3', {}, P('title')), close()), kids()) : null;
      case 'ChoiceRow': return h('button', { type: 'button', role: 'radio', 'data-key': key, class: 'choice', 'aria-checked': String(!!P('selected')), disabled: c.enabled !== undefined && !P('enabled'), onclick: act }, h('b', {}, P('label')), h('span', {}, P('detail')));
      case 'Slider': { const { name, context } = c.action.event; return h('label', { class: 'slider', 'data-keep': key }, h('span', {}, P('label')), h('input', { type: 'range', id: key, 'data-keep': `${key}-input`, min: 0, max: 1, step: 0.05, value: P('value'), oninput: (e) => this.dispatch(name, { ...get(context), value: Number(e.target.value) }) })); }
      case 'MapView': case 'PhotoView': case 'CameraView': return h('section', { class: 'canvas', 'aria-label': P('label') }, this.native[c.component](P('show'), this.dispatch), c.children ? h('div', { class: 'float' }, kids()) : null);
      case 'Page': return h('div', { class: 'page' }, kids());
      case 'Panel': return h('section', { class: 'panel' }, h('header', {}, h('div', {}, h('h3', {}, P('title')), P('detail') ? h('p', {}, P('detail')) : null), c.close ? close() : null), kids());
      case 'Section': return h('section', { class: 'section' }, h('h3', {}, P('title')), kids());
      case 'Row': case 'AreaRow': {
        const v = P('value'), row = h(c.action ? 'button' : 'div', { type: c.action ? 'button' : null, 'data-key': key, class: `row ${P('tone') ?? ''}`, onclick: c.action ? act : () => {} }, P('icon') ? icon(P('icon')) : null, P('thumb') ? this.native.thumb(P('thumb')) : null, h('span', {}, h('b', {}, P('title')), P('detail') ? h('small', {}, P('detail')) : null, P('progress') != null ? h('div', { class: 'meter', style: `--v:${P('progress')}` }) : null), v ? h('i', {}, v) : null, c.action && c.component === 'Row' ? icon('right') : null);
        return c.component === 'Row' ? row : h('div', { class: 'area' }, row, one('trailing'));
      }
      case 'Switch': return h('button', { type: 'button', role: 'switch', 'data-key': key, class: 'row switch', 'aria-checked': String(!!P('on')), onclick: act }, h('span', {}, h('b', {}, P('label')), P('detail') ? h('small', {}, P('detail')) : null), h('span', { class: 'knob' }));
      case 'Segments': return h('div', { class: 'segments', role: 'group', 'aria-label': P('label') }, kids());
      case 'Segment': return h('button', { type: 'button', 'data-key': key, 'aria-pressed': String(!!P('selected')), onclick: act }, P('label'));
      case 'Notice': return h('div', { class: `notice ${P('tone') ?? ''}`, role: 'status' }, h('p', {}, P('text')), one('trailing'));
      case 'Progress': return h('div', { class: 'progress' }, P('label'), h('div', { class: 'meter', role: 'progressbar', 'aria-label': P('label'), style: `--v:${P('value')}` }));
      case 'Field': return h('label', { class: 'field' }, P('label'), h('input', { id: `f-${key}`, value: P('value'), readonly: true, onclick: act }));
      case 'Grid': return h('div', { class: 'grid', role: 'group', 'aria-label': P('label') }, kids());
      case 'PictureCard': return h('button', { type: 'button', 'data-key': key, class: `card ${P('tone') ?? ''}`, onclick: act }, this.native.thumb(P('picture')), h('b', {}, P('title')), h('small', {}, P('detail')));
      case 'Empty': return h('div', { class: 'empty' }, icon(P('icon') ?? 'map'), h('h3', {}, P('title')), h('p', {}, P('text')), c.children ? kids() : null);
      case 'Text': return h('p', { class: 'body' }, P('text'));
      default: throw new Error(`no web view for ${c.component}`);
    }
  }
}
