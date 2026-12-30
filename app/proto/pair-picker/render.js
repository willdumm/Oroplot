// Draws an A2UI screen file with plain web controls. It covers only what app/ui/catalog.json uses.
// iOS and Android have their own renderer over the same files; this one is for the gallery.
export function metres(m) { return m == null ? '' : m < 10 ? `${m.toFixed(0)} m` : m < 1000 ? `${Math.round(m / (m < 100 ? 1 : 10)) * (m < 100 ? 1 : 10)} m` : `${(m / 1000).toFixed(1)} km`; }

/** Value of a literal, a binding {"@path"} or a call {"@call"}; `scope` is the list item's path. */
export function resolve(v, model, scope, strings) {
  if (Array.isArray(v)) return v.map((x) => resolve(x, model, scope, strings));
  if (v == null || typeof v !== 'object') return v;
  if ('@path' in v) return v['@path'].split('/').filter(Boolean).reduce((o, k) => o?.[k], v['@path'][0] === '/' ? model : scope);
  if ('@call' in v) {
    const a = resolve(v.args, model, scope, strings);
    switch (v['@call']) {
      case 't': { const s = strings[`${a.group}.${a.key}`]; return s == null ? `[${a.group}.${a.key}]` : s.replace(/\{(\w+)\}/g, (_, k) => a[k] ?? ''); }
      case 'distance': return metres(a.metres);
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
};
const h = (tag, props = {}, ...kids) => { const e = document.createElement(tag); for (const [k, v] of Object.entries(props)) if (k.startsWith('on')) e.addEventListener(k.slice(2), v); else if (v === true) e.setAttribute(k, ''); else if (v != null && v !== false) e.setAttribute(k, v); e.append(...kids.flat().filter((x) => x != null)); return e; };
const icon = (n) => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'); s.setAttribute('viewBox', '0 0 24 24'); s.setAttribute('aria-hidden', 'true'); const p = document.createElementNS(s.namespaceURI, 'path'); p.setAttribute('d', ICON[n]); s.append(p); return s; };

/** Keeps native panes across redraws; everything else is rebuilt from the model. `native` maps component name to (props) => element. */
export class Surface {
  constructor(root, file, strings, native, dispatch) {
    this.root = root; this.byId = Object.fromEntries(file.updateComponents.components.map((c) => [c.id, c]));
    this.strings = strings; this.native = native; this.dispatch = dispatch; this.live = '';
  }
  render(model) {
    const focus = document.activeElement?.dataset?.key, scroll = this.root.querySelector('.strip')?.scrollLeft;
    this.model = model;
    const next = this.#make('root');
    if (this.root.firstChild) this.#patch(this.root.firstChild, next); else this.root.append(next);
    if (scroll != null) { const s = this.root.querySelector('.strip'); if (s) s.scrollLeft = this.count === model.view.pairs.length ? scroll : 1e6; }
    this.count = model.view.pairs.length;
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
    const act = () => { const { name, context } = c.action.event; this.dispatch(name, get(context ?? {})); };
    switch (c.component) {
      case 'Screen': return h('div', { class: 'screen', 'data-keep': key }, h('header', { 'data-keep': 'bar' }, h('span', { 'data-keep': 'lead' }, one('leading')), h('h2', {}, P('title')), h('span', { 'data-keep': 'trail' }, one('trailing'))), ...kids().map((k, i) => h('div', { class: 'slot', 'data-keep': `slot${i}` }, k)));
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
      case 'Sheet': return P('open') ? h('div', { class: 'sheet', role: 'dialog', 'aria-label': P('title') }, h('div', { class: 'grab' }), h('header', {}, h('h3', {}, P('title')), one('close')), kids()) : null;
      case 'ChoiceRow': return h('button', { type: 'button', role: 'radio', 'data-key': key, class: 'choice', 'aria-checked': String(!!P('selected')), disabled: c.enabled !== undefined && !P('enabled'), onclick: act }, h('b', {}, P('label')), h('span', {}, P('detail')));
      case 'Slider': { const { name, context } = c.action.event; return h('label', { class: 'slider', 'data-keep': key }, h('span', {}, P('label')), h('input', { type: 'range', id: key, 'data-keep': `${key}-input`, min: 0, max: 1, step: 0.05, value: P('value'), oninput: (e) => this.dispatch(name, { ...get(context), value: Number(e.target.value) }) })); }
      case 'Text': return h('p', { class: 'body' }, P('text'));
      default: throw new Error(`no web view for ${c.component}`);
    }
  }
}
