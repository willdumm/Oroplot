// Checks every screen file against the catalog, the strings, the actions and all recorded scenarios. No browser needed.
//   node app/tools/check-ui.mjs
import { readFileSync, readdirSync } from 'node:fs';
import { resolve } from '../proto/shared/render.js';
import { screenFile } from './screen-file.mjs';
const ui = new URL('../ui/', import.meta.url), json = (p) => JSON.parse(readFileSync(new URL(p, ui)));
const ACTIONS = ['action', 'back', 'close']; // the properties that send an event
const catalog = json('catalog.json'), strings = json('strings/en.json'), actions = json('actions.json');
export function check(name, file, scenarios, uiStates, go) {
  const bad = [], err = (id, m) => bad.push(`${name} ${id}: ${m}`), list = file.updateComponents.components;
  const byId = Object.fromEntries(list.map((c) => [c.id, c])), used = new Set(['root']);
  const calls = (v, f) => { if (v && typeof v === 'object') { f(v); Object.values(v).forEach((x) => calls(x, f)); } };
  if (Object.keys(byId).length !== list.length) err('file', 'two components have the same id');
  for (const c of list) {
    const def = catalog.components[c.component];
    if (!def) { err(c.id, `component ${c.component} is not in the catalog`); continue; }
    for (const k of Object.keys(c)) if (k !== 'id' && !(k in def.properties)) err(c.id, `${c.component} has no property "${k}"`);
    for (const k of def.required) if (!(k in c)) err(c.id, `"${k}" is missing`);
    for (const [k, v] of Object.entries(c)) if (def.properties[k]?.enum && !def.properties[k].enum.includes(v)) err(c.id, `${k} cannot be "${v}"`);
    if (['label', 'title', 'text'].some((k) => typeof c[k] === 'string')) err(c.id, 'text must come from ui/strings');
    for (const [k, d] of Object.entries(def.properties)) if (/\/Child(List)?$/.test(d.$ref ?? '') && c[k]) for (const r of Array.isArray(c[k]) ? c[k] : [c[k].componentId ?? c[k]]) { if (byId[r]) used.add(r); else err(c.id, `${k} names "${r}", which does not exist`); }
    for (const k of ACTIONS) if (c[k]) { const e = c[k].event?.name; if (![...actions.core, ...actions.screens].includes(e) && !(e in actions.shell)) err(c.id, `unknown action "${e}"`); }
    calls(c, (v) => { if (v['@call'] && !catalog.functions[v['@call']]) err(c.id, `unknown function ${v['@call']}`); });
  }
  for (const c of list) if (!used.has(c.id)) err(c.id, 'is never shown');
  // Resolve every property in every recorded state: no missing text, no dead path, at least one way forward.
  for (const [sname, view] of Object.entries(scenarios)) for (const uiState of uiStates(view)) {
    const model = { view, ui: uiState }, shown = [], layer = new Map(); // a sheet covers the main button of the screen
    const walk = (id, scope, on = 'the screen') => {
      const c = byId[id]; if (!c) return;
      const get = (v) => resolve(v, model, scope, strings);
      if (c.visible !== undefined && !get(c.visible)) return;
      if (c.component === 'Sheet' && !get(c.open)) return;
      if (c.component === 'Sheet') on = c.id;
      shown.push(c); layer.set(c, on);
      if (go && !(c.enabled !== undefined && !get(c.enabled))) for (const k of ACTIONS) if (c[k]) { const { name: e, context } = c[k].event, to = go.to[sname][`${e}:${get(context ?? {}).id}`] ?? go.to[sname][e]; if (!to) err(id, `"${e}" leads nowhere in scenario ${sname}`); }
      for (const [k, v] of Object.entries(c)) {
        calls(v, (x) => { if (x['@path'] && get(x) === undefined && !/\/(n|d)$/.test(x['@path'])) err(id, `${k}: nothing at ${x['@path']} in scenario ${sname}`); });
        const r = typeof v === 'object' && !Array.isArray(v) && (v['@call'] || v['@path']) ? get(v) : null;
        if (typeof r === 'string' && !(c.component === 'Field' && k === 'value') && /^\[|\{|undefined|NaN/.test(r)) err(id, `${k} reads "${r}" in scenario ${sname}`);
        if (['label', 'title', 'text'].includes(k) && !r) err(id, `${k} is empty in scenario ${sname}`);
      }
      for (const k of ['leading', 'trailing', 'first', 'second']) if (c[k]) walk(c[k], scope, on);
      if (Array.isArray(c.children)) c.children.forEach((k) => walk(k, scope, on)); else if (c.children) (get({ '@path': c.children.path }) ?? []).forEach((it) => walk(c.children.componentId, it, on));
    };
    walk('root');
    const main = shown.filter((c) => c.component === 'Button' && c.variant === 'primary');
    if (go ? new Set(main.map((c) => layer.get(c))).size < main.length : main.length !== 1) err('root', `${main.length} primary buttons in scenario ${sname}`);
    if (go) { const root = byId.root; if (root.tab) for (const t of go.tabs) if (!go.to[sname][`tab:${t}`]) err('root', `the tab ${t} leads nowhere in scenario ${sname}`); }
  }
  return [...new Set(bad)];
}
export const pairUi = (view) => ['both', 'second'].filter((s) => s === 'both' || view.can.preview).flatMap((show) => [false, true].map((sheet) => {
  const s = view.pairs.find((p) => p.selected);
  return { show, sheet, linked: true, overlay: 0.7, selected: s?.id ?? null, selected_off: s?.off ?? false, fit_key: view.fit?.error_m == null ? 'fit_unchecked' : 'fit_error' };
}));
if (process.argv[1] === new URL(import.meta.url).pathname) {
  const dir = new URL('scenarios/pair-picker/', ui);
  const sc = Object.fromEntries(readdirSync(dir).map((f) => [f.replace('.json', ''), JSON.parse(readFileSync(new URL(f, dir))).expect]));
  const bad = check('pair-picker', screenFile('pair-picker'), sc, pairUi);
  console.log(bad.length ? bad.join('\n') : `pair-picker: ${Object.keys(sc).length} scenarios, no problems`); 
  // Every text is used: a group is read by name or looked up by a value, never both.
  const byName = new Set(['tab.map', 'tab.pictures', 'tab.settings', 'common.back', 'common.cancel', 'common.close', 'area.called', 'maps.first', 'map.track_called', 'map.track_between']), byValue = new Set();
  const texts = (v) => { if (v && typeof v === 'object') { if (v['@call'] === 't') { if (typeof v.args.key === 'string') byName.add(`${v.args.group}.${v.args.key}`); else byValue.add(v.args.group); } Object.values(v).forEach(texts); } };
  for (const d of ['screens', 'parts']) for (const f of readdirSync(new URL(`${d}/`, ui))) texts(json(`${d}/${f}`));
  for (const k of Object.keys(strings)) { const g = k.split('.')[0]; if (!byName.has(k) && !byValue.has(g)) bad.push(`en.json: ${k} is not used`); if (byName.has(k) && byValue.has(g)) bad.push(`en.json: ${k} is read by name in a group looked up by value`); }
  // The screens of the gallery: the same checks, and every button in every state leads somewhere.
  const g = json('gallery.json'), every = new Set(['back', '-', 'pair-picker']); let states = 0;
  for (const [n, x] of Object.entries(g.screens)) for (const k of x.states) every.add(`${n}/${k}`);
  for (const a of g.asks) if (!every.has(a.see)) bad.push(`gallery.json: no state ${a.see}`);
  for (const [n, x] of Object.entries(g.screens)) {
    const files = readdirSync(new URL(`scenarios/${n}/`, ui)).map((f) => f.replace('.json', '')), sc = Object.fromEntries(x.states.map((k) => [k, json(`scenarios/${n}/${k}.json`)])); states += x.states.length;
    for (const f of files) if (!x.states.includes(f)) bad.push(`${n}/${f}: not in gallery.json`);
    for (const [k, s] of Object.entries(sc)) for (const [e, to] of Object.entries(s.go)) if (!every.has(to)) bad.push(`${n}/${k}: "${e}" leads to ${to}, which does not exist`);
    bad.push(...check(n, screenFile(n), Object.fromEntries(Object.entries(sc).map(([k, s]) => [k, s.expect])), () => [{}], { tabs: g.tabs, to: Object.fromEntries(Object.entries(sc).map(([k, s]) => [k, s.go])) }));
  }
  console.log(bad.length ? bad.join('\n') : `gallery: ${Object.keys(g.screens).length} screens, ${states} states, no problems`); process.exitCode = bad.length ? 1 : 0;
}
