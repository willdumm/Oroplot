import { Surface, h, useUS } from './render.js';
import * as native from './native.js';
const J = (f) => fetch(f).then((r) => r.json()), [ui, pictures] = await Promise.all([J('ui.json'), J('pictures/pictures.json')]);
native.setPictures(pictures); useUS();
const { gallery, screens, strings, scenarios } = ui, all = Object.entries(gallery.screens).flatMap(([g, x]) => x.states.map((n) => `${g}/${n}`)), $ = (i) => document.getElementById(i);
const phone = (name, root, dispatch) => { const sf = new Surface(root, screens[name.split('/')[0]], strings, native, dispatch, gallery.tabs); sf.render({ view: scenarios[name].expect, ui: {} }); return sf; };

// ---------- all screens ----------
$('asks').append(...gallery.asks.map((a) => h('li', {}, h('a', { href: '#' + a.see.replace('/', '-') }, h('b', {}, a.title), h('span', {}, a.text)))));
for (const [g, x] of Object.entries(gallery.screens)) {
  const row = h('div', { class: 'wall' }, x.states.map((n) => { const name = `${g}/${n}`, box = h('div', { class: 'mini', inert: true }), a = h('a', { href: `#${g}-${n}` }, h('div', { class: 'case' }, box), h('span', {}, scenarios[name].title)); phone(name, box, () => {}); return a; }));
  $('flows').append(h('section', { id: `flow-${g}` }, h('h2', {}, x.title), h('p', {}, x.about), row));
}
// ---------- one phone to try ----------
let now = null, past = [], timer = 0, sent = 0;
const say = (t) => { const e = $('toast'); e.textContent = t; e.hidden = false; clearTimeout(sent); sent = setTimeout(() => { e.hidden = true; }, 2200); };
function go(name, back = false) { if (now && !back && now !== name) past.push(now); location.hash = name.replace('/', '-'); }
function show(name) {
  clearTimeout(timer); now = name; $('all').hidden = true; $('one').hidden = false; $('phone').replaceChildren(); $('toast').hidden = true;
  if (name === 'pair-picker') { $('phone').append(h('iframe', { src: 'pair-picker/index.html', title: 'Match points' })); $('what').textContent = 'Matching points: the screen you tried before'; $('hint').textContent = 'When you’re done there, go on with the map or the view.'; $('after').hidden = false; $('step').hidden = true; return; }
  const sc = scenarios[name]; $('after').hidden = true; $('step').hidden = false; $('what').textContent = sc.title; $('hint').textContent = sc.note ?? ''; $('count').textContent = `${all.indexOf(name) + 1} of ${all.length}`;
  phone(name, $('phone'), (ev, ctx) => { const to = sc.go[`${ev}:${ctx?.id}`] ?? sc.go[ev]; if (to === 'back') { const p = past.pop() ?? 'map/start'; go(p, true); } else if (!to || to === '-') say('This works in the app, not in the gallery.'); else if (to !== name) go(to); });
  if (sc.auto) timer = setTimeout(() => go(sc.auto), 3500);
}
let top = 0;
function route() {
  const id = location.hash.slice(1), name = id === 'pair-picker' ? id : all.find((n) => n.replace('/', '-') === id);
  if (name) { if (!$('all').hidden) top = scrollY; show(name); scrollTo(0, 0); } else { clearTimeout(timer); now = null; past = []; $('one').hidden = true; $('all').hidden = false; $('phone').replaceChildren(); if (id.startsWith('flow-')) $(id)?.scrollIntoView(); else scrollTo(0, top); }
}
const move = (d) => { const n = all[(all.indexOf(now) + d + all.length) % all.length]; go(n); };
$('prev').onclick = () => move(-1); $('next').onclick = () => move(1); $('toAll').onclick = () => { location.hash = 'all'; };
addEventListener('keydown', (e) => { if (!now || now === 'pair-picker' || e.target.closest('input')) return; if (e.key === 'ArrowRight') move(1); if (e.key === 'ArrowLeft') move(-1); if (e.key === 'Escape') location.hash = 'all'; });
addEventListener('hashchange', route); $('loading').remove(); route();
