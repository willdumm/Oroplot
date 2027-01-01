// Puts one prototype and the ui/ files it reads into proto/dist/<name>/: static files, to serve or publish.
//   node app/proto/build.mjs [pair-picker | gallery]
import { execFileSync } from 'node:child_process';
import { cpSync, mkdirSync, readFileSync, readdirSync, rmSync, writeFileSync } from 'node:fs';
import { screenFile } from '../tools/screen-file.mjs';
const name = process.argv[2] ?? 'pair-picker', src = new URL(`./${name}/`, import.meta.url), ui = new URL('../ui/', import.meta.url), out = new URL(`./dist/${name}/`, import.meta.url);
rmSync(out, { recursive: true, force: true }); mkdirSync(out, { recursive: true });
const shared = new URL('./shared/', import.meta.url); for (const f of readdirSync(shared)) cpSync(new URL(f, shared), new URL(f, out));
for (const f of readdirSync(src)) if (!f.startsWith('make-')) cpSync(new URL(f, src), new URL(f, out), { recursive: true });
const json = (p) => JSON.parse(readFileSync(new URL(p, ui)));
if (name === 'gallery') { // every screen and state in one file, and the pair picker beside it
  const g = json('gallery.json'), list = Object.entries(g.screens);
  writeFileSync(new URL('ui.json', out), JSON.stringify({ gallery: g, strings: json('strings/en.json'), screens: Object.fromEntries(list.map(([n]) => [n, screenFile(n)])), scenarios: Object.fromEntries(list.flatMap(([n, s]) => s.states.map((k) => [`${n}/${k}`, json(`scenarios/${n}/${k}.json`)]))) }));
  execFileSync(process.execPath, [new URL(import.meta.url).pathname, 'pair-picker']); cpSync(new URL('./dist/pair-picker/', import.meta.url), new URL('pair-picker/', out), { recursive: true });
} else {
writeFileSync(new URL('screen.json', out), JSON.stringify(screenFile(name))); cpSync(new URL('strings/en.json', ui), new URL('strings.json', out));
writeFileSync(new URL('scenarios.json', out), JSON.stringify(Object.fromEntries(readdirSync(new URL(`scenarios/${name}/`, ui)).map((f) => [f.replace('.json', ''), json(`scenarios/${name}/${f}`)]).map(([k, s]) => [k, { title: s.title, events: s.events }]))));
}
const t = json('tokens.json'), css = { light: [], dark: [] };
for (const [g, items] of Object.entries(t)) for (const [k, v] of Object.entries(items)) if (!k.startsWith('$')) { const n = g === 'color' ? k : `${g}-${k}`; css.light.push(`--${n}:${v.$value}`); if (v.$extensions?.dark) css.dark.push(`--${n}:${v.$extensions.dark}`); }
writeFileSync(new URL('tokens.css', out), `/* Generated from app/ui/tokens.json */\n:root{color-scheme:light;${css.light.join(';')}}\n@media(prefers-color-scheme:dark){:root:not([data-theme=light]){color-scheme:dark;${css.dark.join(';')}}}\n:root[data-theme=dark]{color-scheme:dark;${css.dark.join(';')}}\n`);
console.log(readdirSync(out).join(' '));
