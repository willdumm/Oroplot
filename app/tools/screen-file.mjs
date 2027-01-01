// A screen as the renderers get it: its own file plus the shared parts it names. Plain A2UI, so a renderer needn't know about parts.
//   node app/tools/screen-file.mjs <folder>     writes all of them there, for the app
import { mkdirSync, readFileSync, readdirSync, writeFileSync } from 'node:fs';
const json = (p) => JSON.parse(readFileSync(new URL(`../ui/${p}`, import.meta.url)));
export function screenFile(name) {
  const { parts = [], ...file } = json(`screens/${name}.json`);
  for (const p of parts) file.updateComponents.components.push(...json(`parts/${p}.json`).updateComponents.components);
  return file;
}
if (process.argv[1] === new URL(import.meta.url).pathname) {
  const out = process.argv[2]; mkdirSync(out, { recursive: true });
  for (const f of readdirSync(new URL('../ui/screens/', import.meta.url))) writeFileSync(`${out}/${f}`, JSON.stringify(screenFile(f.replace('.json', ''))));
}
