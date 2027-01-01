// A screen as the renderers get it: its own file plus the shared parts it names. Plain A2UI, so a renderer needn't know about parts.
import { readFileSync } from 'node:fs';
const json = (p) => JSON.parse(readFileSync(new URL(`../ui/${p}`, import.meta.url)));
export function screenFile(name) {
  const { parts = [], ...file } = json(`screens/${name}.json`);
  for (const p of parts) file.updateComponents.components.push(...json(`parts/${p}.json`).updateComponents.components);
  return file;
}
