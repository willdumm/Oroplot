// Writes app/ui/scenarios/pair-picker/*.json: events and the view state they must give.
// `--check` compares instead of writing (the test). Run after an intended change of behaviour and review the diff.
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { initial, handle, view } from './core.js';
import { SIZE, truePixel } from './board.js';
const dir = new URL('../../ui/scenarios/pair-picker/', import.meta.url), check = process.argv.includes('--check');
const data = JSON.parse(readFileSync(new URL('./data.json', import.meta.url)));
const at = (name) => data.point.find((p) => p.n === name).p;
// Small fixed picking errors, in metres on the ground.
const OFF = [[4, -3], [-6, 2], [3, 6], [-2, -5], [6, 1], [-4, 4], [2, -6], [5, 3], [-5, -2]];
const NAMES = ['Alta Vista', 'Panorama Point', 'Sluiskin Falls', 'Nisqually Vista', 'Glacier Vista', 'Golden Gate Falls', 'Paradise Falls', 'Myrtle Falls', 'McClure Rock'];
const add = (i, shift = [0, 0]) => { const m = at(NAMES[i]); return { type: 'add', px: truePixel(m).map((v) => Math.round(v * 10) / 10), m: [m[0] + OFF[i][0] + shift[0], m[1] + OFF[i][1] + shift[1]], s: 6 }; };
const n = (k) => Array.from({ length: k }, (_, i) => add(i));
const S = {
  empty: ['Nothing matched yet', []],
  'one-side': ['Held on the photo, not yet picked on the map', [{ type: 'pickImage', px: add(0).px, s: 3 }]],
  one: ['One pair', n(1)],
  two: ['Two pairs: a rough fit, so the map follows', n(2)],
  three: ['Three pairs: can be used, nothing checks it', n(3)],
  four: ['Four pairs: perspective, not yet checked', n(4)],
  good: ['Seven good pairs', n(7)],
  conflict: ['One pair is wrong, and the app says which', [...n(4), add(4, [260, -140]), add(5), add(6)]],
  suspect: ['One pair fits a little worse than the rest', [add(0), add(1), add(2, [55, 38]), ...[3, 4, 5, 6, 7, 8].map((i) => add(i))]],
  'suspect-seen': ['The user has looked at it and kept it', [add(0), add(1), add(2, [55, 38]), ...[3, 4, 5, 6, 7, 8].map((i) => add(i)), { type: 'select', id: 3 }, { type: 'select', id: 3 }]],
  'cannot-tell': ['A wrong pair among four: nothing can show it yet', [...n(2), add(2, [240, 160]), add(3)]],
  ignored: ['The wrong pair is ignored', [...n(4), add(4, [260, -140]), add(5), add(6), { type: 'toggle', id: 5 }]],
  selected: ['A pair is selected, to move or delete', [...n(6), { type: 'select', id: 2 }]],
  'side-fixed': ['Holding corrects one side of the selected pair', [...n(6), { type: 'select', id: 2 }, { type: 'pickImage', px: add(1, [30, 0]).px, s: 3 }]],
  'side-undone': ['Undo drops the half-made pair first', [...n(3), { type: 'pickImage', px: add(3).px, s: 3 }, { type: 'undo' }]],
  bunched: ['All pairs in one corner', [[-270, -500], [-60, -420], [-180, -250], [-380, -330], [-30, -200]].map((m) => ({ type: 'add', px: truePixel(m).map((v) => Math.round(v * 10) / 10), m, s: 4 }))],
  accepted: ['Accepted', [...n(7), { type: 'accept' }]],
};
const tidy = (v) => JSON.parse(JSON.stringify(v, (k, x) => (typeof x === 'number' ? Math.round(x * 10) / 10 : x)));
if (!check) mkdirSync(dir, { recursive: true });
let bad = 0;
for (const [name, [title, events]] of Object.entries(S)) {
  const file = new URL(`${name}.json`, dir);
  const run = (ev) => tidy(view(ev.reduce(handle, initial(SIZE))));
  if (!check) { writeFileSync(file, `${JSON.stringify({ title, size: SIZE, events, expect: run(events) }, null, 1)}\n`); continue; }
  const f = JSON.parse(readFileSync(file)), got = JSON.stringify(run(f.events));
  if (got !== JSON.stringify(f.expect)) { bad++; console.error(`${name}: view differs\n  got    ${got}\n  expect ${JSON.stringify(f.expect)}`); }
}
console.log(check ? `${Object.keys(S).length - bad} of ${Object.keys(S).length} scenarios match` : `wrote ${Object.keys(S).length}`);
process.exitCode = bad ? 1 : 0;
