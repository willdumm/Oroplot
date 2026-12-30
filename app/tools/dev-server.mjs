// Serves the screen files to the app and says how long each change took to show there.
//   node app/tools/dev-server.mjs [port]     then enter <this computer's address>:8940 in the app
import http from 'node:http';
import { readFileSync, statSync } from 'node:fs';
import { networkInterfaces } from 'node:os';
const at = (p) => new URL(`../${p}`, import.meta.url), port = Number(process.argv[2] ?? 8940);
const files = { 'pair-picker.json': at('ui/screens/pair-picker.json'), 'en.json': at('ui/strings/en.json'), 'tokens.json': at('ui/tokens.json'), 'core.js': at('proto/pair-picker/core.js') };
const version = () => Math.max(...Object.values(files).map((f) => statSync(f).mtimeMs)).toFixed(0);
http.createServer((q, r) => {
  const name = q.url.split('?')[0].split('/').pop();
  if (name === 'applied') { const [v, how] = q.url.split('?')[1].split('&'); console.log(`shown ${how} ${Date.now() - Number(v)} ms after the file was saved`); return r.end('ok'); }
  if (name === 'version') return r.end(version());
  if (!files[name]) { r.writeHead(404); return r.end(); }
  r.end(readFileSync(files[name]));
}).listen(port, () => console.log(['Enter one of these in the app:', ...Object.values(networkInterfaces()).flat().filter((a) => a.family === 'IPv4' && !a.internal).map((a) => `  ${a.address}:${port}`)].join('\n')));
