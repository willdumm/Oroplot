// Writes app/map/: the offline map's style, its fonts and its icons.
//   BASEMAPS=<@protomaps/basemaps index.js, if not installed here> node app/tools/make-style.mjs
// In the style, {map} is app/map, {server} is the tile server's address.
import { mkdir, writeFile } from 'node:fs/promises';
const { layers, namedFlavor } = await import(process.env.BASEMAPS ?? '@protomaps/basemaps');
const out = new URL('../map/', import.meta.url), assets = 'https://raw.githubusercontent.com/protomaps/basemaps-assets/main/';
const save = async (from, to) => { const r = await fetch(assets + from); if (!r.ok) throw Error(`${r.status} ${from}`); const f = new URL(to, out); await mkdir(new URL('.', f), { recursive: true }); await writeFile(f, Buffer.from(await r.arrayBuffer())); };

const list = layers('basemap', namedFlavor('light'), { lang: 'en' });
const before = (id, ...more) => { const i = list.findIndex(l => l.id === id); if (i < 0) throw Error(`no layer ${id}`); list.splice(i, 0, ...more); };
before('roads_runway',
  { id: 'hillshade', type: 'hillshade', source: 'dem', paint: { 'hillshade-exaggeration': 0.45, 'hillshade-shadow-color': '#4a4238', 'hillshade-highlight-color': '#fffdf5', 'hillshade-accent-color': '#6b6256' } },
  { id: 'slope', type: 'raster', source: 'slope', layout: { visibility: 'none' }, paint: { 'raster-opacity': 0.5, 'raster-fade-duration': 0 } });
const contour = { source: 'contours', 'source-layer': 'contours' }, brown = '#8a6a45';
before('roads_tunnels_other_casing',
  { id: 'contours', type: 'line', ...contour, filter: ['==', ['get', 'index'], 0], paint: { 'line-color': brown, 'line-opacity': 0.55, 'line-width': 0.6 } },
  { id: 'contours_index', type: 'line', ...contour, filter: ['==', ['get', 'index'], 1], paint: { 'line-color': brown, 'line-opacity': 0.8, 'line-width': 1.2 } });
before('address_label',
  { id: 'contours_label', type: 'symbol', ...contour, filter: ['==', ['get', 'index'], 1], layout: { 'symbol-placement': 'line', 'text-field': ['concat', ['to-string', ['get', 'ft']], ' ft'], 'text-font': ['Noto Sans Regular'], 'text-size': 10, 'symbol-spacing': 300 }, paint: { 'text-color': brown, 'text-halo-color': '#f6f3ec', 'text-halo-width': 1.5 } });
// What belongs to the map that the user has open, drawn from its file; the app fills the source and says which is chosen.
list.push(
  { id: 'items_area', type: 'fill', source: 'items', filter: ['==', '$type', 'Polygon'], paint: { 'fill-color': ['coalesce', ['get', 'fill'], ['get', 'stroke'], '#c2274b'], 'fill-opacity': 0.2 } },
  { id: 'items_chosen', type: 'line', source: 'items', filter: ['==', ['id'], ''], layout: { 'line-cap': 'round', 'line-join': 'round' }, paint: { 'line-color': '#1d6fe0', 'line-opacity': 0.45, 'line-width': 13 } },
  { id: 'items_area_line', type: 'line', source: 'items', filter: ['==', '$type', 'Polygon'], layout: { 'line-join': 'round' }, paint: { 'line-color': ['coalesce', ['get', 'stroke'], '#c2274b'], 'line-width': 2 } },
  { id: 'items_casing', type: 'line', source: 'items', filter: ['==', '$type', 'LineString'], layout: { 'line-cap': 'round', 'line-join': 'round' }, paint: { 'line-color': '#ffffff', 'line-width': 6 } },
  { id: 'items_line', type: 'line', source: 'items', filter: ['==', '$type', 'LineString'], layout: { 'line-cap': 'round', 'line-join': 'round' }, paint: { 'line-color': ['coalesce', ['get', 'stroke'], '#c2274b'], 'line-width': 3.5 } },
  { id: 'items_chosen_place', type: 'circle', source: 'items', filter: ['==', ['id'], ''], paint: { 'circle-color': '#1d6fe0', 'circle-opacity': 0.45, 'circle-radius': 14 } },
  { id: 'items_place', type: 'circle', source: 'items', filter: ['==', '$type', 'Point'], paint: { 'circle-color': ['coalesce', ['get', 'marker-color'], '#c2274b'], 'circle-radius': 6, 'circle-stroke-color': '#ffffff', 'circle-stroke-width': 2 } },
  { id: 'items_name', type: 'symbol', source: 'items', filter: ['in', '$type', 'Point', 'Polygon'], layout: { 'text-field': ['get', 'name'], 'text-font': ['Noto Sans Medium'], 'text-size': 13, 'text-anchor': 'top', 'text-offset': [0, 0.8], 'text-optional': true }, paint: { 'text-color': '#2b2620', 'text-halo-color': '#ffffff', 'text-halo-width': 1.5 } });
const made = (kind, end, type, minzoom) => ({ type, tiles: [`{server}/${kind}/{z}/{x}/{y}.${end}`], minzoom, maxzoom: 14, volatile: true });
// Saved and online tiles alike come through the tile server.
const file = (layer) => ({ tiles: [`{server}/file/${layer}/{z}/{x}/{y}`], minzoom: 0, maxzoom: 14, volatile: true });
await mkdir(out, { recursive: true });
await writeFile(new URL('style.json', out), JSON.stringify({
  version: 8, name: 'Oroplot offline map', glyphs: '{map}/fonts/{fontstack}/{range}.pbf', sprite: '{map}/sprites/light',
  sources: {
    basemap: { type: 'vector', ...file('map'), attribution: '<a href="https://protomaps.com">Protomaps</a> <a href="https://www.openstreetmap.org/copyright">© OpenStreetMap</a>' },
    dem: { type: 'raster-dem', ...file('terrain'), encoding: 'terrarium', tileSize: 512, attribution: '<a href="https://mapterhorn.com/attribution">Mapterhorn</a>' },
    contours: made('contours', 'pbf', 'vector', 10), slope: { ...made('slope', 'png', 'raster', 10), tileSize: 256 },
    items: { type: 'geojson', data: { type: 'FeatureCollection', features: [] } },
  },
  layers: list,
}, null, 1) + '\n');
for (const font of ['Noto Sans Regular', 'Noto Sans Medium', 'Noto Sans Italic']) for (const range of ['0-255', '256-511', '8192-8447']) await save(`fonts/${encodeURIComponent(font)}/${range}.pbf`, `fonts/${font}/${range}.pbf`.replaceAll(' ', '%20'));
await save('fonts/OFL.txt', 'fonts/OFL.txt');
for (const f of ['light.json', 'light.png', 'light@2x.json', 'light@2x.png']) await save(`sprites/v4/${f}`, `sprites/${f}`);
