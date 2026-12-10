// Skyline labelling tool: trace the true skyline of each photo, or mark columns where it is not
// visible. Serves index.html on http://127.0.0.1:8765 and saves labels/<id>.json beside this file.
//
//   node experiments/skyline-label/server.mjs [--port 8765]
//
// photos.json lists the photos: { id, photo (absolute path), seed (optional detector CSV
// x,y,... at step 1 that pre-fills the line before the first save) }. Stop with Ctrl-C.
import { createServer } from "node:http";
import { readFileSync, writeFileSync, existsSync, mkdirSync, renameSync } from "node:fs";
import { dirname, join, extname } from "node:path";
import { fileURLToPath } from "node:url";

const here = dirname(fileURLToPath(import.meta.url));
const labelDir = join(here, "labels");
mkdirSync(labelDir, { recursive: true });
const portArg = process.argv.indexOf("--port");
const port = portArg > 0 ? Number(process.argv[portArg + 1]) : 8765;

const photos = () => JSON.parse(readFileSync(join(here, "photos.json"), "utf8"));
const find = (id) => photos().find((p) => p.id === id);
const labelPath = (id) => join(labelDir, `${id}.json`);

/** PNG or JPEG size from the header bytes. */
function imageSize(buf) {
  if (buf.readUInt32BE(0) === 0x89504e47) return [buf.readUInt32BE(16), buf.readUInt32BE(20)];
  for (let i = 2; i < buf.length; ) {
    const marker = buf[i + 1], len = buf.readUInt16BE(i + 2);
    if (marker >= 0xc0 && marker <= 0xc3) return [buf.readUInt16BE(i + 7), buf.readUInt16BE(i + 5)];
    i += 2 + len;
  }
  throw new Error("unknown image format");
}

/** Detector CSV (x,y,... with x = column + 0.5) -> one row or null per column. */
function seedRows(csv, width) {
  const rows = new Array(width).fill(null);
  for (const line of readFileSync(csv, "utf8").trim().split("\n").slice(1)) {
    const [x, y] = line.split(",").map(Number);
    const c = Math.floor(x);
    if (c >= 0 && c < width && Number.isFinite(y)) rows[c] = y;
  }
  return rows;
}

function summary(p) {
  const l = existsSync(labelPath(p.id)) ? JSON.parse(readFileSync(labelPath(p.id), "utf8")) : null;
  return { id: p.id, done: !!l?.done, saved: !!l };
}

function getLabel(p, fromSeed) {
  if (!fromSeed && existsSync(labelPath(p.id))) return { ...JSON.parse(readFileSync(labelPath(p.id), "utf8")), source: "saved" };
  const [width, height] = imageSize(readFileSync(p.photo));
  const rows = p.seed && existsSync(p.seed) ? seedRows(p.seed, width) : new Array(width).fill(null);
  return { id: p.id, photo: p.photo, width, height, rows, done: false, note: "", source: p.seed ? "detector" : "empty" };
}

const send = (res, code, body, type = "application/json") => {
  res.writeHead(code, { "content-type": type, "cache-control": "no-store" });
  res.end(typeof body === "string" || Buffer.isBuffer(body) ? body : JSON.stringify(body));
};

createServer((req, res) => {
  try {
    const url = new URL(req.url, "http://x");
    const [, kind, id] = url.pathname.split("/").map(decodeURIComponent);
    if (url.pathname === "/") return send(res, 200, readFileSync(join(here, "index.html")), "text/html");
    if (kind === "photos") return send(res, 200, photos().map(summary));
    const p = id && find(id);
    if (!p) return send(res, 404, { error: "unknown photo" });
    if (kind === "image") {
      const type = extname(p.photo).toLowerCase() === ".png" ? "image/png" : "image/jpeg";
      return send(res, 200, readFileSync(p.photo), type);
    }
    if (kind === "label" && req.method === "GET") return send(res, 200, getLabel(p, url.searchParams.has("seed")));
    if (kind === "label" && req.method === "PUT") {
      let body = "";
      req.on("data", (d) => (body += d));
      req.on("end", () => {
        const l = JSON.parse(body);
        if (!Array.isArray(l.rows) || l.rows.length !== l.width) return send(res, 400, { error: "rows must have one entry per column" });
        const out = { id: p.id, photo: p.photo, width: l.width, height: l.height, done: !!l.done, note: String(l.note ?? ""),
          updated: new Date().toISOString(),
          rows: l.rows.map((r) => (r === null ? null : Math.round(r * 100) / 100)) };
        // Write then rename so a crash never leaves a half-written label.
        writeFileSync(labelPath(p.id) + ".tmp", JSON.stringify(out) + "\n");
        renameSync(labelPath(p.id) + ".tmp", labelPath(p.id));
        send(res, 200, { ok: true, updated: out.updated });
      });
      return;
    }
    send(res, 404, { error: "not found" });
  } catch (e) {
    send(res, 500, { error: String(e) });
  }
}).listen(port, "127.0.0.1", () => console.log(`skyline-label: http://127.0.0.1:${port}  (labels in ${labelDir}; Ctrl-C to stop)`));
