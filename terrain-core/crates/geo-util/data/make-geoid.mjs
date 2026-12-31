// Makes egm2008-30min.i16 from GeographicLib's 5' grid of EGM2008 (a model of the US National
// Geospatial-Intelligence Agency, in the public domain):
//   https://downloads.sourceforge.net/project/geographiclib/geoids-distrib/egm2008-5.tar.bz2
//   node make-geoid.mjs geoids/egm2008-5.pgm
// Every 6th sample, little-endian centimetres, rows from 90 S, columns from 180 W. Read
// bilinearly it is within 0.22 m (RMS) of the 5' grid, 6.5 m at worst, and over 2 m off on
// 0.07% of the Earth; every degree would be 15 m off at worst, in high mountains.
import { readFileSync, writeFileSync } from 'node:fs';
const EVERY = 6;
const pgm = readFileSync(process.argv[2]);
const head = /^P5\n((?:#.*\n)+)(\d+)\s+(\d+)\n65535\n/.exec(pgm.toString('latin1', 0, 4096));
const [width, height] = [Number(head[2]), Number(head[3])];
const [offset, scale] = ['Offset', 'Scale'].map((k) => Number(new RegExp(`# ${k} (\\S+)`).exec(head[1])[1]));
// The 5' grid has rows from 90 N and columns from 0 E.
const metres = (row, col) => offset + scale * pgm.readUInt16BE(head[0].length + 2 * (row * width + (col % width)));
const [rows, cols] = [(height - 1) / EVERY + 1, width / EVERY];
const out = Buffer.alloc(2 * rows * cols);
for (let r = 0; r < rows; r++) {
  for (let c = 0; c < cols; c++) {
    out.writeInt16LE(Math.round(100 * metres(height - 1 - r * EVERY, c * EVERY + width / 2)), 2 * (r * cols + c));
  }
}
writeFileSync(new URL('egm2008-30min.i16', import.meta.url), out);
