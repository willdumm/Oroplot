// Painting of everything drawn on top of the photo (display and PNG export share this).
import { distColor } from './geo.js';

export const COLORS = {
  detected: '#ffb000',
  model: '#19d3ff',
  draw: '#ff3d81',
  hover: '#fff35c',
  control: '#7CFF6B',
  ridge: '#ff9cf0',
};

function strokePolyline(ctx, pts, close = false) {
  ctx.beginPath();
  pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
  if (close) ctx.closePath();
}

function strokeRows(ctx, rows, step = 1) {
  ctx.beginPath();
  let pen = false;
  for (let x = 0; x < rows.length; x += step) {
    const y = rows[x];
    if (y == null) { pen = false; continue; }
    if (pen) ctx.lineTo(x + 0.5, y); else ctx.moveTo(x + 0.5, y);
    pen = true;
  }
  ctx.stroke();
}

function halo(ctx, k, color, width, draw) {
  ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  ctx.strokeStyle = 'rgba(0,0,0,0.55)'; ctx.lineWidth = (width + 2) * k;
  draw();
  ctx.strokeStyle = color; ctx.lineWidth = width * k;
  draw();
}

/**
 * ctx has an identity transform; `s` maps working px to canvas px; `unit` is device px per
 * nominal line-width unit (dpr on screen, larger for big exports). `o.ox`, `o.oy`: canvas px of the photo's
 * top left corner, for a zoomed view.
 */
export function paintOverlay(ctx, s, st, o) {
  const { W, H } = st;
  const k = o.unit / s;
  ctx.save();
  ctx.setTransform(s, 0, 0, s, o.ox || 0, o.oy || 0);
  ctx.beginPath(); ctx.rect(0, 0, W, H); ctx.clip();

  // Model (skyline + ridges), optionally clipped for swipe compare.
  if (o.showModel && st.model && o.modelOpacity > 0) {
    ctx.save();
    ctx.beginPath(); ctx.rect(0, 0, W * (o.swipe ?? 1), H); ctx.clip();
    ctx.globalAlpha = o.modelOpacity;
    for (const r of st.model.ridges || []) {
      const hot = r === st.ridgeHover && !o.forExport;
      halo(ctx, k, hot ? COLORS.hover : distColor(r.dist_m), hot ? 3.6 : 2, () => { strokePolyline(ctx, r.pts); ctx.stroke(); });
    }
    if (st.model.skyline) halo(ctx, k, COLORS.model, 2.4, () => strokeRows(ctx, st.model.skyline));
    ctx.restore();
  }

  if (o.showSkyline && st.detected) {
    halo(ctx, k, COLORS.detected, 2, () => strokeRows(ctx, st.detected));
  }

  if (o.showDrawings && st.proj) paintDrawings(ctx, k, st, o);

  if (!o.forExport) {
    for (const [i, c] of (st.control || []).entries()) paintControl(ctx, k, c.px, String(i + 1));
    if (st.pendingControl) paintControl(ctx, k, st.pendingControl, '?');
    // Near-ridge hints: the strokes the ridges were dragged onto.
    for (const [i, h] of (st.ridgeHints || []).entries()) {
      halo(ctx, k, COLORS.ridge, 2.4, () => { strokePolyline(ctx, h.stroke); ctx.stroke(); });
      paintControl(ctx, k, h.stroke[0], `R${i + 1}`, COLORS.ridge);
    }
    if (o.showSkyline && st.hints) {
      ctx.save(); ctx.setLineDash([4 * k, 4 * k]); ctx.strokeStyle = 'rgba(255,255,255,0.85)'; ctx.lineWidth = 1.2 * k;
      strokeRows(ctx, st.hints); ctx.restore();
    }
    if (st.trace) paintTrace(ctx, k, st.trace);
    if (o.eraser) {
      ctx.fillStyle = 'rgba(255,60,60,0.22)';
      ctx.fillRect(o.eraser.x - o.eraser.r, 0, o.eraser.r * 2, H);
      ctx.strokeStyle = 'rgba(255,60,60,0.9)'; ctx.lineWidth = k;
      ctx.strokeRect(o.eraser.x - o.eraser.r, 0, o.eraser.r * 2, H);
    }
  }
  ctx.restore();
}

/** The line being drawn: `points` of its vertices are clicked ones, marked with dots. */
function paintTrace(ctx, k, { pts, points, ridge }) {
  const color = ridge ? COLORS.ridge : '#fff';
  if (pts.length > 1) halo(ctx, k, color, 2, () => { strokePolyline(ctx, pts); ctx.stroke(); });
  ctx.fillStyle = color; ctx.strokeStyle = 'rgba(0,0,0,.7)'; ctx.lineWidth = 1.5 * k;
  for (const [x, y] of pts.slice(0, points)) { ctx.beginPath(); ctx.arc(x, y, 3.5 * k, 0, Math.PI * 2); ctx.fill(); ctx.stroke(); }
}

function paintControl(ctx, k, [x, y], label, color = COLORS.control) {
  ctx.lineWidth = 2 * k;
  ctx.strokeStyle = 'rgba(0,0,0,.6)';
  ctx.fillStyle = color;
  ctx.beginPath(); ctx.arc(x, y, 7 * k, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
  ctx.fillStyle = '#000'; ctx.font = `bold ${10 * k}px system-ui, sans-serif`;
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillText(label, x, y + 0.5 * k);
}

function paintDrawings(ctx, k, st, o) {
  // Draw hovered feature last so it sits on top.
  const feats = [...st.proj.features].sort((a, b) => (a.id === st.hoverId) - (b.id === st.hoverId));
  for (const f of feats) {
    const hot = f.id === st.hoverId && !o.forExport;
    const col = hot ? COLORS.hover : COLORS.draw;
    const wid = hot ? 3.6 : 2.6;
    if (f.kind === 'polygon') {
      const ring = f.runs.flatMap((r) => r.pts);
      if (ring.length > 2) {
        ctx.fillStyle = hot ? 'rgba(255,243,92,0.28)' : 'rgba(255,61,129,0.18)';
        strokePolyline(ctx, ring, true); ctx.fill();
      }
    }
    if (f.kind === 'point') {
      for (const r of f.runs) for (const [x, y] of r.pts) {
        ctx.globalAlpha = r.visible ? 1 : 0.5;
        ctx.fillStyle = col; ctx.strokeStyle = 'rgba(0,0,0,.7)'; ctx.lineWidth = 2 * k;
        ctx.beginPath(); ctx.arc(x, y, (hot ? 7 : 5.5) * k, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        if (!r.visible) { ctx.fillStyle = 'rgba(0,0,0,.55)'; ctx.beginPath(); ctx.arc(x, y, 2 * k, 0, 7); ctx.fill(); }
        ctx.globalAlpha = 1;
      }
      continue;
    }
    for (const r of f.runs) {
      if (r.pts.length < 2) continue;
      ctx.save();
      if (r.visible) {
        halo(ctx, k, col, wid, () => { strokePolyline(ctx, r.pts); ctx.stroke(); });
      } else {
        ctx.globalAlpha = 0.55;
        ctx.setLineDash([6 * k, 5 * k]);
        ctx.lineJoin = 'round'; ctx.strokeStyle = col; ctx.lineWidth = (wid - 0.6) * k;
        strokePolyline(ctx, r.pts); ctx.stroke();
      }
      ctx.restore();
    }
  }
}

function segDist(px, py, a, b) {
  const dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy;
  const t = l2 ? Math.max(0, Math.min(1, ((px - a[0]) * dx + (py - a[1]) * dy) / l2)) : 0;
  return Math.hypot(px - (a[0] + t * dx), py - (a[1] + t * dy));
}

/** The model ridge line (from `render`) nearest working px (x, y) within tol, or null. */
export function hitRidge(model, x, y, tol) {
  let best = null, bd = tol;
  for (const r of model?.ridges || []) {
    for (let i = 1; i < r.pts.length; i++) {
      const d = segDist(x, y, r.pts[i - 1], r.pts[i]);
      if (d < bd) { bd = d; best = r; }
    }
  }
  return best;
}

/** Hit test projected features in working px. Returns feature id or null. */
export function hitTest(proj, x, y, tol) {
  if (!proj) return null;
  let best = null, bd = tol;
  for (const f of proj.features) {
    let d = Infinity;
    for (const r of f.runs) {
      if (r.pts.length === 1) d = Math.min(d, Math.hypot(x - r.pts[0][0], y - r.pts[0][1]));
      for (let i = 1; i < r.pts.length; i++) d = Math.min(d, segDist(x, y, r.pts[i - 1], r.pts[i]));
    }
    if (f.kind === 'polygon' && d > bd) {
      const ring = f.runs.flatMap((r) => r.pts);
      let inside = false;
      for (let i = 0, j = ring.length - 1; i < ring.length; j = i++) {
        const [xi, yi] = ring[i], [xj, yj] = ring[j];
        if (yi > y !== yj > y && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) inside = !inside;
      }
      if (inside) d = bd * 0.99; // interior hit, lower priority than edges
    }
    if (d < bd) { bd = d; best = f.id; }
  }
  return best;
}
