// Plan view of the selected course for the launch screen: centreline, cones,
// start gate and the direction of travel. Drawn once per course change.

/** Fit a track's plan into w by h: returns the point transform and its scale. */
function fit(track, w, h, pad) {
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const [x, y] of track.center) {
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  const k = Math.min((w - pad * 2) / Math.max(1, maxX - minX), (h - pad * 2) / Math.max(1, maxY - minY));
  const cx = (minX + maxX) / 2, cy = (minY + maxY) / 2;
  return { k, P: (x, y) => [w / 2 + (x - cx) * k, h / 2 - (y - cy) * k] };
}
function surface(canvas) {
  const dpr = Math.min(devicePixelRatio || 1, 2), w = canvas.clientWidth || 320, h = canvas.clientHeight || 130;
  canvas.width = Math.floor(w * dpr); canvas.height = Math.floor(h * dpr);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, w, h);
  ctx.lineCap = "round"; ctx.lineJoin = "round";
  return { ctx, w, h };
}
function trace(ctx, track, P) {
  ctx.beginPath();
  for (let i = 0; i < track.center.length; i += 2) {
    const [x, y] = P(track.center[i][0], track.center[i][1]);
    i === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y);
  }
  if (track.closed) ctx.closePath();
}

/** The course as one black line, for the list. */
export function drawCourseIcon(canvas, track) {
  if (!track?.center?.length) return;
  const { ctx, w, h } = surface(canvas), { P } = fit(track, w, h, 2);
  trace(ctx, track, P);
  ctx.strokeStyle = getComputedStyle(canvas).color; ctx.lineWidth = 1.6; ctx.stroke();
}
