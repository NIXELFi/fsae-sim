// Builds what stands on a site -- stands, trees, paddock, walls -- away from
// the page's thread: it is half a second's work on a fast machine and several
// on a slow one, and on the page it would be one long dropped frame. The
// renderer builds it in place if a worker cannot be had (renderer.setSite).

import { buildSiteMeshes, coursePlacement, packStands } from "./sitemesh.js";

let site = null;
self.onmessage = ({ data }) => {
  const { token, trackId, track, lite } = data;
  try {
    const t0 = performance.now();
    if (data.site) site = data.site;
    const m = buildSiteMeshes(site, coursePlacement(site, trackId), track, { lite });
    const out = packStands(m.buildStands()), move = [];
    for (const k in out) for (const a in out[k]) if (ArrayBuffer.isView(out[k][a])) move.push(out[k][a].buffer);
    self.postMessage({ token, out, stats: { ...m.stats, workerMs: Math.round(performance.now() - t0) } }, move);
  } catch (e) {
    self.postMessage({ token, error: String(e?.stack ?? e) });
  }
};
