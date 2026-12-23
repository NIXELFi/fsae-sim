"""Re-trace the free-roam line of data/mis-site.json along the outer wall.

build.py finds the oval ray by ray from the banking, and where the ground beside
the track also rises (the west grandstand, the turn 1 and 2 infield) it picked
the wrong slope: 200 m of the line ran under the stand. The outer wall is the
better witness. This takes the wall lines near a rough hand trace, smooths a
closed curve through them and steps 11 m in, the middle of the racing surface.

    python3 tools/mis_site/retrace_oval.py      (after build.py)
"""
import json, math, pathlib
import numpy as np
from scipy.interpolate import splprep, splev

F = pathlib.Path(__file__).resolve().parents[2] / "data" / "mis-site.json"
K = 2389 / 1500  # the hand trace is in pixels of a 1500 px high ortho
TRACE = [(465, 436), (520, 443), (575, 470), (610, 515), (630, 565), (638, 612), (628, 652), (611, 731), (589, 835),
         (566, 934), (546, 1025), (530, 1081), (504, 1143), (473, 1191), (433, 1228), (394, 1246), (337, 1254), (290,
         1239), (240, 1207), (203, 1155), (180, 1100), (170, 1040), (167, 960), (169, 890), (177, 844), (193, 782),
         (207, 737), (224, 691), (251, 629), (272, 592), (296, 553), (330, 503), (370, 465), (415, 443)]
site = json.loads(F.read_text())
prior = np.array([(x * K, -y * K) for x, y in TRACE])


def closed(pts, smooth, n):
    p = np.vstack([pts, pts[:1]])
    (tck, _) = splprep(p.T, s=smooth, per=True)
    return np.array(splev(np.linspace(0, 1, n, endpoint=False), tck)).T


guide = closed(prior, 0, 1200)
wall = []
for w in site["walls"]["lines"]:
    p = np.array(w["p"])
    for a, b in zip(p[:-1], p[1:]):
        for f in np.arange(0, 1, 2 / max(2, np.hypot(*(b - a)))):
            q = a + (b - a) * f
            d = np.hypot(*(guide - q).T)
            i = int(d.argmin())
            t = guide[(i + 3) % 1200] - guide[i - 3]
            along = abs(np.dot(b - a, t)) / (np.hypot(*(b - a)) * np.hypot(*t) + 1e-9)
            if d[i] < 11 and along > 0.94: wall.append((i, *q))
wall = np.array(wall)
bins = []
for k in range(0, 1200, 12):
    m = (wall[:, 0] >= k) & (wall[:, 0] < k + 12)
    bins.append(np.median(wall[m, 1:], 0) if m.sum() > 2 else guide[k + 6])
seen = sum(((wall[:, 0] >= k) & (wall[:, 0] < k + 12)).sum() > 2 for k in range(0, 1200, 12))
line = closed(np.array(bins), 100 * 4.0, 4000)
t = np.roll(line, -5, 0) - np.roll(line, 5, 0)
t /= np.hypot(*t.T)[:, None]
area = 0.5 * np.sum(line[:, 0] * np.roll(line[:, 1], -1) - np.roll(line[:, 0], -1) * line[:, 1])
if area < 0: line, t = line[::-1], -t[::-1]          # anticlockwise, the race direction
line = line + np.stack([-t[:, 1], t[:, 0]], 1) * 11.0  # left is the infield
seg = np.r_[0, np.cumsum(np.hypot(*np.diff(np.vstack([line, line[:1]]), axis=0).T))]
P = np.vstack([line, line[:1]])
s = np.arange(0, seg[-1] - 1.5, 3.0)
out = np.stack([np.interp(s, seg, P[:, 0]), np.interp(s, seg, P[:, 1])], 1)
site["freeRoam"]["centerline"] = np.round(out, 2).tolist()
site["freeRoam"]["lengthM"] = round(float(seg[-1]), 1)
F.write_text(json.dumps(site, separators=(",", ":")))
print(f"{len(out)} points, {seg[-1]:.0f} m, wall seen in {seen} of 100 stretches")
