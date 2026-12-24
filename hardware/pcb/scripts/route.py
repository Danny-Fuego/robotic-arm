#!/usr/bin/env python3
"""Small 2-layer grid router (A*, 8-direction, turn + via penalties) for the arm boards.
Reads the placed .kicad_pcb, routes every multi-pad net, writes tracks/vias back.
usage: route.py <board-name> [net order...]
"""
import sys, heapq, math
import numpy as np
from scipy.ndimage import binary_dilation
import pcbnew as P

G = 0.25                      # grid mm
TW, CL, VD, VDR = 0.4, 0.25, 0.8, 0.4   # track width, clearance, via dia, via drill
EDGE = 0.5
OX = OY = 100.0
VIA_COST, TURN_COST = 12.0, 0.6

name = sys.argv[1]
path = f"/home/claude/pcb/{name}/{name}.kicad_pcb"
b = P.LoadBoard(path)
for t in list(b.GetTracks()):
    b.Remove(t)

bb = b.GetBoardEdgesBoundingBox()
W = P.ToMM(bb.GetRight()) - OX
H = P.ToMM(bb.GetBottom()) - OY
NX, NY = int(round(W / G)) + 1, int(round(H / G)) + 1


def disk(r):
    n = int(math.ceil(r))
    y, x = np.ogrid[-n:n + 1, -n:n + 1]
    return x * x + y * y <= r * r + 1e-9


# occupancy per net: occ[net] -> bool array [2, NX, NY]
occ = {}
pads_by_net = {}
hole_mask = np.zeros((NX, NY), bool)
xs = np.arange(NX) * G
ys = np.arange(NY) * G


def raster_rect(x1, y1, x2, y2):
    m = np.zeros((NX, NY), bool)
    i1, i2 = max(0, int(math.floor(x1 / G))), min(NX - 1, int(math.ceil(x2 / G)))
    j1, j2 = max(0, int(math.floor(y1 / G))), min(NY - 1, int(math.ceil(y2 / G)))
    m[i1:i2 + 1, j1:j2 + 1] = True
    return m


def inside_rect(x1, y1, x2, y2):
    """grid cells whose centre lies strictly inside the rect"""
    m = np.zeros((NX, NY), bool)
    ii = np.where((xs > x1) & (xs < x2))[0]
    jj = np.where((ys > y1) & (ys < y2))[0]
    if len(ii) and len(jj):
        m[ii[0]:ii[-1] + 1, jj[0]:jj[-1] + 1] = True
    return m


for f in b.GetFootprints():
    for p in f.Pads():
        r = p.GetBoundingBox()
        x1, y1 = P.ToMM(r.GetLeft()) - OX, P.ToMM(r.GetTop()) - OY
        x2, y2 = P.ToMM(r.GetRight()) - OX, P.ToMM(r.GetBottom()) - OY
        net = p.GetNetname()
        if p.GetAttribute() == P.PAD_ATTRIB_NPTH:
            hole_mask |= raster_rect(x1, y1, x2, y2)
            continue
        layers = [0, 1] if p.GetAttribute() == P.PAD_ATTRIB_PTH else [0 if p.IsOnLayer(P.F_Cu) else 1]
        m = raster_rect(x1, y1, x2, y2)
        o = occ.setdefault(net, np.zeros((2, NX, NY), bool))
        for L in layers:
            o[L] |= m
        cx, cy = P.ToMM(p.GetPosition().x) - OX, P.ToMM(p.GetPosition().y) - OY
        ins = inside_rect(x1 + 0.1, y1 + 0.1, x2 - 0.1, y2 - 0.1)
        if not ins.any():
            ins[int(round(cx / G)), int(round(cy / G))] = True
        pads_by_net.setdefault(net, []).append(dict(ref=f"{f.GetReference()}.{p.GetNumber()}",
                                                    c=(cx, cy), cells=ins, layers=layers, pad=p))

edge_block = np.ones((NX, NY), bool)
e = int(math.ceil((EDGE + TW / 2) / G))
edge_block[e:NX - e, e:NY - e] = False
hole_block = binary_dilation(hole_mask, disk((TW / 2 + CL) / G + 1))

R_T = (TW / 2 + CL) / G            # other-net copper -> track centre
R_V = (VD / 2 + CL) / G            # other-net copper -> via centre
TRK_HALF = (TW / 2) / G

nets_routed = {}
tracks_out = []     # (net, layer, [(i,j)...])
vias_out = []       # (net, i, j)

DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]


def blocked_maps(net):
    other = np.zeros((2, NX, NY), bool)
    for n, o in occ.items():
        if n != net:
            other |= o
    bt = np.stack([binary_dilation(other[L], disk(R_T)) for L in (0, 1)])
    bv = binary_dilation(other[0] | other[1], disk(R_V))
    for L in (0, 1):
        bt[L] |= edge_block | hole_block
    bv |= edge_block | hole_block | binary_dilation(hole_mask, disk((VD / 2 + CL) / G + 1))
    return bt, bv


def astar(sources, targets, bt, bv):
    """sources/targets: bool [2,NX,NY]. returns list of (L,i,j)"""
    tgt = np.argwhere(targets)
    tx, ty = tgt[:, 1], tgt[:, 2]

    def h(i, j):
        d = np.min(np.maximum(abs(tx - i), abs(ty - j)) + 0.414 * np.minimum(abs(tx - i), abs(ty - j)))
        return d

    # cheap heuristic: distance to target bbox centre-ish (admissible lower bound via min over set, cached)
    hcache = {}
    best = {}
    pq = []
    for L, i, j in np.argwhere(sources):
        s = (L, i, j, -1)
        best[s] = 0.0
        key = (i, j)
        if key not in hcache:
            hcache[key] = h(i, j)
        heapq.heappush(pq, (hcache[key], 0.0, s, None))
    parent = {}
    while pq:
        fcost, g, s, par = heapq.heappop(pq)
        if s in parent:
            continue
        parent[s] = par
        L, i, j, d = s
        if targets[L, i, j]:
            out = []
            while s is not None:
                out.append(s[:3]); s = parent[s]
            return out[::-1]
        # moves
        for k, (di, dj) in enumerate(DIRS):
            ni, nj = i + di, j + dj
            if not (0 <= ni < NX and 0 <= nj < NY):
                continue
            if bt[L, ni, nj] and not targets[L, ni, nj]:
                continue
            if di and dj and ((bt[L, i + di, j] and not targets[L, i + di, j]) or
                              (bt[L, i, j + dj] and not targets[L, i, j + dj])):
                continue
            c = 1.4142 if di and dj else 1.0
            if d != -1 and d != k:
                c += TURN_COST
            # layer preference: F.Cu horizontal, B.Cu vertical
            if (L == 0 and dj and not di) or (L == 1 and di and not dj):
                c += 0.15
            ns = (L, ni, nj, k)
            ng = g + c
            if ng < best.get(ns, 1e18):
                best[ns] = ng
                key = (ni, nj)
                if key not in hcache:
                    hcache[key] = h(ni, nj)
                heapq.heappush(pq, (ng + hcache[key], ng, ns, s))
        # via
        if not bv[i, j]:
            ns = (1 - L, i, j, -1)
            ng = g + VIA_COST
            if ng < best.get(ns, 1e18) and not (bt[1 - L, i, j] and not targets[1 - L, i, j]):
                best[ns] = ng
                heapq.heappush(pq, (ng + hcache[(i, j)], ng, ns, s))
    return None


def mark(net, path_cells):
    o = occ.setdefault(net, np.zeros((2, NX, NY), bool))
    m = np.zeros((2, NX, NY), bool)
    for L, i, j in path_cells:
        m[L, i, j] = True
    for L in (0, 1):
        o[L] |= binary_dilation(m[L], disk(TRK_HALF + 0.5))
    # vias occupy both layers
    for a, c in zip(path_cells, path_cells[1:]):
        if a[0] != c[0]:
            v = np.zeros((NX, NY), bool); v[a[1], a[2]] = True
            v = binary_dilation(v, disk(VD / 2 / G + 0.5))
            o[0] |= v; o[1] |= v


order = sys.argv[2:] or sorted(pads_by_net, key=lambda n: len(pads_by_net[n]))
failed = []
for net in order:
    pads = pads_by_net.get(net, [])
    if len(pads) < 2 or net.startswith("unconnected") or net == "":
        continue
    bt, bv = blocked_maps(net)
    # prim order by distance
    done = [pads[0]]
    todo = pads[1:]
    tree = np.zeros((2, NX, NY), bool)
    for L in pads[0]["layers"]:
        tree[L] |= pads[0]["cells"]
    while todo:
        todo.sort(key=lambda p: min(math.dist(p["c"], q["c"]) for q in done))
        p = todo.pop(0)
        tg = np.zeros((2, NX, NY), bool)
        for L in p["layers"]:
            tg[L] |= p["cells"]
        res = astar(tree, tg, bt, bv)
        if res is None:
            failed.append((net, p["ref"]))
            done.append(p)
            continue
        tracks_out.append((net, res, p, done))
        for L, i, j in res:
            tree[L, i, j] = True
        for L in p["layers"]:
            tree[L] |= p["cells"]
        mark(net, res)
        bt, bv = blocked_maps(net)
        done.append(p)
    print(f"{net}: {len(pads)} pads routed", flush=True)

print("FAILED:", failed)

# ---- write back
def pt(i, j):
    return P.VECTOR2I(P.FromMM(float(OX + int(i) * G)), P.FromMM(float(OY + int(j) * G)))


LAY = [P.F_Cu, P.B_Cu]
nseg = nvia = 0
for net, res, p, _ in tracks_out:
    ni = b.FindNet(net)
    # split into same-layer runs
    runs, cur = [], [res[0]]
    for a in res[1:]:
        if a[0] != cur[-1][0]:
            runs.append(cur)
            v = P.PCB_VIA(b); v.SetPosition(pt(a[1], a[2])); v.SetWidth(P.FromMM(VD)); v.SetDrill(P.FromMM(VDR))
            v.SetNet(ni); b.Add(v); nvia += 1
            cur = [a]
        else:
            cur.append(a)
    runs.append(cur)
    for run in runs:
        L = run[0][0]
        # compress collinear points
        pts = [run[0][1:]]
        for k in range(1, len(run) - 1):
            a, m, c = run[k - 1][1:], run[k][1:], run[k + 1][1:]
            if (m[0] - a[0], m[1] - a[1]) != (c[0] - m[0], c[1] - m[1]):
                pts.append(m)
        if len(run) > 1:
            pts.append(run[-1][1:])
        for a, c in zip(pts, pts[1:]):
            t = P.PCB_TRACK(b); t.SetStart(pt(*a)); t.SetEnd(pt(*c)); t.SetWidth(P.FromMM(TW))
            t.SetLayer(LAY[L]); t.SetNet(ni); b.Add(t); nseg += 1
    # stub from last cell to the target pad centre, and from first cell to nearest pad centre if inside a pad
    for cell in (res[-1], res[0]):
        L, i, j = cell
        for q in pads_by_net[net]:
            if L in q["layers"] and q["cells"][i, j]:
                c = P.VECTOR2I(P.FromMM(float(OX + q["c"][0])), P.FromMM(float(OY + q["c"][1])))
                if c != pt(i, j):
                    t = P.PCB_TRACK(b); t.SetStart(pt(i, j)); t.SetEnd(c); t.SetWidth(P.FromMM(TW))
                    t.SetLayer(LAY[L]); t.SetNet(ni); b.Add(t); nseg += 1
                break
print("segments", nseg, "vias", nvia)
b.Save(path)
