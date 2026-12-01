"""Osteotomy Planner numeric engine (py -3.10, numpy + scipy).

Resident server: `py -3.10 osp_engine.py --serve`. One JSON request per line on
stdin, one JSON answer per line on stdout; failures are
{"error": ..., "user_error": bool}. See SPEC.md, "Engine protocol".
Meshes arrive as raw little-endian files (float64 xyz, int32 triangles).
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


class UserError(Exception):
    pass


def _unit(v):
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    if n < 1e-12:
        raise UserError('zero-length direction')
    return v / n


# ---------------------------------------------------------------- mesh + ray

class Mesh:
    """Triangle mesh with outward winding and a uniform-grid ray locator."""

    BIG_SPAN = 6        # triangles spanning more cells than this are tested on every ray
    CHUNK = 24          # cells gathered per step along a ray

    def __init__(self, V, F):
        V = np.ascontiguousarray(V, float).reshape(-1, 3)
        F = np.ascontiguousarray(F, np.int32).reshape(-1, 3)
        if len(F) == 0:
            raise UserError('empty mesh')
        if self._signed_volume(V, F) < 0:
            F = np.ascontiguousarray(F[:, ::-1])
        self.V, self.F = V, F
        self.lo, self.hi = V.min(0), V.max(0)
        self._build_grid()

    @staticmethod
    def _signed_volume(V, F, chunk=400000):
        s = 0.0
        for i in range(0, len(F), chunk):
            f = F[i:i + chunk]
            a, b, c = V[f[:, 0]], V[f[:, 1]], V[f[:, 2]]
            s += float(np.einsum('ij,ij->i', a, np.cross(b, c)).sum())
        return s

    # -- grid
    def _build_grid(self):
        V, F = self.V, self.F
        A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
        tlo = np.minimum(np.minimum(A, B), C)
        thi = np.maximum(np.maximum(A, B), C)
        edge = float(np.linalg.norm(B - A, axis=1).mean())
        del A, B, C
        ext = np.maximum(self.hi - self.lo, 1e-6) * (1 + 1e-9)
        cell = max(1.5 * edge, (float(np.prod(ext)) / 6e6) ** (1 / 3), 1e-3)
        while True:
            n = np.maximum(np.ceil(ext / cell).astype(np.int64), 1)
            if float(np.prod(n)) <= 8e6:
                break
            cell *= 1.25
        self.cell, self.n, self.g0 = cell, n, self.lo.copy()
        ci = np.clip(np.floor((tlo - self.g0) / cell).astype(np.int64), 0, n - 1)
        cj = np.clip(np.floor((thi - self.g0) / cell).astype(np.int64), 0, n - 1)
        span = cj - ci + 1
        big = span.max(1) > self.BIG_SPAN
        self.big = np.nonzero(big)[0].astype(np.int32)
        small = np.nonzero(~big)[0]
        keys, ids = [], []
        ny, nz = int(n[1]), int(n[2])
        for dx in range(int(span[small, 0].max()) if len(small) else 0):
            s1 = small[span[small, 0] > dx]
            for dy in range(int(span[s1, 1].max()) if len(s1) else 0):
                s2 = s1[span[s1, 1] > dy]
                for dz in range(int(span[s2, 2].max()) if len(s2) else 0):
                    s3 = s2[span[s2, 2] > dz]
                    keys.append(((ci[s3, 0] + dx) * ny + (ci[s3, 1] + dy)) * nz + ci[s3, 2] + dz)
                    ids.append(s3)
        keys = np.concatenate(keys)
        ids = np.concatenate(ids).astype(np.int32)
        order = np.argsort(keys, kind='stable')
        self.tri_sorted = ids[order]
        counts = np.bincount(keys, minlength=int(np.prod(n)))
        self.starts = np.zeros(len(counts) + 1, np.int64)
        np.cumsum(counts, out=self.starts[1:])

    # -- ray
    def ray(self, o, d, tmin=1e-9, want_t=False):
        """First hit of o + t d (t > tmin): (point, unit face normal) or None."""
        o = np.asarray(o, float)
        d = np.asarray(d, float)
        d = d / np.linalg.norm(d)
        ds = np.where(np.abs(d) < 1e-12, 1e-12, d)
        g0, g1 = self.g0, self.g0 + self.n * self.cell
        ta, tb = (g0 - o) / ds, (g1 - o) / ds
        tnear = max(float(np.minimum(ta, tb).max()), 0.0)
        tfar = float(np.maximum(ta, tb).min())
        if tnear > tfar:
            return None
        ts = [np.array([tnear, tfar])]
        for a in range(3):
            pa = (o[a] + tnear * ds[a] - g0[a]) / self.cell
            pb = (o[a] + tfar * ds[a] - g0[a]) / self.cell
            lo_k, hi_k = sorted((int(np.floor(pa)), int(np.floor(pb))))
            if hi_k > lo_k:
                planes = np.arange(lo_k + 1, hi_k + 1)
                ts.append((g0[a] + planes * self.cell - o[a]) / ds[a])
        ts = np.sort(np.concatenate(ts))
        mids = 0.5 * (ts[:-1] + ts[1:])
        pts = o + mids[:, None] * ds
        c = np.clip(np.floor((pts - g0) / self.cell).astype(np.int64), 0, self.n - 1)
        cid = (c[:, 0] * self.n[1] + c[:, 1]) * self.n[2] + c[:, 2]
        V, F = self.V, self.F
        best_t, best_tri = np.inf, -1
        first = True
        for k in range(0, len(cid), self.CHUNK):
            cc = cid[k:k + self.CHUNK]
            tend = ts[min(k + self.CHUNK, len(cid))]
            s, e = self.starts[cc], self.starts[cc + 1]
            cnt = e - s
            tot = int(cnt.sum())
            parts = []
            if tot:
                off = np.cumsum(cnt) - cnt
                parts.append(self.tri_sorted[np.repeat(s - off, cnt) + np.arange(tot)])
            if first and len(self.big):
                parts.append(self.big)
            first = False
            if parts:
                tr = np.concatenate(parts) if len(parts) > 1 else parts[0]
                A = V[F[tr, 0]]
                e1 = V[F[tr, 1]] - A
                e2 = V[F[tr, 2]] - A
                p = np.cross(d, e2)
                det = np.einsum('ij,ij->i', e1, p)
                ok = np.abs(det) > 1e-14
                det = np.where(ok, det, 1.0)
                tv = o - A
                u = np.einsum('ij,ij->i', tv, p) / det
                q = np.cross(tv, e1)
                v = np.einsum('j,ij->i', d, q) / det
                t = np.einsum('ij,ij->i', e2, q) / det
                ok &= (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > tmin)
                if ok.any():
                    t = np.where(ok, t, np.inf)
                    j = int(np.argmin(t))
                    if t[j] < best_t:
                        best_t, best_tri = float(t[j]), int(tr[j])
            if best_t <= tend + 1e-9:
                break
        if best_tri < 0:
            return None
        a, b, c3 = V[F[best_tri]]
        nrm = np.cross(b - a, c3 - a)
        nrm = nrm / max(np.linalg.norm(nrm), 1e-300)
        hit = o + best_t * d
        return (hit, nrm, best_t) if want_t else (hit, nrm)

    # -- neighbourhood helpers (outline / plate)
    def vertex_normals(self, face_ids):
        """Area-weighted vertex normals from the given faces (dict-free: full-size array)."""
        V, F = self.V, self.F
        f = F[face_ids]
        a, b, c = V[f[:, 0]], V[f[:, 1]], V[f[:, 2]]
        fn = np.cross(b - a, c - a)
        N = np.zeros_like(V)
        for k in range(3):
            for ax in range(3):
                N[:, ax] += np.bincount(f[:, k], weights=fn[:, ax], minlength=len(V))
        n = np.linalg.norm(N, axis=1)
        return N / np.where(n > 1e-300, n, 1.0)[:, None]


MESHES = {}
CASE = {}


def _mesh(name):
    if name not in MESHES:
        raise UserError('mesh %r is not loaded' % (name,))
    return MESHES[name]


# --------------------------------------------------------------------- frame

def _basis(n):
    n = _unit(n)
    ref = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e1 = _unit(np.cross(n, ref))
    return e1, np.cross(n, e1)


def compute_case(prox, dist_final, pre, post, ulna, side):
    if side not in ('R', 'L'):
        raise UserError("side must be 'R' or 'L'")
    s = 1.0 if side == 'R' else -1.0
    Vpre = pre.V
    c = Vpre.mean(0)
    w, E = np.linalg.eigh(np.cov((Vpre - c).T))
    z = E[:, 2]
    if (dist_final.V.mean(0) - c) @ z < 0:
        z = -z
    Vp = post.V
    zp = Vp @ z
    zr = float(zp.max())
    tip = Vp[int(np.argmax(zp))]

    def sl(A, lo, hi):
        t = A @ z
        return A[(t > lo) & (t < hi)]

    def perp(r):
        r = r - (r @ z) * z
        return _unit(r)

    seg = sl(Vp, zr - 25, zr - 15)
    if len(seg) == 0:
        raise UserError('post-op bone has no points 15-25 mm from its distal tip')
    r_no = perp(tip - seg.mean(0))
    r_ul, check = None, None
    if ulna is not None:
        rs, us = sl(Vp, zr - 40, zr - 10), sl(ulna.V, zr - 40, zr - 10)
        if len(rs) == 0 or len(us) == 0:
            raise UserError('ulna or post-op bone missing in the slice 10-40 mm from the tip')
        r_ul = perp(rs.mean(0) - us.mean(0))
        check = float(np.degrees(np.arccos(np.clip(r_ul @ r_no, -1, 1))))
    r = r_ul if r_ul is not None else r_no
    v = s * np.cross(z, r)
    pz = prox.V @ z
    ost = prox.V[pz > pz.max() - 2].mean(0)
    F3 = np.stack([r, v, z])
    sd = (Vp[(zp > zr - 25) & (zp < zr - 15)] - tip) @ F3.T
    oz = float(ost @ z)
    ss = (prox.V[(pz > oz - 25) & (pz < oz - 15)] - ost) @ F3.T
    if len(ss) == 0:
        raise UserError('proximal fragment has no points 15-25 mm from the osteotomy')
    dims = {'dist_r': float(np.ptp(sd[:, 0])), 'dist_v': float(np.ptp(sd[:, 1])),
            'shaft_r': float(np.ptp(ss[:, 0])), 'shaft_v': float(np.ptp(ss[:, 1])),
            'ost_from_tip_z': float((ost - tip) @ z)}
    return {'r': r, 'v': v, 'z': z, 'tip': tip, 'ost': ost, 'side': side,
            'dims': dims, 'radial_check_deg': check}


def op_case(req):
    for k in ('prox', 'dist_final', 'pre', 'post'):
        _mesh(req[k])
    ul = req.get('ulna')
    res = compute_case(_mesh(req['prox']), _mesh(req['dist_final']), _mesh(req['pre']),
                       _mesh(req['post']), _mesh(ul) if ul else None, req.get('side', 'R'))
    res['names'] = {'prox': req['prox'], 'dist_final': req['dist_final'],
                    'pre': req['pre'], 'post': req['post']}
    CASE.clear()
    CASE.update(res)
    return {'frame': {k: res[k].tolist() for k in ('r', 'v', 'z', 'tip', 'ost')},
            'dims': res['dims'], 'radial_check_deg': res['radial_check_deg']}


# ------------------------------------------------------------- chord/propose

def chord_len(mesh, p0, d, margin):
    d = _unit(d)
    h = mesh.ray(np.asarray(p0, float) + 0.02 * d, d, want_t=True)
    if h is None:
        return None
    return float(h[2] + 0.02 - margin)


def op_propose(req):
    if not CASE:
        raise UserError('no case computed: run the case op first')
    tpl = req.get('template')
    if not tpl:
        with open(os.path.join(HERE, 'osp_template.json'), encoding='utf-8') as fh:
            tpl = json.load(fh)
    rw = tpl.get('ref_widths', {})
    dm = CASE['dims']

    def ratio(key):
        a, b = dm.get(key), rw.get(key)
        return float(a) / float(b) if a and b else 1.0

    scale = {'tip': (ratio('dist_r'), ratio('dist_v')), 'ost': (ratio('shaft_r'), ratio('shaft_v'))}
    F3 = np.stack([CASE['r'], CASE['v'], CASE['z']])
    names = CASE['names']
    out = []
    for ln in tpl['lines']:
        org = CASE[ln['origin']]
        kr, kv = scale[ln['origin']]
        st = np.asarray(ln['start'], float) * np.array([kr, kv, 1.0])
        start = org + st @ F3
        d = _unit(np.asarray(ln['dir'], float) @ F3)
        mesh = _mesh(names['dist_final'] if ln['fragment'] == 'distal' else names['prox'])
        h = mesh.ray(start - 20.0 * d, d)
        if h is None:
            p0, entry = start, 'template'
        else:
            p0, entry = h[0], 'ray'
        length = float(ln['len'])
        rule = ln.get('len_rule', 'fixed')
        if rule in ('bicortical', 'unicortical'):
            ch = chord_len(mesh, p0, d, 1.0)
            if ch is not None:
                length = max(8.0, float(np.floor(ch / 2.0) * 2.0))
        p1 = p0 + length * d
        out.append({'id': ln['id'], 'fragment': ln['fragment'], 'role': ln.get('role', 'screw'),
                    'kind': ln.get('kind', 'locking'), 'p0': p0.tolist(), 'p1': p1.tolist(),
                    'len': length, 'entry': entry})
    return {'lines': out}


# ------------------------------------------------------------ outline / plate

def _resample_closed(P, n):
    Q = np.vstack([P, P[:1]])
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))]
    t = np.linspace(0.0, s[-1], n, endpoint=False)
    return np.stack([np.interp(t, s, Q[:, k]) for k in range(Q.shape[1])], 1)


def _smooth_closed(P, sigma_pts):
    n = len(P)
    h = int(min(n // 2 - 1, max(1, round(3 * sigma_pts))))
    k = np.exp(-0.5 * (np.arange(-h, h + 1) / sigma_pts) ** 2)
    k /= k.sum()
    pad = np.vstack([P[-h:], P, P[:h]])
    return np.stack([np.convolve(pad[:, a], k, mode='valid') for a in range(P.shape[1])], 1)


def op_outline(req):
    from scipy.spatial import ConvexHull
    mesh = _mesh(req['name'])
    n = _unit(req['normal'])
    margin = float(req.get('margin', 3.6))
    Q = np.asarray(req['points'], float)
    if len(Q) < 3:
        raise UserError('the outline needs at least 3 points')
    e1, e2 = _basis(n)
    B = np.stack([e1, e2])
    P2 = Q @ B.T
    ang = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    ring = margin * np.stack([np.cos(ang), np.sin(ang)], 1)
    cloud = (P2[:, None, :] + ring[None, :, :]).reshape(-1, 2)
    hull = cloud[ConvexHull(cloud).vertices]
    dense = _resample_closed(hull, 240)
    per = float(np.linalg.norm(np.diff(np.vstack([dense, dense[:1]]), axis=0), axis=1).sum())
    sig = max(1.0, 2.0 / (per / 240))       # about 2 mm of arc
    sm = _smooth_closed(dense, sig)
    loop2 = _resample_closed(sm, 40)
    top = float((mesh.V @ n).max()) + 5.0
    cen = loop2.mean(0)
    pts = []
    for p in loop2:
        hit = None
        for k in range(60):
            q = cen + (p - cen) * (1.0 - k * 0.5 / max(np.linalg.norm(p - cen), 1e-9))
            o = q[0] * e1 + q[1] * e2 + top * n
            hit = mesh.ray(o, -n)
            if hit is not None:
                break
        if hit is not None:
            pts.append(hit[0])
    if len(pts) < 8:
        raise UserError('the outline does not meet the bone along the given normal')
    return {'loop': np.asarray(pts).tolist()}


def _in_poly(P, poly):
    x, y = P[:, 0], P[:, 1]
    ins = np.zeros(len(P), bool)
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi, xj, yj = poly[i, 0], poly[i, 1], poly[j, 0], poly[j, 1]
        cond = (yi > y) != (yj > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            xc = (xj - xi) * (y - yi) / (yj - yi) + xi
        ins ^= cond & (x < xc)
        j = i
    return ins


def op_plate(req):
    mesh = _mesh(req['name'])
    n = _unit(req['normal'])
    c, t = float(req['c']), float(req['t'])
    loop = np.asarray(req['loop'], float)
    e1, e2 = _basis(n)
    B = np.stack([e1, e2])
    poly = loop @ B.T
    V, F = mesh.V, mesh.F
    lo, hi = poly.min(0) - 3.0, poly.max(0) + 3.0
    P2 = V @ B.T
    vin = ((P2 >= lo) & (P2 <= hi)).all(1)
    cand = np.nonzero(vin[F].any(1))[0]
    if len(cand) == 0:
        raise UserError('the loop does not overlap the bone')
    VN = mesh.vertex_normals(cand)
    f = F[cand]
    a, b, cc = V[f[:, 0]], V[f[:, 1]], V[f[:, 2]]
    fn = np.cross(b - a, cc - a)
    cen2 = ((a + b + cc) / 3.0) @ B.T
    keep = _in_poly(cen2, poly) & (fn @ n > 0)
    f = f[keep]
    if len(f) == 0:
        raise UserError('no bone surface facing the normal inside the loop')
    used, inv = np.unique(f, return_inverse=True)
    f = inv.reshape(-1, 3).astype(np.int64)
    X, N = V[used], VN[used]
    h = float(req.get('h', 0.7))
    if h > 0:
        # preview only: vertex clustering on an h-mm grid keeps it light for custom graphics
        cell = np.floor(X / h).astype(np.int64)
        _, cid = np.unique(cell, axis=0, return_inverse=True)
        cid = cid.reshape(-1)
        k = cid.max() + 1
        cnt = np.bincount(cid, minlength=k).astype(float)[:, None]
        Xc = np.zeros((k, 3))
        Nc = np.zeros((k, 3))
        np.add.at(Xc, cid, X)
        np.add.at(Nc, cid, N)
        X = Xc / cnt
        N = Nc / np.maximum(np.linalg.norm(Nc, axis=1), 1e-12)[:, None]
        f = cid[f]
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
        _, ui = np.unique(np.sort(f, 1), axis=0, return_index=True)
        f = f[np.sort(ui)]
    m = len(X)
    verts = np.vstack([X + c * N, X + (c + t) * N])
    E = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    key = np.minimum(E[:, 0], E[:, 1]) * m + np.maximum(E[:, 0], E[:, 1])
    _, first, cnt = np.unique(key, return_index=True, return_counts=True)
    be = E[first[cnt == 1]]
    ia, ib = be[:, 0], be[:, 1]
    rim = np.concatenate([np.stack([ia, ib, ib + m], 1), np.stack([ia, ib + m, ia + m], 1)])
    tris = np.vstack([f[:, ::-1], f + m, rim])
    return {'verts': verts.tolist(), 'tris': tris.tolist()}


# ---------------------------------------------------------------------- serve

def handle(req):
    op = req.get('op')
    if op == 'load':
        V = np.fromfile(req['coords'], '<f8').reshape(-1, 3)
        F = np.fromfile(req['tris'], '<i4').reshape(-1, 3)
        MESHES[req['name']] = Mesh(V, F)
        return {'ok': True, 'n_tris': int(len(F))}
    if op == 'case':
        return op_case(req)
    if op == 'propose':
        return op_propose(req)
    if op == 'ray':
        h = _mesh(req['name']).ray(req['o'], req['d'])
        return {'hit': None, 'n': None} if h is None else {'hit': h[0].tolist(), 'n': h[1].tolist()}
    if op == 'chord':
        return {'len': chord_len(_mesh(req['name']), req['p0'], req['d'], float(req.get('margin', 0.0)))}
    if op == 'outline':
        return op_outline(req)
    if op == 'plate':
        return op_plate(req)
    raise UserError('unknown op %r' % (op,))


def serve():
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            req = json.loads(line)
            if req.get('op') == 'quit':
                break
            out = handle(req)
        except UserError as exc:
            out = {'error': str(exc), 'user_error': True}
        except Exception as exc:
            out = {'error': '%s: %s' % (type(exc).__name__, exc), 'user_error': False}
        sys.stdout.write(json.dumps(out) + '\n')
        sys.stdout.flush()


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--serve':
        serve()
    else:
        print('usage: py -3.10 osp_engine.py --serve')
