"""Rigid-link maths for Osteotomy Planner. Stdlib only (Fusion's Python has no numpy).

T is a 4x4 row-major list of 16 floats mapping a point of the fragment in its FINAL
(planned) position to the same material point in its INITIAL position. Units follow the
caller (the core passes centimetres, Fusion's internal unit).
"""
import hashlib
import json
import math
import random

I4 = [1.0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 1.0]


def apply(T, p):
    x, y, z = p
    return (T[0] * x + T[1] * y + T[2] * z + T[3],
            T[4] * x + T[5] * y + T[6] * z + T[7],
            T[8] * x + T[9] * y + T[10] * z + T[11])


def mul(A, B):
    return [sum(A[4 * r + k] * B[4 * k + c] for k in range(4)) for r in range(4) for c in range(4)]


def invert(T):
    R = [T[0], T[1], T[2], T[4], T[5], T[6], T[8], T[9], T[10]]
    t = (T[3], T[7], T[11])
    Rt = [R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]]
    ti = [-(Rt[3 * r] * t[0] + Rt[3 * r + 1] * t[1] + Rt[3 * r + 2] * t[2]) for r in range(3)]
    return [Rt[0], Rt[1], Rt[2], ti[0], Rt[3], Rt[4], Rt[5], ti[1], Rt[6], Rt[7], Rt[8], ti[2],
            0.0, 0.0, 0.0, 1.0]


def _jacobi(A, n):
    """Eigen-decomposition of a symmetric n x n (list of lists). Returns (vals, vecs as cols)."""
    a = [row[:] for row in A]
    v = [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]
    for _sweep in range(100):
        off = sum(a[i][j] ** 2 for i in range(n) for j in range(n) if i != j)
        if off < 1e-30:
            break
        for p in range(n):
            for q in range(p + 1, n):
                if abs(a[p][q]) < 1e-300:
                    continue
                th = (a[q][q] - a[p][p]) / (2 * a[p][q])
                t = (1.0 if th >= 0 else -1.0) / (abs(th) + math.sqrt(th * th + 1))
                c = 1 / math.sqrt(t * t + 1)
                s = t * c
                for k in range(n):
                    akp, akq = a[k][p], a[k][q]
                    a[k][p] = c * akp - s * akq
                    a[k][q] = s * akp + c * akq
                for k in range(n):
                    apk, aqk = a[p][k], a[q][k]
                    a[p][k] = c * apk - s * aqk
                    a[q][k] = s * apk + c * aqk
                for k in range(n):
                    vkp, vkq = v[k][p], v[k][q]
                    v[k][p] = c * vkp - s * vkq
                    v[k][q] = s * vkp + c * vkq
    return [a[i][i] for i in range(n)], v


def _centroid(P):
    n = float(len(P))
    return (sum(p[0] for p in P) / n, sum(p[1] for p in P) / n, sum(p[2] for p in P) / n)


def fit_rigid(P, Q):
    """Least-squares rigid T with T(P[i]) ~ Q[i] (Horn's quaternion method)."""
    cp, cq = _centroid(P), _centroid(Q)
    S = [[0.0] * 3 for _ in range(3)]
    for p, q in zip(P, Q):
        a = (p[0] - cp[0], p[1] - cp[1], p[2] - cp[2])
        b = (q[0] - cq[0], q[1] - cq[1], q[2] - cq[2])
        for i in range(3):
            for j in range(3):
                S[i][j] += a[i] * b[j]
    (xx, xy, xz), (yx, yy, yz), (zx, zy, zz) = S
    N = [[xx + yy + zz, yz - zy, zx - xz, xy - yx],
         [yz - zy, xx - yy - zz, xy + yx, zx + xz],
         [zx - xz, xy + yx, -xx + yy - zz, yz + zy],
         [xy - yx, zx + xz, yz + zy, -xx - yy + zz]]
    vals, vecs = _jacobi(N, 4)
    k = max(range(4), key=lambda i: vals[i])
    w, x, y, z = (vecs[r][k] for r in range(4))
    R = [w * w + x * x - y * y - z * z, 2 * (x * y - w * z), 2 * (x * z + w * y),
         2 * (x * y + w * z), w * w - x * x + y * y - z * z, 2 * (y * z - w * x),
         2 * (x * z - w * y), 2 * (y * z + w * x), w * w - x * x - y * y + z * z]
    t = [cq[r] - (R[3 * r] * cp[0] + R[3 * r + 1] * cp[1] + R[3 * r + 2] * cp[2]) for r in range(3)]
    return [R[0], R[1], R[2], t[0], R[3], R[4], R[5], t[1], R[6], R[7], R[8], t[2],
            0.0, 0.0, 0.0, 1.0]


def rms(T, P, Q):
    s = 0.0
    for p, q in zip(P, Q):
        a = apply(T, p)
        s += (a[0] - q[0]) ** 2 + (a[1] - q[1]) ** 2 + (a[2] - q[2]) ** 2
    return math.sqrt(s / max(1, len(P)))


class Grid:
    """Uniform-grid nearest neighbour; enough for a few thousand points."""

    def __init__(self, pts, cell):
        self.pts, self.cell, self.g = pts, cell, {}
        for i, p in enumerate(pts):
            self.g.setdefault(self._key(p), []).append(i)

    def _key(self, p):
        c = self.cell
        return (int(math.floor(p[0] / c)), int(math.floor(p[1] / c)), int(math.floor(p[2] / c)))

    def nearest(self, p):
        kx, ky, kz = self._key(p)
        best, bd = None, float('inf')
        for r in range(0, 6):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    for dz in range(-r, r + 1):
                        if max(abs(dx), abs(dy), abs(dz)) != r:
                            continue
                        for i in self.g.get((kx + dx, ky + dy, kz + dz), ()):
                            q = self.pts[i]
                            d = (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2 + (q[2] - p[2]) ** 2
                            if d < bd:
                                best, bd = i, d
            if best is not None and math.sqrt(bd) <= r * self.cell:
                break
        if best is None:      # far outside: brute force
            best = min(range(len(self.pts)), key=lambda i: sum(
                (self.pts[i][j] - p[j]) ** 2 for j in range(3)))
            bd = sum((self.pts[best][j] - p[j]) ** 2 for j in range(3))
        return best, math.sqrt(bd)


def _axes(P):
    c = _centroid(P)
    C = [[0.0] * 3 for _ in range(3)]
    for p in P:
        d = (p[0] - c[0], p[1] - c[1], p[2] - c[2])
        for i in range(3):
            for j in range(3):
                C[i][j] += d[i] * d[j]
    vals, vecs = _jacobi(C, 3)
    order = sorted(range(3), key=lambda i: -vals[i])
    return c, [[vecs[r][k] for r in range(3)] for k in order]


def _frame_T(cp, ap, cq, aq):
    # rotation taking the P axes onto the Q axes
    R = [sum(aq[k][r] * ap[k][c] for k in range(3)) for r in range(3) for c in range(3)]
    t = [cq[r] - (R[3 * r] * cp[0] + R[3 * r + 1] * cp[1] + R[3 * r + 2] * cp[2]) for r in range(3)]
    return [R[0], R[1], R[2], t[0], R[3], R[4], R[5], t[1], R[6], R[7], R[8], t[2], 0, 0, 0, 1.0]


def icp(P, Q, T0=None, iters=60, sample=1500, seed=1):
    """Point-to-point ICP of P onto Q. When T0 is None, starts from the four proper
    principal-axes alignments and keeps the best. Returns (T, rms)."""
    rnd = random.Random(seed)
    Ps = P if len(P) <= sample else rnd.sample(P, sample)
    Qs = Q if len(Q) <= 4 * sample else rnd.sample(Q, 4 * sample)
    lo = [min(q[i] for q in Qs) for i in range(3)]
    hi = [max(q[i] for q in Qs) for i in range(3)]
    diag = math.sqrt(sum((hi[i] - lo[i]) ** 2 for i in range(3)))
    grid = Grid(Qs, max(diag / 40.0, 1e-6))
    starts = [T0] if T0 is not None else []
    if T0 is None:
        cp, ap = _axes(Ps)
        cq, aq = _axes(Qs)
        for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            a = [[sx * v for v in ap[0]], [sy * v for v in ap[1]], None]
            a[2] = [a[0][1] * a[1][2] - a[0][2] * a[1][1], a[0][2] * a[1][0] - a[0][0] * a[1][2],
                    a[0][0] * a[1][1] - a[0][1] * a[1][0]]
            b2 = [aq[0][1] * aq[1][2] - aq[0][2] * aq[1][1],
                  aq[0][2] * aq[1][0] - aq[0][0] * aq[1][2],
                  aq[0][0] * aq[1][1] - aq[0][1] * aq[1][0]]
            starts.append(_frame_T(cp, a, cq, [aq[0], aq[1], b2]))
    best = (None, float('inf'))
    for T in starts:
        prev = float('inf')
        for _k in range(iters):
            pairs = [(p, Qs[grid.nearest(apply(T, p))[0]]) for p in Ps]
            T = fit_rigid([a for a, _b in pairs], [b for _a, b in pairs])
            e = rms(T, [a for a, _b in pairs], [b for _a, b in pairs])
            if abs(prev - e) < 1e-9 * max(1.0, diag):
                break
            prev = e
        if prev < best[1]:
            best = (T, prev)
    return best


def line_hash(T, fragment, p0, p1):
    """Identity of a trajectory's source: its ends, its fragment and the T in force."""
    key = [fragment] + [round(c, 7) for c in p0 + p1]
    if fragment == 'distal':
        key += [round(c, 9) for c in T]
    return hashlib.sha1(json.dumps(key).encode()).hexdigest()[:16]


def twin_ends(T, fragment, p0, p1):
    if fragment == 'distal':
        return apply(T, p0), apply(T, p1)
    return tuple(p0), tuple(p1)
