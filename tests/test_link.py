"""Verification of the rigid link (run: py -3.10 tests/test_link.py). ASCII output."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import osp_link as L  # noqa: E402


def rot(axis, ang, t):
    x, y, z = axis
    n = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / n, y / n, z / n
    c, s, C = math.cos(ang), math.sin(ang), 1 - math.cos(ang)
    R = [c + x * x * C, x * y * C - z * s, x * z * C + y * s,
         y * x * C + z * s, c + y * y * C, y * z * C - x * s,
         z * x * C - y * s, z * y * C + x * s, c + z * z * C]
    return [R[0], R[1], R[2], t[0], R[3], R[4], R[5], t[1], R[6], R[7], R[8], t[2], 0, 0, 0, 1.0]


def bone_cloud(n, rnd):
    # an asymmetric "bone": ellipsoid-ish, with a bump, so principal axes are distinct
    pts = []
    for _ in range(n):
        u, v = rnd.uniform(0, 2 * math.pi), rnd.uniform(-1, 1)
        r = math.sqrt(1 - v * v)
        p = (3.0 * v, 1.2 * r * math.cos(u), 0.8 * r * math.sin(u))
        if p[0] > 1.5 and p[1] > 0:
            p = (p[0], p[1] * 1.4, p[2])
        pts.append(p)
    return pts


def main():
    rnd = random.Random(7)
    T = rot((0.3, -0.5, 0.8), math.radians(23.0), (1.2, -0.7, 2.5))
    P = bone_cloud(3000, rnd)
    Q = [L.apply(T, p) for p in P]
    res = {}

    Tf = L.fit_rigid(P, Q)
    res['fit_rigid max |dT|'] = max(abs(a - b) for a, b in zip(Tf, T))
    res['fit_rigid rms (cm)'] = L.rms(Tf, P, Q)

    Ti = L.invert(T)
    res['invert max |T*Ti - I|'] = max(abs(a - b) for a, b in zip(L.mul(T, Ti), L.I4))

    # ICP with no correspondence: Q resampled independently (a re-meshed copy)
    Q2 = [L.apply(T, p) for p in bone_cloud(3000, random.Random(99))]
    Tc, e = L.icp(P, Q2)
    probe = [(2.0, 0.5, 0.2), (-2.5, -0.3, 0.1), (0.0, 1.0, -0.5)]
    res['icp rms (cm, sampling noise)'] = e
    res['icp probe error max (mm)'] = 10 * max(
        math.dist(L.apply(Tc, p), L.apply(T, p)) for p in probe)

    # twin of a distal trajectory: exact by construction
    p0, p1 = (1.0, 0.2, 0.1), (1.0, 0.2, 2.5)
    a, b = L.twin_ends(T, 'distal', p0, p1)
    res['twin error (mm)'] = 10 * max(math.dist(a, L.apply(T, p0)), math.dist(b, L.apply(T, p1)))
    res['twin length change (mm)'] = 10 * abs(math.dist(a, b) - math.dist(p0, p1))
    a, b = L.twin_ends(T, 'proximal', p0, p1)
    res['proximal twin unchanged'] = (a == p0 and b == p1)

    h1 = L.line_hash(T, 'distal', p0, p1)
    res['hash stable'] = h1 == L.line_hash(list(T), 'distal', list(p0), list(p1))
    res['hash sees an edit'] = h1 != L.line_hash(T, 'distal', p0, (1.0, 0.2, 2.6))
    res['hash sees a new T'] = h1 != L.line_hash(L.mul(rot((0, 0, 1), 0.01, (0, 0, 0)), T),
                                                 'distal', p0, p1)

    ok = (res['fit_rigid max |dT|'] < 1e-9 and res['invert max |T*Ti - I|'] < 1e-12
          and res['icp probe error max (mm)'] < 0.5 and res['twin error (mm)'] < 1e-9
          and res['proximal twin unchanged'] and res['hash stable']
          and res['hash sees an edit'] and res['hash sees a new T'])
    for k, v in res.items():
        print('%-34s %s' % (k, ('%.3g' % v) if isinstance(v, float) else v))
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
