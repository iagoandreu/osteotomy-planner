"""Offline test of osp_engine.py through the real --serve subprocess.

Test geometry is read from a local folder (never from this repo):
  OSP_TEST_DATA = folder holding d227_bones.json (+ d227_lines.json, the 11 original
  lines, dict id -> [p0 xyz, p1 xyz]); raw meshes are written to <folder>/osp_test.
Run: py -3.10 tests/test_engine.py   (prints ASCII only)
"""
import json
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ENGINE = os.path.join(os.path.dirname(HERE), 'osp_engine.py')
DATA = os.environ.get('OSP_TEST_DATA')
if not DATA:
    sys.exit('Set OSP_TEST_DATA to the folder holding the test meshes (outside this repo).')
RAW = os.path.join(DATA, 'osp_test')

NAMES = {'whole': 'Radio D original [part]', 'post': 'Radio D Post Osteotomia Loft [part]',
         'dfin': 'Radio D original distal final', 'prox': 'Radio D original proximal',
         'ulna': 'Cubito D [part]'}
FAILS = []


def check(label, ok, detail=''):
    print('%-4s %s %s' % ('PASS' if ok else 'FAIL', label, detail))
    if not ok:
        FAILS.append(label)


class Engine:
    def __init__(self):
        self.p = subprocess.Popen([sys.executable, ENGINE, '--serve'],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)

    def call(self, **req):
        self.p.stdin.write(json.dumps(req) + '\n')
        self.p.stdin.flush()
        out = json.loads(self.p.stdout.readline())
        if 'error' in out:
            raise RuntimeError(out['error'])
        return out

    def close(self):
        try:
            self.p.stdin.write('{"op":"quit"}\n')
            self.p.stdin.flush()
        except Exception:
            pass
        self.p.wait(timeout=20)


def write_raw():
    os.makedirs(RAW, exist_ok=True)
    B = json.load(open(os.path.join(DATA, 'd227_bones.json')))
    for tag, name in NAMES.items():
        V = np.array(B[name]['pts'], float).reshape(-1, 3)
        F = np.array(B[name]['tri'], np.int32).reshape(-1, 3)
        V.astype('<f8').tofile(os.path.join(RAW, tag + '_c.bin'))
        F.astype('<i4').tofile(os.path.join(RAW, tag + '_t.bin'))
        Vm = V * np.array([-1.0, 1.0, 1.0])
        Vm.astype('<f8').tofile(os.path.join(RAW, tag + 'M_c.bin'))
        np.ascontiguousarray(F[:, ::-1]).astype('<i4').tofile(os.path.join(RAW, tag + 'M_t.bin'))
    return json.load(open(os.path.join(DATA, 'd227_lines.json')))


def load_all(eng, suffix):
    for tag in NAMES:
        eng.call(op='load', name=tag + suffix, coords=os.path.join(RAW, tag + suffix + '_c.bin'),
                 tris=os.path.join(RAW, tag + suffix + '_t.bin'))


def run_case(eng, suffix, side, ulna=True):
    cs = eng.call(op='case', prox='prox' + suffix, dist_final='dfin' + suffix, pre='whole' + suffix,
                  post='post' + suffix, ulna=('ulna' + suffix) if ulna else None, side=side)
    return cs, {l['id']: l for l in eng.call(op='propose', template=None)['lines']}


def ang(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return float(np.degrees(np.arccos(np.clip(a @ b / np.linalg.norm(a) / np.linalg.norm(b), -1, 1))))


def point_mesh_dist(V, F, P, k=40):
    import trimesh
    from scipy.spatial import cKDTree
    cen = V[F].mean(1)
    _, nb = cKDTree(cen).query(P, k=k)
    tri = V[F[nb.ravel()]]
    pts = np.repeat(P, k, axis=0)
    cp = trimesh.triangles.closest_point(tri, pts)
    return np.linalg.norm(cp - pts, axis=1).reshape(-1, k).min(1)


def main():
    L = write_raw()
    eng = Engine()
    t0 = time.perf_counter()
    load_all(eng, '')
    print('load (6 meshes, grids built): %.1f s' % (time.perf_counter() - t0))

    # (a) self reproduction
    cs, A = run_case(eng, '', 'R')
    print('\n(a) self-reproduction  radial_check_deg=%.1f dims=%s' % (
        cs['radial_check_deg'], {k: round(v, 1) for k, v in cs['dims'].items()}))
    print('entry_raw = |orig p0 - proposed p0| (orig p0 sits on the plate/guide, off the bone);')
    print('entry_bone = |orig line cast onto the fragment - proposed p0|; len_b = orig length from the bone')
    print('id   ang_deg  entry_raw entry_bone  len_prop  len_orig  len_b  dlen_b  entry')
    worst_a = worst_e = 0.0
    for k, o in L.items():
        p, q = np.array(o[:3]), np.array(o[3:])
        l = A[k]
        dv = (q - p) / np.linalg.norm(q - p)
        a = ang(np.array(l['p1']) - np.array(l['p0']), q - p)
        raw = float(np.linalg.norm(np.array(l['p0']) - p))
        frag = 'dfin' if k in ('H1', 'H2', 'H3', 'H4', 'H5') else 'prox'
        hb = eng.call(op='ray', name=frag, o=(p - 20 * dv).tolist(), d=dv.tolist())['hit']
        eb = float(np.linalg.norm(np.array(l['p0']) - np.array(hb)))
        lo = float(np.linalg.norm(q - p))
        lb = float(np.linalg.norm(q - np.array(hb)))
        worst_a, worst_e = max(worst_a, a), max(worst_e, eb)
        print('%-4s %7.3f %9.3f %10.3f %9.1f %9.1f %6.1f %6.1f  %s' % (
            k, a, raw, eb, l['len'], lo, lb, l['len'] - lb, l['entry']))
    check('a: angle < 0.5 deg', worst_a < 0.5, 'worst %.3f' % worst_a)
    check('a: entry (on bone) < 1.5 mm', worst_e < 1.5, 'worst %.3f' % worst_e)

    # (b) mirror
    engM = Engine()
    load_all(engM, 'M')
    csM, AM = run_case(engM, 'M', 'L')
    M = np.array([-1.0, 1.0, 1.0])
    dd = max(max(np.abs(np.array(AM[k]['p0']) - np.array(A[k]['p0']) * M).max(),
                 np.abs(np.array(AM[k]['p1']) - np.array(A[k]['p1']) * M).max()) for k in L)
    da = max(ang(np.array(AM[k]['p1']) - np.array(AM[k]['p0']),
                 (np.array(A[k]['p1']) - np.array(A[k]['p0'])) * M) for k in L)
    print('\n(b) mirror: max coord diff %.5f mm, max angle diff %.5f deg' % (dd, da))
    check('b: mirror 0.01 mm / 0.01 deg', dd < 0.01 and da < 0.01)
    engM.close()

    # (c) no ulna
    csN, AN = run_case(eng, '', 'R', ulna=False)
    print('\n(c) no ulna: radial_check_deg (with-ulna run) = %.2f' % cs['radial_check_deg'])
    check('c: radial_check < 25 deg', cs['radial_check_deg'] < 25)
    print('id   d_entry_mm  d_ang_deg  d_len')
    for k in L:
        pa, pn = np.array(A[k]['p0']), np.array(AN[k]['p0'])
        print('%-4s %9.3f %10.3f %6.1f' % (k, np.linalg.norm(pa - pn),
              ang(np.array(A[k]['p1']) - pa, np.array(AN[k]['p1']) - pn), AN[k]['len'] - A[k]['len']))
    cs, A = run_case(eng, '', 'R')     # restore the with-ulna case

    # (d) outline and plate
    print('\n(d) outline + plate')
    H = [A[k] for k in A if k.startswith('H')]
    ent = [l['p0'] for l in H]
    nrm = -np.mean([(np.array(l['p1']) - np.array(l['p0'])) / np.linalg.norm(np.array(l['p1']) - np.array(l['p0']))
                    for l in H], axis=0)
    nrm /= np.linalg.norm(nrm)
    B = json.load(open(os.path.join(DATA, 'd227_bones.json')))
    for tag in ('whole', 'post'):
        t0 = time.perf_counter()
        loop = eng.call(op='outline', name=tag, points=ent, normal=nrm.tolist(), margin=3.6)['loop']
        t_out = time.perf_counter() - t0
        V = np.array(B[NAMES[tag]]['pts'], float).reshape(-1, 3)
        F = np.array(B[NAMES[tag]]['tri'], int).reshape(-1, 3)
        d = point_mesh_dist(V, F, np.array(loop))
        print('%-5s outline: %d pts, %.3f s, max dist to bone %.4f mm' % (tag, len(loop), t_out, d.max()))
        if tag == 'whole':
            check('d: loop within 0.3 mm of bone', d.max() < 0.3, 'max %.4f' % d.max())
        ts = []
        for _ in range(3):
            t0 = time.perf_counter()
            pl = eng.call(op='plate', name=tag, loop=loop, normal=nrm.tolist(), c=0.2, t=2.2)
            ts.append(time.perf_counter() - t0)
        PV, PT = np.array(pl['verts']), np.array(pl['tris'])
        half = len(PV) // 2
        rng = np.random.default_rng(1)
        idx = rng.choice(half, min(300, half), replace=False)
        ds = point_mesh_dist(V, F, PV[idx])
        print('%-5s plate: %d verts %d tris, time %s s, bottom-vertex dist min %.3f' % (
            tag, len(PV), len(PT), '/'.join('%.3f' % x for x in ts), ds.min()))
        if tag == 'whole':
            check('d: plate < 0.3 s', min(ts) < 0.3 and ts[0] < 0.3, 'first %.3f' % ts[0])
            check('d: plate non-empty', len(PT) > 0)
            check('d: plate clear of bone (>= c-0.05)', ds.min() >= 0.15, 'min %.3f' % ds.min())

    # (e) ray timing
    print('\n(e) ray timing')
    V = np.array(B[NAMES['post']]['pts'], float).reshape(-1, 3)
    c = V.mean(0)
    rng = np.random.default_rng(2)
    dirs = rng.normal(size=(300, 3))
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    ts, hits = [], 0
    for d in dirs:
        o = c - 150 * d + rng.normal(scale=6, size=3)
        t0 = time.perf_counter()
        r = eng.call(op='ray', name='post', o=o.tolist(), d=d.tolist())
        ts.append((time.perf_counter() - t0) * 1e3)
        hits += r['hit'] is not None
    ts = np.array(ts)
    print('post (%d tris) via pipe: median %.3f ms, p95 %.3f ms, hits %d/300' % (
        len(B[NAMES['post']]['tri']) // 3, np.median(ts), np.percentile(ts, 95), hits))
    sys.path.insert(0, os.path.dirname(HERE))
    import osp_engine
    F = np.array(B[NAMES['post']]['tri'], np.int32).reshape(-1, 3)
    m = osp_engine.Mesh(V, F)
    ts = []
    for d in dirs:
        o = c - 150 * d + rng.normal(scale=6, size=3)
        t0 = time.perf_counter()
        m.ray(o, d)
        ts.append((time.perf_counter() - t0) * 1e3)
    print('post in-process: median %.3f ms, p95 %.3f ms' % (np.median(ts), np.percentile(ts, 95)))
    check('e: post ray median < 1 ms (in-process)', np.median(ts) < 1.0)
    # synthetic 2M-triangle sphere
    nu, nv = 1000, 1000
    u = np.linspace(0, np.pi, nu + 1)
    w = np.linspace(0, 2 * np.pi, nv, endpoint=False)
    SV = 50 * np.stack([np.outer(np.sin(u), np.cos(w)).ravel(), np.outer(np.sin(u), np.sin(w)).ravel(),
                        np.outer(np.cos(u), np.ones(nv)).ravel()], 1)
    ii, jj = np.meshgrid(np.arange(nu), np.arange(nv), indexing='ij')
    a = ii * nv + jj
    b = ii * nv + (jj + 1) % nv
    cc = (ii + 1) * nv + jj
    dd = (ii + 1) * nv + (jj + 1) % nv
    SF = np.concatenate([np.stack([a, cc, b], -1).reshape(-1, 3), np.stack([b, cc, dd], -1).reshape(-1, 3)])
    t0 = time.perf_counter()
    ms = osp_engine.Mesh(SV, SF.astype(np.int32))
    tb = time.perf_counter() - t0
    ts = []
    for _ in range(300):
        d = rng.normal(size=3)
        d /= np.linalg.norm(d)
        o = -80 * d + rng.normal(scale=10, size=3)
        t0 = time.perf_counter()
        ms.ray(o, d)
        ts.append((time.perf_counter() - t0) * 1e3)
    print('synthetic %d tris (build %.1f s): median %.3f ms, p95 %.3f ms' % (
        len(SF), tb, np.median(ts), np.percentile(ts, 95)))
    check('e: 2M-tri ray median < 1 ms', np.median(ts) < 1.0)

    eng.close()
    print('\n%s' % ('ALL PASS' if not FAILS else 'FAILED: ' + ', '.join(FAILS)))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
