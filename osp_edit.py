"""Trajectory editor: the engine client, the overlay and the drag.

Each tagged trajectory line is drawn over its fragment with two handles:
  entry - slides over the fragment's surface (the ray hit under the cursor); the
          tip stays, so the direction changes. Shift-drag moves the whole line,
          direction kept.
  tip   - turns the line about its entry in the view plane; the length is kept.
On mouse-up the sketch line is moved, so the screws, drills and guide tubes built
on it follow at the next compute.

Picking and the view ray come from Bone Guide (bg_core), the ray test from this
add-in's engine (osp_engine.py --serve), which answers in well under a millisecond
on a scanned bone; Fusion's own ray test froze on one.
"""

import adsk.core
import adsk.fusion

import json
import math
import os
import subprocess
import sys
import traceback
import types

ADDIN_DIR = os.path.dirname(os.path.realpath(__file__))
ENGINE = os.path.join(ADDIN_DIR, 'osp_engine.py')
ADDINS = os.path.dirname(ADDIN_DIR)
GROUP = 'OsteotomyPlanner'
MM = 0.1
CM = 10.0
NO_WINDOW = 0x08000000 if os.name == 'nt' else 0
# Fusion's embedded Python sets PYTHONHOME/PYTHONPATH; an external interpreter
# inheriting them dies at startup (macOS), so launch it without them.
EXT_ENV = {k: v for k, v in os.environ.items()
           if not (k.startswith('PYTHON') or k == '__PYVENV_LAUNCHER__')}
PICK_PX = 10.0
LIFT = 0.15

KINDS = [('locking', 'Bloqueo'), ('compression', 'Cortical deslizante'),
         ('cortex', 'Cortical semiesfera'), ('kwire', 'K-wire')]
KIND_RGB = {'locking': (0, 150, 60), 'compression': (230, 120, 0),
            'cortex': (0, 110, 220), 'kwire': (200, 0, 160), 'off': (150, 150, 150)}
HOT_RGB = (255, 200, 0)


def _sibling(name, module):
    """A sibling add-in's core, the one Fusion already runs when it is loaded."""
    if module in sys.modules:
        return sys.modules[module]
    for root in (os.path.join(ADDINS, name),
                 os.path.join(os.environ.get('APPDATA', ''), 'Autodesk',
                              'Autodesk Fusion 360', 'API', 'AddIns', name)):
        if os.path.isdir(root):
            if root not in sys.path:
                sys.path.insert(0, root)
            break
    import importlib
    return importlib.import_module(module)


def bg():
    return _sibling('BoneGuide', 'bg_core')


def log(msg):
    try:
        with open(os.path.join(ADDIN_DIR, 'OsteotomyPlanner.log'), 'a', encoding='utf-8') as fh:
            fh.write('[edit] %s\n' % msg)
    except Exception:
        pass


def state():
    st = sys.modules.get('_osp_edit_state')
    if st is None:
        st = types.ModuleType('_osp_edit_state')
        st.server = None
        st.loaded = {}          # engine name -> body key
        st.session = None
        st.handlers = []
        sys.modules['_osp_edit_state'] = st
    return st


# --------------------------------------------------------------------------- #
# vector helpers (mm tuples)
# --------------------------------------------------------------------------- #

def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a, b, s=1.0):
    return (a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a):
    return math.sqrt(_dot(a, a))


def _unit(a):
    n = _norm(a) or 1.0
    return (a[0] / n, a[1] / n, a[2] / n)


def _mm(p):
    return (p.x * CM, p.y * CM, p.z * CM)


def _pt(q):
    return adsk.core.Point3D.create(q[0] * MM, q[1] * MM, q[2] * MM)


# --------------------------------------------------------------------------- #
# the engine
# --------------------------------------------------------------------------- #

def _engine_mtime():
    try:
        return os.path.getmtime(ENGINE)
    except OSError:
        return None


class Server:
    def __init__(self):
        self.proc = subprocess.Popen(bg().python_cmd() + [ENGINE, '--serve'],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, creationflags=NO_WINDOW, env=EXT_ENV,
                                     text=True, bufsize=1)
        self.mtime = _engine_mtime()

    def alive(self):
        return self.proc.poll() is None

    def ask(self, req):
        self.proc.stdin.write(json.dumps(req) + '\n')
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError('the Osteotomy Planner engine stopped')
        out = json.loads(line)
        if 'error' in out:
            raise (ValueError if out.get('user_error') else RuntimeError)(out['error'])
        return out

    def close(self):
        try:
            self.proc.stdin.write('{"op": "quit"}\n')
            self.proc.stdin.flush()
            self.proc.wait(timeout=3)
        except Exception:
            try:
                self.proc.kill()
            except Exception:
                pass


def engine():
    st = state()
    srv = st.server
    if srv is None or not srv.alive() or srv.mtime != _engine_mtime():
        if srv is not None:
            srv.close()
        srv = st.server = Server()
        st.loaded = {}
    return srv


def load(name, body):
    """The body's triangles in the engine under name (sent once per body)."""
    st = state()
    srv = engine()
    key = bg().body_key(body)
    if st.loaded.get(name) != key:
        paths = bg().write_mesh(body)
        srv.ask({'op': 'load', 'name': name, 'coords': paths['coords'], 'tris': paths['tris']})
        st.loaded[name] = key
    return srv


def shutdown():
    st = state()
    if st.server is not None:
        st.server.close()
        st.server = None
        st.loaded = {}


# --------------------------------------------------------------------------- #
# session
# --------------------------------------------------------------------------- #

def line_ends(ln):
    return _mm(ln.startSketchPoint.worldGeometry), _mm(ln.endSketchPoint.worldGeometry)


def new_session(rows, frag_bodies):
    """rows: [{'id','line','fragment','role','kind','include'}]; frag_bodies:
    {'distal': body, 'proximal': body} - the bodies the entries slide on."""
    for frag, body in frag_bodies.items():
        if body is not None:
            load(frag, body)
    s = {'rows': [], 'drag': None, 'hot': None, 'note': ''}
    for r in rows:
        p0, p1 = line_ends(r['line'])
        s['rows'].append(dict(r, p0=p0, p1=p1))
    state().session = s
    return s


def handle_under(vp, s, cursor):
    """(row index, 'p0'|'p1') of the handle drawn under the cursor, or None."""
    sx = bg().screen_xy
    best, out = None, None
    for i, r in enumerate(s['rows']):
        for end in ('p0', 'p1'):
            xy = sx(vp, r[end])
            if xy is None:
                continue
            d = math.hypot(xy[0] - cursor.x, xy[1] - cursor.y)
            if d <= PICK_PX and (best is None or d < best):
                best, out = d, (i, end)
    return out


def _ray(vp, cursor):
    o, d = bg().ray_from_view(vp, cursor)
    return _mm(o), (d.x, d.y, d.z)


def drag_to(s, vp, cursor, shift):
    i, end = s['drag']['h']
    r = s['rows'][i]
    o, d = _ray(vp, cursor)
    if end == 'p0':
        hit = engine().ask({'op': 'ray', 'name': r.get('mesh', r['fragment']), 'o': o, 'd': d})['hit']
        if hit is None:
            return False
        hit = tuple(hit)
        if shift:
            r['p1'] = _add(hit, _sub(s['drag']['p1'], s['drag']['p0']))
        else:
            r['p1'] = s['drag']['p1']
        r['p0'] = hit
    else:
        # the cursor ray against the plane through the old tip, normal to the view
        n = _unit(d)
        t0 = s['drag']['p1']
        den = _dot(n, d)
        if abs(den) < 1e-9:
            return False
        t = _dot(_sub(t0, o), n) / den
        q = _add(o, d, t)
        length = _norm(_sub(s['drag']['p1'], s['drag']['p0']))
        r['p1'] = _add(r['p0'], _unit(_sub(q, r['p0'])), length)
    return True


def write_back(row):
    """Move the sketch line's ends to the row's points (sketch space)."""
    ln = row['line']
    sk = ln.parentSketch
    for sp, q in ((ln.startSketchPoint, row['p0']), (ln.endSketchPoint, row['p1'])):
        cur = sk.modelToSketchSpace(sp.worldGeometry)
        tgt = sk.modelToSketchSpace(_pt(q))
        v = adsk.core.Vector3D.create(tgt.x - cur.x, tgt.y - cur.y, tgt.z - cur.z)
        if v.length > 1e-7:
            if sp.isFixed:
                sp.isFixed = False
            sp.move(v)
    row['p0'], row['p1'] = line_ends(ln)


# --------------------------------------------------------------------------- #
# overlay
# --------------------------------------------------------------------------- #

def clear_graphics(app):
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        groups = des.rootComponent.customGraphicsGroups
        for k in range(groups.count - 1, -1, -1):
            g = groups.item(k)
            try:
                if g.id == GROUP:
                    g.deleteMe()
            except Exception:
                pass
    except Exception:
        pass


def _color(rgb):
    return adsk.fusion.CustomGraphicsSolidColorEffect.create(
        adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255))


def _coords(pts):
    c = []
    for q in pts:
        c.extend((q[0] * MM, q[1] * MM, q[2] * MM))
    return adsk.fusion.CustomGraphicsCoordinates.create(c)


def _disc(g, q, r_mm, rgb, vp):
    """A filled octagon facing the camera at q - readable at any display scale,
    unlike point images (blurred at 200 %)."""
    cam = vp.camera
    e, t, up = _mm(cam.eye), _mm(cam.target), cam.upVector
    f = _unit(_sub(t, e))
    u = _unit((up.x, up.y, up.z))
    x = _unit((f[1] * u[2] - f[2] * u[1], f[2] * u[0] - f[0] * u[2], f[0] * u[1] - f[1] * u[0]))
    y = (x[1] * f[2] - x[2] * f[1], x[2] * f[0] - x[0] * f[2], x[0] * f[1] - x[1] * f[0])
    q = _add(q, f, -0.5)                          # in front of the bone surface
    pts = [q]
    for k in range(8):
        a = 2 * math.pi * k / 8
        pts.append(_add(_add(q, x, r_mm * math.cos(a)), y, r_mm * math.sin(a)))
    idx = []
    for k in range(8):
        idx.extend((0, 1 + k, 1 + (k + 1) % 8))
    m = g.addMesh(_coords(pts), idx, [], [])
    m.color = _color(rgb)
    m.depthPriority = 5
    return m


def draw(app, s, extra=None):
    """The lines and their handles; extra(g) may add more (the plate preview)."""
    clear_graphics(app)
    try:
        des = adsk.fusion.Design.cast(app.activeProduct)
        g = des.rootComponent.customGraphicsGroups.add()
        g.id = GROUP
        vp = app.activeViewport
        if s is not None:
            q = None
            try:
                q = vp.camera.viewExtents
            except Exception:
                pass
            r_mm = max(0.35, min(2.0, 0.012 * math.sqrt(q) * CM)) if q else 0.8
            hot = s['drag']['h'] if s.get('drag') else s.get('hot')
            for i, r in enumerate(s['rows']):
                rgb = KIND_RGB.get(r['kind'] if r.get('include', True) else 'off', (0, 0, 0))
                ln = g.addLines(_coords([r['p0'], r['p1']]), [0, 1], False)
                ln.color = _color(rgb)
                ln.weight = 4.0 if r['role'] == 'screw' else 2.5
                ln.depthPriority = 4
                for end in ('p0', 'p1'):
                    _disc(g, r[end], r_mm * (1.0 if end == 'p0' else 0.7),
                          HOT_RGB if hot == (i, end) else rgb, vp)
        if extra:
            extra(g)
    except Exception:
        log(traceback.format_exc())
    try:
        app.activeViewport.refresh()
    except Exception:
        pass


# --------------------------------------------------------------------------- #
# mouse
# --------------------------------------------------------------------------- #

def wire_mouse(cmd, on_written):
    """on_written(app, row) runs after a drag is written back to the sketch."""
    st = state()
    st.handlers = []
    st.on_written = on_written
    for phase, ev in (('down', cmd.mouseDown), ('drag', cmd.mouseDrag),
                      ('up', cmd.mouseUp), ('move', cmd.mouseMove)):
        h = _Mouse(phase)
        ev.add(h)
        st.handlers.append(h)


class _Mouse(adsk.core.MouseEventHandler):
    def __init__(self, phase):
        super().__init__()
        self.phase = phase

    def notify(self, args):
        on_mouse(args, self.phase)


def on_mouse(args, phase):
    """Never raises into Fusion; the button is latched on mouseDown."""
    try:
        st = state()
        s = st.session
        if s is None or not s.get('active'):
            return
        app = adsk.core.Application.get()
        vp, cursor = args.viewport, args.viewportPosition
        shift = bool(args.keyboardModifiers & adsk.core.KeyboardModifiers.ShiftKeyboardModifier)
        if phase == 'down':
            if not (args.button & adsk.core.MouseButtons.LeftMouseButton):
                return
            h = handle_under(vp, s, cursor)
            if h is not None:
                r = s['rows'][h[0]]
                s['drag'] = {'h': h, 'p0': r['p0'], 'p1': r['p1']}
                s['hot'] = h
                draw(app, s, s.get('extra'))
        elif phase in ('drag', 'move'):
            if s.get('drag'):
                if drag_to(s, vp, cursor, shift):
                    draw(app, s, s.get('extra'))
            elif phase == 'move':
                h = handle_under(vp, s, cursor)
                if h != s.get('hot'):
                    s['hot'] = h
                    draw(app, s, s.get('extra'))
        elif phase == 'up' and s.get('drag'):
            i = s['drag']['h'][0]
            s['drag'] = None
            row = s['rows'][i]
            write_back(row)
            s['note'] = '%s moved.' % row['id']
            cb = getattr(st, 'on_written', None)
            if cb:
                cb(app, row)
            draw(app, s, s.get('extra'))
    except Exception:
        log(traceback.format_exc())
