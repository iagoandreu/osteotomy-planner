"""Osteotomy Planner - the builders: screws, guide, implant.

Uses Bone Screw (bs_core) and Bone Guide (bg_core) in place; nothing is copied from them.
Everything built here is found again by attribute (group 'OsteotomyPlanner'), never by
name or by order:
  component  'screw_of' = trajectory id          (one per screw line)
  timeline items and bodies of a guide / implant run  'run' = 'guide:<n>' | 'implant:<n>'
A guide or implant 'update' deletes only the previous run's own timeline items, then builds.

stdlib + adsk only.
"""
import json
import math
import os
import sys
import time
import traceback

import adsk.core
import adsk.fusion

import osp_core

GROUP = 'OsteotomyPlanner'
CM = 10.0
MM = 0.1
SCREWS_COMP = 'Screws'
KINDS = ('locking', 'compression', 'cortex')
PLATE = {'clearance': 0.2, 'thickness': 2.2}        # implant base, mm
KWIRE_D = 2.0                                        # sync's K-wire drill diameter, mm
SCREW_D = 2.4


# --------------------------------------------------------------------------- #
# sibling add-ins, in place
# --------------------------------------------------------------------------- #

def _sibling(name, folder):
    if name in sys.modules:
        return sys.modules[name]
    here = os.path.dirname(os.path.realpath(__file__))
    for base in (os.path.join(os.path.dirname(here), folder),
                 os.path.join(os.environ.get('APPDATA', ''), 'Autodesk', 'Autodesk Fusion 360',
                              'API', 'AddIns', folder)):
        if os.path.isfile(os.path.join(base, name + '.py')):
            if base not in sys.path:
                sys.path.insert(0, base)
            break
    import importlib
    return importlib.import_module(name)


def _bs():
    return _sibling('bs_core', 'BoneScrew')


def _bg():
    return _sibling('bg_core', 'BoneGuide')


# --------------------------------------------------------------------------- #
# small helpers
# --------------------------------------------------------------------------- #

def _design(app):
    return adsk.fusion.Design.cast(app.activeProduct)


def _mm(p):
    return [p.x * CM, p.y * CM, p.z * CM]


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v]


def _ends_mm(line):
    return (_mm(line.startSketchPoint.worldGeometry), _mm(line.endSketchPoint.worldGeometry))


def _set_attr(ent, name, value):
    a = ent.attributes.itemByName(GROUP, name)
    if a:
        a.value = str(value)
    else:
        ent.attributes.add(GROUP, name, str(value))


def screw_comps(des):
    """{traj_id: Component} of the screws this module built."""
    out = {}
    for a in des.findAttributes(GROUP, 'screw_of'):
        c = adsk.fusion.Component.cast(a.parent)
        if c is not None and c.isValid:
            out[a.value] = c
    return out


def _occ_of(des, comp):
    occs = des.rootComponent.allOccurrencesByComponent(comp)
    return occs.item(0) if occs.count else None


def _screws_parent(des):
    root = des.rootComponent
    for o in root.occurrences:
        if o.component.name == SCREWS_COMP:
            return o.component
    comp = root.occurrences.addNewComponent(adsk.core.Matrix3D.create()).component
    comp.name = SCREWS_COMP
    return comp


# --------------------------------------------------------------------------- #
# screws
# --------------------------------------------------------------------------- #

class _Patched:
    """While a Bone Screw build runs: its trajectory line is OUR line (it would draw a new
    one), and every body is moved along the local axis so that the head top sits s_head
    from the line start (the line starts on the bone; the head is in the plate above it).
    build() and rebuild() both call screw_bodies, so a rebuild keeps the same offset."""

    def __init__(self, bs, line):
        self.bs, self.line = bs, line

    def __enter__(self):
        bs = self.bs
        self.o_traj, self.o_sb = bs.trajectory_line, bs.screw_bodies
        line, o_sb = self.line, self.o_sb

        def traj(app, head, d, L, name):
            return line

        def shifted(p, pl, L, tag):
            made = o_sb(p, pl, L, tag)
            dz = -float(pl.get('s_head', 0.0)) * MM
            if abs(dz) > 1e-12:
                m = adsk.core.Matrix3D.create()
                m.translation = adsk.core.Vector3D.create(0, 0, dz)
                tbm = adsk.fusion.TemporaryBRepManager.get()
                for _n, b, _v in made:
                    tbm.transform(b, m)
            return made

        self.o_trim = bs.trim_boss
        bs.trajectory_line, bs.screw_bodies, bs.trim_boss = traj, shifted, _local_trim_boss
        return self

    def __exit__(self, *exc):
        bs = self.bs
        bs.trajectory_line, bs.screw_bodies, bs.trim_boss = self.o_traj, self.o_sb, self.o_trim
        return False


def _grow_temp(app, tmp, clear_mm):
    """Offset Faces on every face of a temp body added through a scratch base feature;
    returns the grown temp copy or None."""
    tbm = adsk.fusion.TemporaryBRepManager.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    v0 = tmp.volume
    bf = root.features.baseFeatures.add()
    bf.startEdit()
    root.bRepBodies.add(tmp, bf)
    bf.finishEdit()
    body = bf.bodies.item(0)
    try:
        for sign in (1, -1):
            oin = root.features.offsetFacesFeatures.createInput(
                list(body.faces), adsk.core.ValueInput.createByReal(sign * clear_mm * MM))
            try:
                feat = root.features.offsetFacesFeatures.add(oin)
            except RuntimeError:
                continue
            b = feat.bodies.item(0) if feat.bodies.count else body
            ok = b.volume > v0
            g = tbm.copy(b) if ok else None
            feat.deleteMe()
            if ok:
                return g
    finally:
        bf.deleteMe()
    return None


def _local_trim_boss(app, boss_tmp, local_to_world, bones, clear_mm):
    """Bone Screw's trim_boss, but the bone is first cropped to a box 3 mm around the
    boss: Offset Faces on the whole 7k-face post-op bone took ~100 s and failed. If the
    crop does not grow either, the boss is cut by the ungrown crop (clearance 0)."""
    tbm = adsk.fusion.TemporaryBRepManager.get()
    bw = tbm.copy(boss_tmp)
    tbm.transform(bw, local_to_world)
    bb = bw.boundingBox
    pad = 3.0 * MM
    mn, mx = bb.minPoint, bb.maxPoint
    c = adsk.core.Point3D.create((mn.x + mx.x) / 2, (mn.y + mx.y) / 2, (mn.z + mx.z) / 2)
    box = adsk.core.OrientedBoundingBox3D.create(
        c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
        mx.x - mn.x + 2 * pad, mx.y - mn.y + 2 * pad, mx.z - mn.z + 2 * pad)
    inv = local_to_world.copy()
    inv.invert()
    for bone in bones:
        crop = tbm.copy(bone)
        if not tbm.booleanOperation(crop, tbm.createBox(box),
                                    adsk.fusion.BooleanTypes.IntersectionBooleanType)                 or crop.volume <= 0:
            continue
        g = _grow_temp(app, tbm.copy(crop), clear_mm) or crop
        tbm.transform(g, inv)
        tbm.booleanOperation(boss_tmp, g, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    return boss_tmp


def _plan(app, line, kind, len_mm, bones, plate):
    """Bone Screw's compute with no plate yet: the plate is the one the implant will be,
    clearance + thickness above the bone along the axis (stretched by the obliquity)."""
    bs = _bs()
    G = bs.G
    p0, p1 = _ends_mm(line)
    d = _unit([p1[k] - p0[k] for k in range(3)])
    p = dict(G.DEFAULTS)
    p.update({'type': kind, 'out_tool': True, 'out_pilot': True, 'boss_mode': 'auto',
              'preview': False, 'length': 16, 'out_guide': False})
    c = bs.compute(app, p, None, bones, (p0, d))
    an = c['an']
    if 'entry' not in an:
        raise RuntimeError('the line does not meet the bone')
    n = bs._bone_normal(bones[0], [p0[k] + d[k] * an['entry'] for k in range(3)])
    cos = max(0.5, abs(sum(n[k] * c['d'][k] for k in range(3))))
    cl, th = plate['clearance'], plate['thickness']
    an['top'] = an['entry'] - (cl + th) / cos
    an['bot'] = an['entry'] - cl / cos
    pl = bs.plan(p, an, 16)
    L = int(round(len_mm)) if len_mm else pl.get('bicortical', 16)
    p['length'] = L
    c['pl'] = bs.plan(p, an, L)
    c['head'] = p0                     # the local frame's origin is the line start
    return c


def _roles(comp):
    bs = _bs()
    return {bs._kind(b.name) for b in comp.bRepBodies}


def build_screws(app, des, rows, bones, plate=None):
    """rows: [{'line': SketchLine, 'id', 'kind': 'locking'|'compression'|'cortex'|'kwire',
    'len_mm': float|None}]. One parametric screw per row, jointed to its line. K-wires get
    none. An existing screw (attribute 'screw_of' = id) is rebuilt in place when its kind or
    length changed (Bone Screw's rebuild; a new body role -> deleted and built again),
    kept when it did not. Returns [{'id', 'status', 'kind', 'L', ...}]."""
    bs = _bs()
    plate = dict(PLATE, **(plate or {}))
    have = screw_comps(des)
    parent = None
    out = []
    for row in rows:
        tid, kind, line = row['id'], row['kind'], row['line']
        st = {'id': tid, 'kind': kind}
        out.append(st)
        t0 = time.time()
        try:
            if kind == 'kwire':
                st['status'] = 'kwire (no screw)'
                continue
            if kind not in KINDS:
                raise ValueError('unknown kind %r' % kind)
            c = _plan(app, line, kind, row.get('len_mm'), bones, plate)
            L = c['pl']['L']
            st['L'] = L
            st['boss'] = bool(c['pl']['boss_needed'])
            comp = have.get(tid)
            if comp is not None:
                rec = json.loads(comp.attributes.itemByName(bs.ATTR, 'screw').value)
                if rec['params']['type'] == kind and rec['length'] == L:
                    st['status'] = 'kept'
                    continue
                if ('Boss' in _roles(comp)) == bool(c['pl']['boss_needed']):
                    rec['length'], rec['plan'] = L, c['pl']
                    rec['params'] = {k: c['p'][k] for k in bs.G.DEFAULTS}
                    rec['direction'] = c['d']
                    comp.attributes.add(bs.ATTR, 'screw', json.dumps(rec, default=float))
                    with _Patched(bs, line):
                        bs.rebuild(app, comp, overrides={'type': kind,
                                                         'slot_angle': c['p']['slot_angle']},
                                   bones=bones)
                    label = comp.name.split(' ')[1]
                    comp.name = 'Screw %s %s %.1fx%d' % (label, bs.TYPE_LABEL[kind],
                                                         c['p']['d_major'], L)
                    st['status'] = 'rebuilt'
                    st['secs'] = round(time.time() - t0, 1)
                    continue
                occ = _occ_of(des, comp)
                occ.deleteMe()                 # a different set of bodies: build it again
                st['replaced'] = True
            if parent is None:
                parent = _screws_parent(des)
            with _Patched(bs, line):
                res = bs.build(app, c, parent, tid, True)
            comp = next(x for x in parent.occurrences if x.component.name == res['component']).component
            comp.attributes.add(GROUP, 'screw_of', tid)
            have[tid] = comp
            st['status'] = 'replaced' if st.get('replaced') else 'built'
            st['secs'] = round(time.time() - t0, 1)
        except Exception:
            st['status'] = 'error'
            st['error'] = traceback.format_exc().strip().splitlines()[-1][:200]
    return out


# --------------------------------------------------------------------------- #
# runs: tag and delete a guide / implant by attribute
# --------------------------------------------------------------------------- #

def _next_run(des, kind):
    a = des.attributes.itemByName(GROUP, 'n_' + kind)
    n = int(a.value) + 1 if a else 1
    _set_attr(des, 'n_' + kind, n)
    return '%s:%d' % (kind, n)


def _tag_run(des, i0, tag, bodies_before):
    """Tag every timeline entity added since item i0, and every new root body."""
    tl = des.timeline
    n = 0
    for k in range(i0, tl.count):
        try:
            ent = tl.item(k).entity
            if ent is not None:
                _set_attr(ent, 'run', tag)
                n += 1
        except Exception:
            pass
    for b in des.rootComponent.bRepBodies:
        if b.entityToken not in bodies_before:
            _set_attr(b, 'run', tag)
    return n


def run_state(des, kind):
    """{'tag', 'items', 'bodies'} of the latest recorded run of this kind."""
    a = des.attributes.itemByName(GROUP, 'run_' + kind)
    tag = a.value if a else None
    if not tag:
        return {'tag': None, 'items': 0, 'bodies': []}
    items = sum(1 for k in range(des.timeline.count)
                if _has_run(des.timeline.item(k), tag))
    bodies = [b for b in des.rootComponent.bRepBodies
              if b.attributes.itemByName(GROUP, 'run') and b.attributes.itemByName(GROUP, 'run').value == tag]
    return {'tag': tag, 'items': items, 'bodies': bodies}


def _has_run(item, tag):
    try:
        ent = item.entity
        a = ent.attributes.itemByName(GROUP, 'run') if ent is not None else None
        return bool(a) and a.value == tag
    except Exception:
        return False


def _delete_run(des, kind):
    """Delete the previous run's timeline items (last first), found by the run tag."""
    a = des.attributes.itemByName(GROUP, 'run_' + kind)
    if not a or not a.value:
        return {'deleted': 0, 'failed': 0}
    tag = a.value
    tl = des.timeline
    tl.moveToEnd()
    ents = []
    for k in range(tl.count):
        if _has_run(tl.item(k), tag):
            ents.append(tl.item(k).entity)
    done = failed = 0
    for ent in reversed(ents):
        try:
            if ent.isValid:
                ent.deleteMe()
            done += 1
        except Exception:
            failed += 1
    # features gone with their dependents are fine; a body that stayed is not
    left = [b for b in des.rootComponent.bRepBodies
            if b.attributes.itemByName(GROUP, 'run') and b.attributes.itemByName(GROUP, 'run').value == tag]
    for b in left:
        try:
            b.deleteMe()
        except Exception:
            failed += 1
    tl.moveToEnd()
    a.deleteMe()
    return {'deleted': done, 'failed': failed, 'orphans': len(left)}


# --------------------------------------------------------------------------- #
# guide
# --------------------------------------------------------------------------- #

def guide_params(params=None):
    bg = _bg()
    p = dict(bg.DEFAULTS)
    p.update(bg.PRESETS[0][1])         # Radius Osteotomy
    p.update(params or {})
    return p


def guide_tubes(des):
    """((origin, axis, r) mm, 'cyl' | 'pent', name, near, link) for every tagged line, in
    the INITIAL position (the guide sits on the pre-op bone): distal lines go through T.
    link = the line (and T), so the round tube and the hole are pipes on the line itself."""
    T = osp_core.stored_T(des)
    out = []
    for tid, (ln, frag, role) in sorted(osp_core.trajectories(des).items()):
        a = (ln.startSketchPoint.worldGeometry.x, ln.startSketchPoint.worldGeometry.y,
             ln.startSketchPoint.worldGeometry.z)
        b = (ln.endSketchPoint.worldGeometry.x, ln.endSketchPoint.worldGeometry.y,
             ln.endSketchPoint.worldGeometry.z)
        if frag == 'distal':
            a, b = osp_core.L.twin_ends(T, frag, a, b)
        o = [x * CM for x in a]
        ax = _unit([(b[k] - a[k]) for k in range(3)])
        r = (KWIRE_D if role == 'kwire' else SCREW_D) / 2.0
        out.append(((o, ax, r), 'pent' if role == 'kwire' else 'cyl', 'Drill %s' % tid, o,
                    {'tid': tid, 'line': ln, 'T': T if frag == 'distal' else None}))
    return out


def _build_base_run(app, des, kind, name, bone, curves, tubes, p, report):
    des.timeline.moveToEnd()
    tag = _next_run(des, kind)
    i0 = des.timeline.count
    before = set(b.entityToken for b in des.rootComponent.bRepBodies)
    try:
        body, rep = _bg().guide_from(app, bone, list(curves), tubes, [], p)
    finally:
        _tag_run(des, i0, tag, before)
        _set_attr(des, 'run_' + kind, tag)
    body.name = '%s #%s' % (name, tag.split(':')[1])
    _set_attr(body, 'role', kind)
    if report is not None:
        report.update(rep)
        report['run'] = tag
    return body, tag


def _base_with_fallback(app, des, kind, name, bone, curves, tubes, p, report):
    """_build_base_run with Bone Guide's exact underside (bone offset by c) first. It
    refuses some outlines ("the lowered face thickened the wrong way"); then the failed
    run is deleted and the clearance is taken from the fitted face (gap c .. c + fit
    deviation, ~0.3 mm)."""
    try:
        return _build_base_run(app, des, kind, name, bone, curves, tubes, p, report)
    except RuntimeError:
        if p.get('clearance_from', 'bone') != 'bone':
            raise
    _delete_run(des, kind)
    p = dict(p, clearance_from='face')
    out = _build_base_run(app, des, kind, name, bone, curves, tubes, p, report)
    if report is not None:
        report['fallback'] = 'clearance from the fitted face'
    return out


def build_guide(app, des, bone_pre, outline_curves, params=None, report=None):
    """Guide Base on the pre-op bone from the closed outline, round sleeves on the screw
    drills and pentagonal ones on the K-wires, holes = the drills. Everything it creates
    is tagged 'run' = 'guide:<n>'. Returns the guide body (report: optional dict filled
    with Bone Guide's report)."""
    body, _tag = _base_with_fallback(app, des, 'guide', 'OSP Guide', bone_pre, outline_curves,
                                     guide_tubes(des), guide_params(params), report)
    return body


def update_guide(app, des, bone_pre, outline_curves, params=None, report=None):
    """Delete the previous guide run (its tagged timeline items and bodies), build again."""
    gone = _delete_run(des, 'guide')
    if report is not None:
        report['deleted'] = gone
    return build_guide(app, des, bone_pre, outline_curves, params, report)


# --------------------------------------------------------------------------- #
# implant
# --------------------------------------------------------------------------- #

class _RootPlate:
    """Stands in for the plate's occurrence: Bone Screw's round_bosses reaches the plate as
    occ.component.bRepBodies.itemByName(name).createForAssemblyContext(occ); here the plate
    is a body of the root (Guide Base builds in the root), found again by its unique name."""

    def __init__(self, root, name):
        self.root, self.name = root, name

    @property
    def component(self):
        return self

    @property
    def bRepBodies(self):
        return self

    def itemByName(self, name):
        return self

    def createForAssemblyContext(self, occ):
        return self.root.bRepBodies.itemByName(self.name)


def implant_params(params=None):
    p = guide_params()
    p.update({'clearance': PLATE['clearance'], 'thickness': PLATE['thickness'],
              'round': 1.2, 'round_contact': 0.2})
    p.update(params or {})
    return p


def _combine(root, target, tools, op, name):
    coll = adsk.core.ObjectCollection.create()
    for t in tools:
        coll.add(t)
    ci = root.features.combineFeatures.createInput(target, coll)
    ci.operation = op
    ci.isKeepToolBodies = True
    f = root.features.combineFeatures.add(ci)
    f.name = name
    return f


def _temp_cut_ok(tbm, plate, tool, d=None):
    """Does plate - tool work as a temp boolean (tool nudged by d cm)? The Combine FEATURE
    is only created once this says yes: a refused feature, or a refused temp boolean,
    makes every later TemporaryBRepManager.get() in the job re-raise the ASM error,
    so tbm is fetched once by the caller and reused."""
    p, t = tbm.copy(plate), tbm.copy(tool)
    if d:
        m = adsk.core.Matrix3D.create()
        m.translation = adsk.core.Vector3D.create(*d)
        tbm.transform(t, m)
    try:
        return tbm.booleanOperation(p, t, adsk.fusion.BooleanTypes.DifferenceBooleanType)
    except RuntimeError:
        return False


def _cut_tool(tbm, root, plate, tool, label):
    """One Cut combine per Implant tool, so one bad tool does not take the others down.
    A tool whose face lands exactly on a plate face makes ASM refuse the boolean
    (ASM_INCONS_REL, seen on 1 of 9 tools); that one is cut by a copy nudged 5 um,
    which does NOT follow later line edits (reported as 'nudged')."""
    t0 = time.time()
    CUT = adsk.fusion.FeatureOperations.CutFeatureOperation
    if _temp_cut_ok(tbm, plate, tool):
        _combine(root, plate, [tool], CUT, 'OSP implant cut %s' % label)
        return {'tool': label, 'cut': 'ok', 'secs': round(time.time() - t0, 1)}
    for d in ((0, 0, 0.0005), (0, 0.0005, 0), (0.0005, 0, 0)):
        if not _temp_cut_ok(tbm, plate, tool, d):
            continue
        tmp = tbm.copy(tool)
        m = adsk.core.Matrix3D.create()
        m.translation = adsk.core.Vector3D.create(*d)
        tbm.transform(tmp, m)
        bf = root.features.baseFeatures.add()
        bf.startEdit()
        root.bRepBodies.add(tmp, bf)
        bf.finishEdit()
        bf.name = 'OSP implant tool %s (nudged)' % label
        ci = root.features.combineFeatures.createInput(plate, _coll([bf.bodies.item(0)]))
        ci.operation = CUT
        ci.isKeepToolBodies = False
        root.features.combineFeatures.add(ci).name = 'OSP implant cut %s (nudged)' % label
        return {'tool': label, 'cut': 'nudged', 'secs': round(time.time() - t0, 1)}
    return {'tool': label, 'cut': 'failed', 'secs': round(time.time() - t0, 1)}


def _coll(items):
    c = adsk.core.ObjectCollection.create()
    for i in items:
        c.add(i)
    return c


def build_implant(app, des, bone_post, outline_curves, params=None, report=None,
                  round_labels=None):
    """Guide Base on the post-op bone (c 0.2, t 2.2), the screws' Boss bodies joined, their
    Implant tool bodies cut (head thread, bore and, for a compression screw, the oval
    slot). Tagged 'run' = 'implant:<n>'. Returns the body.
    round_labels: round these screws' bosses too. Default none: Bone Screw's round_bosses
    tries up to ~50 radii per boss, each recomputing the plate and checking it against
    every tool; all 9 bosses of a distal-radius plate ran > 20 min. Use round_implant."""
    bs = _bs()
    root = des.rootComponent
    rep = {} if report is None else report
    plate, tag = _base_with_fallback(app, des, 'implant', 'OSP Implant', bone_post,
                                     outline_curves, [], implant_params(params), rep)
    des.timeline.moveToEnd()
    i0 = des.timeline.count
    before = set(b.entityToken for b in root.bRepBodies)
    occs, bosses, tools = [], [], []
    for tid, comp in sorted(screw_comps(des).items()):
        occ = _occ_of(des, comp)
        if occ is None:
            continue
        occs.append(occ)
        for b in occ.bRepBodies:
            if b.name.startswith('Boss'):
                bosses.append(b)
            elif b.name.startswith('Implant tool'):
                tools.append(b)
    t_join = time.time()
    try:
        if bosses:
            _combine(root, plate, bosses, adsk.fusion.FeatureOperations.JoinFeatureOperation,
                     'OSP implant join bosses')
        rep['join_s'] = round(time.time() - t_join, 1)
        tbm = adsk.fusion.TemporaryBRepManager.get()
        rep['cuts'] = [_cut_tool(tbm, root, plate, t, t.name.replace('Implant tool ', '').split(' ')[0])
                       for t in tools]
        rep['joined_bosses'] = len(bosses)
        rep['cut_tools'] = sum(1 for c in rep['cuts'] if c['cut'] != 'failed')
        rep['volume_before_rounds_mm3'] = round(plate.volume * 1000.0, 1)
        if occs and round_labels:
            t_r = time.time()
            rep['rounds'] = bs.round_bosses(app, _RootPlate(root, plate.name), plate.name,
                                            occs, labels=round_labels)
            rep['rounds_s'] = round(time.time() - t_r, 1)
    finally:
        _tag_run(des, i0, tag, before)
    plate = root.bRepBodies.itemByName(plate.name)
    rep.update({'solid': plate.isSolid, 'faces': plate.faces.count,
                'volume_mm3': round(plate.volume * 1000.0, 1)})
    return plate


def round_implant(app, des, labels, report=None):
    """Bone Screw's round_bosses on the current implant run, for the screws in labels
    (e.g. ['H1']). The fillets join that run, so Actualizar deletes them with it."""
    root = des.rootComponent
    a = des.attributes.itemByName(GROUP, 'run_implant')
    tag = a.value if a else None
    plate = None
    for b in root.bRepBodies:
        r = b.attributes.itemByName(GROUP, 'run')
        if r and r.value == tag and b.name.startswith('OSP Implant'):
            plate = b
    if plate is None:
        raise RuntimeError('no implant to round: build it first')
    occs = [o for o in (_occ_of(des, c) for _t, c in sorted(screw_comps(des).items())) if o]
    des.timeline.moveToEnd()
    i0 = des.timeline.count
    before = set(b.entityToken for b in root.bRepBodies)
    t0 = time.time()
    try:
        log = _bs().round_bosses(app, _RootPlate(root, plate.name), plate.name, occs,
                                 labels=list(labels))
    finally:
        _tag_run(des, i0, tag, before)
    if report is not None:
        report.update({'rounds': log, 'rounds_s': round(time.time() - t0, 1)})
    return log


def update_implant(app, des, bone_post, outline_curves, params=None, report=None,
                   round_labels=None):
    """Delete the previous implant run, build again."""
    gone = _delete_run(des, 'implant')
    if report is not None:
        report['deleted'] = gone
    return build_implant(app, des, bone_post, outline_curves, params, report, round_labels)


# --------------------------------------------------------------------------- #
# health
# --------------------------------------------------------------------------- #

def timeline_health(des):
    """[(index, name, healthState)] of every timeline item that is not healthy (0)."""
    out = []
    tl = des.timeline
    for k in range(tl.count):
        it = tl.item(k)
        try:
            if it.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
                out.append((k, it.name, int(it.healthState), it.errorOrWarningMessage[:80]))
        except Exception:
            out.append((k, '?', -1, ''))
    return out
