"""Osteotomy Planner - the working module (hot-reloaded on every command event).

One dialog, five tabs, one case state stored in the design:

  Case     proximal fragment, distal fragment in its INITIAL and FINAL position -> the rigid
           T (final -> initial), stored as a design attribute with its RMS and method.
           Plus the two bones the devices are fitted to: the WHOLE bone before the
           osteotomy (the guide sits on it) and the RECONSTRUCTION after it, gap closed
           with a loft or a round (the implant sits on it).
  Screws   trajectory lines (sketch lines, final position) tagged with fragment + role.
           They live in ONE editable sketch, 'Screw trajectories (editable)' (Bone Screw).
  Drills   Sync: every tagged line gets a parametric drill in the Drills component - a pipe
           along the line itself, then (distal) a Move by T into the initial position.
           Editing a line moves its screw, its drill and the guide built on it; no copy.
  Build    opens Guide Base with the guide bone (whole, pre-op) or the implant bone
           (reconstruction, post-op) already picked, or Bone Curve.
  Output   opens Polygon Trim or Batch STL Export.

OK runs the active tab's action. Identity is by attributes (traj_id, drill_of), never by
order. The design must be parametric: the pipes, moves and joints live in the timeline.
"""
import hashlib
import json
import math
import os
import sys
import time
import traceback

import adsk.core
import adsk.fusion

ADDIN_DIR = os.path.dirname(os.path.realpath(__file__))
if ADDIN_DIR not in sys.path:
    sys.path.insert(0, ADDIN_DIR)
import importlib  # noqa: E402
import osp_link  # noqa: E402
importlib.reload(osp_link)
L = osp_link

LOG_PATH = os.path.join(ADDIN_DIR, 'OsteotomyPlanner.log')
RES_DIR = os.path.join(ADDIN_DIR, 'resources')
VERSION = '0.2.0'
CMD_ID = 'OsteotomyPlanner_Plan'
CMD_NAME = 'Osteotomy Planner'
PANELS = ['SolidCreatePanel']
TOOLTIP = ('Osteotomy workflow in one dialog: fragments and their rigid move, screw '
           'trajectories, drill trajectories synced through the move, then guide and output.')
GROUP = 'OsteotomyPlanner'
SCREW_SKETCH = 'Screw trajectories (editable)'   # Bone Screw's sketch; older designs: 'Screw trajectories'
DRILL_COMP = 'Drills'
BS_GROUP = 'BoneScrew'          # Bone Screw tags its lines ('trajectory' = name)
RMS_WARN_MM = 0.05
DRILL_TOL_MM = 1e-3
CM = 10.0
MM = 0.1

BBOX_TOL_MM = 2.0              # a fragment may stick out of its bone's box by this much
# what the Build tab opens, and on which stored bone
BUILD = [('Guide on the whole bone (pre-op)', 'BoneGuide_Base', 'bone_preop'),
         ('Implant on the reconstruction (post-op)', 'BoneGuide_Base', 'bone_postop'),
         ('Bone Curve on the whole bone', 'BoneGuide_Curve', 'bone_preop'),
         ('Bone Curve on the reconstruction', 'BoneGuide_Curve', 'bone_postop')]
NEXT = {'out': [('PolygonTrim_Trim', 'Polygon Trim'), ('BatchSTLExport_Cmd', 'Batch STL Export')],
        'screws': [('BoneScrew_Place', 'Bone Screw')]}


def log(msg):
    try:
        with open(LOG_PATH, 'a', encoding='utf-8') as fh:
            fh.write('%s  %s\n' % (time.strftime('%H:%M:%S'), msg))
    except Exception:
        pass


def short_error(tb):
    lines = [s for s in tb.strip().splitlines() if s.strip()]
    return lines[-1] if lines else tb


class _State:
    pending = None


def state():
    m = sys.modules.get('osp_state')
    if m is None:
        import types
        m = types.ModuleType('osp_state')
        m.st = _State()
        sys.modules['osp_state'] = m
    return m.st


def _design(app):
    return adsk.fusion.Design.cast(app.activeProduct)


def is_parametric(app):
    des = _design(app)
    return bool(des) and des.designType == adsk.fusion.DesignTypes.ParametricDesignType


# --------------------------------------------------------------------------- #
# stored case
# --------------------------------------------------------------------------- #

def _attr(des, name, default=None):
    a = des.attributes.itemByName(GROUP, name)
    return a.value if a else default


def _set_attr(ent, name, value):
    a = ent.attributes.itemByName(GROUP, name)
    if a:
        a.value = value
    else:
        ent.attributes.add(GROUP, name, value)


def stored_T(des):
    v = _attr(des, 'T')
    return json.loads(v) if v else None


# --------------------------------------------------------------------------- #
# body points (world cm)
# --------------------------------------------------------------------------- #

def _raw_nodes(body):
    mb = adsk.fusion.MeshBody.cast(body)
    if mb:
        pm = mb.mesh or mb.displayMesh
        return list(pm.nodeCoordinatesAsDouble)
    mm = body.meshManager
    bb = body.boundingBox
    diag = bb.minPoint.distanceTo(bb.maxPoint) or 1.0
    calc = mm.createMeshCalculator()
    calc.surfaceTolerance = max(diag / 2000.0, 1.0e-4)
    calc.maxSideLength = diag / 20.0
    calc.maxAspectRatio = 10.0
    return list(calc.calculate().nodeCoordinatesAsDouble)


def body_points(body):
    """Mesh nodes of a body in world cm. A proxy's mesh may come back in component space:
    compare with the proxy's bounding box (always in context) and transform if needed."""
    c = _raw_nodes(body)
    pts = [(c[i], c[i + 1], c[i + 2]) for i in range(0, len(c), 3)]
    occ = getattr(body, 'assemblyContext', None)
    if occ and pts:
        bb = body.boundingBox
        cx = [(bb.minPoint.x + bb.maxPoint.x) / 2, (bb.minPoint.y + bb.maxPoint.y) / 2,
              (bb.minPoint.z + bb.maxPoint.z) / 2]
        lo = [min(p[i] for p in pts) for i in range(3)]
        hi = [max(p[i] for p in pts) for i in range(3)]
        mc = [(lo[i] + hi[i]) / 2 for i in range(3)]
        if math.dist(cx, mc) > 1e-3:
            m = occ.transform2
            out = []
            for p in pts:
                q = adsk.core.Point3D.create(*p)
                q.transformBy(m)
                out.append((q.x, q.y, q.z))
            pts = out
    return pts


def compute_T(dist_final, dist_init):
    """T: final -> initial. Copies of one body (same node count) -> exact fit on
    corresponding nodes; anything else (or a bad copy fit) -> ICP from principal axes."""
    res = {}
    best = None
    bf, bi = adsk.fusion.BRepBody.cast(dist_final), adsk.fusion.BRepBody.cast(dist_init)
    if bf and bi and bf.vertices.count == bi.vertices.count and bf.vertices.count >= 4:
        # copies of one solid keep their vertices in the same order: exact correspondence
        P = [(v.geometry.x, v.geometry.y, v.geometry.z) for v in bf.vertices]
        Q = [(v.geometry.x, v.geometry.y, v.geometry.z) for v in bi.vertices]
        T = L.fit_rigid(P, Q)
        e = L.rms(T, P, Q) * CM
        res['vertex_rms_mm'] = e
        if e < 1e-3:
            best = (T, e, 'copy (B-Rep vertices)')
    if best is not None:
        res['T'], res['rms_mm'], res['method'] = best
        return res
    P = body_points(dist_final)
    Q = body_points(dist_init)
    res.update({'n_final': len(P), 'n_init': len(Q)})
    if len(P) == len(Q) and P:
        T = L.fit_rigid(P, Q)
        e = L.rms(T, P, Q) * CM
        res['copy_rms_mm'] = e
        if e < 1e-3:
            best = (T, e, 'copy')
    if best is None:
        T, e = L.icp(P, Q)
        best = (T, e * CM, 'icp')
        res['icp_rms_mm'] = best[1]
    res['T'], res['rms_mm'], res['method'] = best
    return res


def _box_out_mm(inner, outer):
    """How far (mm) inner's bounding box sticks out of outer's, worst axis."""
    a, b = inner.boundingBox, outer.boundingBox
    out = 0.0
    for lo_i, hi_i, lo_o, hi_o in ((a.minPoint.x, a.maxPoint.x, b.minPoint.x, b.maxPoint.x),
                                   (a.minPoint.y, a.maxPoint.y, b.minPoint.y, b.maxPoint.y),
                                   (a.minPoint.z, a.maxPoint.z, b.minPoint.z, b.maxPoint.z)):
        out = max(out, lo_o - lo_i, hi_i - hi_o)
    return out * CM


def check_bones(dist_init, dist_final, bone_pre, bone_post):
    """The distal fragment must lie in the whole bone where it is now, and in the
    reconstruction where it goes. A box test: catches a swapped or wrong body."""
    warn = []
    for frag, bone, what in ((dist_init, bone_pre, 'Distal initial is not inside the whole bone'),
                             (dist_final, bone_post, 'Distal final is not inside the reconstruction')):
        d = _box_out_mm(frag, bone)
        if d > BBOX_TOL_MM:
            warn.append('%s (sticks out %.1f mm) - check the bodies.' % (what, d))
    return warn


def store_case(des, prox, dist_init, dist_final, res, bone_pre=None, bone_post=None):
    _set_attr(des, 'T', json.dumps(res['T']))
    _set_attr(des, 'T_rms_mm', '%.6g' % res['rms_mm'])
    _set_attr(des, 'T_method', res['method'])
    _set_attr(des, 'bodies', json.dumps({'proximal': prox.entityToken if prox else None,
                                         'distal_initial': dist_init.entityToken,
                                         'distal_final': dist_final.entityToken,
                                         'bone_preop': bone_pre.entityToken if bone_pre else None,
                                         'bone_postop': bone_post.entityToken if bone_post else None}))
    for b, role in ((bone_pre, 'guide_bone'), (bone_post, 'implant_bone')):
        if b is not None:
            _set_attr(b, 'role', role)
    _set_attr(des, 'T_time', time.strftime('%Y-%m-%d %H:%M:%S'))


def stored_bodies(des):
    v = _attr(des, 'bodies')
    out = {}
    if v:
        for k, tok in json.loads(v).items():
            ents = des.findEntityByToken(tok) if tok else []
            out[k] = ents[0] if ents else None
    return out


# --------------------------------------------------------------------------- #
# trajectories
# --------------------------------------------------------------------------- #

def _world(sp):
    g = sp.worldGeometry
    return (g.x, g.y, g.z)


def trajectories(des):
    """Tagged screw / k-wire lines: {traj_id: (line, fragment, role)}."""
    out = {}
    for a in des.findAttributes(GROUP, 'traj_id'):
        ln = adsk.fusion.SketchLine.cast(a.parent)
        if ln is None or not ln.isValid:
            continue
        fr = ln.attributes.itemByName(GROUP, 'fragment')
        ro = ln.attributes.itemByName(GROUP, 'role')
        out[a.value] = (ln, fr.value if fr else 'distal', ro.value if ro else 'screw')
    return out


def untagged_bone_screw_lines(des):
    out = []
    for a in des.findAttributes(BS_GROUP, 'trajectory'):
        ln = adsk.fusion.SketchLine.cast(a.parent)
        if ln and ln.isValid and not ln.attributes.itemByName(GROUP, 'traj_id'):
            out.append((a.value, ln))
    return out


def tag_lines(des, lines, fragment, role):
    have = trajectories(des)
    used = set(have)
    done = []
    for ln in lines:
        cur = ln.attributes.itemByName(GROUP, 'traj_id')
        if cur:
            tid = cur.value
        else:
            bs = ln.attributes.itemByName(BS_GROUP, 'trajectory')
            tid = bs.value if bs and bs.value not in used else None
            k = 1
            while tid is None or tid in used:
                tid = ('K%d' if role == 'kwire' else 'S%d') % k
                k += 1
            ln.attributes.add(GROUP, 'traj_id', tid)
        used.add(tid)
        _set_attr(ln, 'fragment', fragment)
        _set_attr(ln, 'role', role)
        done.append(tid)
    return done


def untag_lines(lines):
    n = 0
    for ln in lines:
        for k in ('traj_id', 'fragment', 'role'):
            a = ln.attributes.itemByName(GROUP, k)
            if a:
                a.deleteMe()
                n += 1
    return n


# --------------------------------------------------------------------------- #
# sync: parametric drills
# --------------------------------------------------------------------------- #

def _drill_comp(des):
    root = des.rootComponent
    for o in root.occurrences:
        if o.component.name == DRILL_COMP:
            return o.component, o
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = DRILL_COMP
    return occ.component, occ


def twins(des):
    """Legacy one-shot copies made by Sync before 0.2.0 (they do not follow edits)."""
    out = {}
    for a in des.findAttributes(GROUP, 'twin_of'):
        ln = adsk.fusion.SketchLine.cast(a.parent)
        if ln and ln.isValid:
            out[a.value] = ln
    return out


def T_hash(T):
    return hashlib.sha1(json.dumps([round(c, 9) for c in T]).encode()).hexdigest()[:12]


def local_move(T, occ):
    """T (world, final -> initial) expressed in the Drills component's own space."""
    O = list(occ.transform2.asArray())
    if all(abs(O[k] - (1.0 if k % 5 == 0 else 0.0)) < 1e-12 for k in range(16)):
        return list(T)
    return L.mul(L.invert(O), L.mul(T, O))


def _feature_of(des, ent, key, cls):
    a = ent.attributes.itemByName(GROUP, key)
    if not a:
        return None
    ents = des.findEntityByToken(a.value)
    f = cls.cast(ents[0]) if ents else None
    return f if f and f.isValid else None


def drill_bodies(des):
    """Parametric drill bodies: {traj_id: BRepBody (native, in the Drills component)}."""
    out = {}
    for a in des.findAttributes(GROUP, 'drill_of'):
        b = adsk.fusion.BRepBody.cast(a.parent)
        if b and b.isValid:
            out[a.value] = b
    return out


def drill_state(des, T=None):
    """{traj_id: 'ok' | 'missing' | 'stale'} for every tagged trajectory."""
    T = T if T is not None else stored_T(des)
    out = {}
    for tid, (ln, frag, _role) in trajectories(des).items():
        pipe = _feature_of(des, ln, 'drill_pipe', adsk.fusion.PipeFeature)
        mv = _feature_of(des, ln, 'drill_move', adsk.fusion.MoveFeature)
        th = ln.attributes.itemByName(GROUP, 'drill_T')
        if pipe is None:
            out[tid] = 'missing'
        elif (frag == 'distal') != (mv is not None) or (
                mv is not None and (T is None or th is None or th.value != T_hash(T))):
            out[tid] = 'stale'
        else:
            out[tid] = 'ok'
    return out


def _axis_err_mm(body, occ, a, b):
    """Largest distance of the wanted ends a, b (world cm) from the drill body's axis."""
    bd = body.createForAssemblyContext(occ) if occ else body
    cyl = next((f.geometry for f in bd.faces
                if f.geometry.surfaceType == adsk.core.SurfaceTypes.CylinderSurfaceType), None)
    if cyl is None:
        return float('inf')
    o, u = cyl.origin, cyl.axis.copy()
    u.normalize()
    err = 0.0
    for p in (a, b):
        w = adsk.core.Vector3D.create(p[0] - o.x, p[1] - o.y, p[2] - o.z)
        err = max(err, w.crossProduct(u).length * CM)
    return err


def _make_drill(des, comp, ln, tid, frag, role, diam_mm, T, M):
    path = comp.features.createPath(ln, False)
    pin = comp.features.pipeFeatures.createInput(path, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    pin.sectionSize = adsk.core.ValueInput.createByReal(diam_mm * MM)
    pipe = comp.features.pipeFeatures.add(pin)
    pipe.name = 'Drill %s' % tid
    body = pipe.bodies.item(0)
    body.name = 'Drill %s %s %.1f' % (tid, role, diam_mm)
    _set_attr(body, 'drill_of', tid)
    _set_attr(body, 'fragment', frag)
    _set_attr(ln, 'drill_pipe', pipe.entityToken)
    for k in ('drill_move', 'drill_T'):
        a = ln.attributes.itemByName(GROUP, k)
        if a:
            a.deleteMe()
    if frag == 'distal':
        m = adsk.core.Matrix3D.create()
        m.setWithArray(M)
        mi = comp.features.moveFeatures.createInput2(adsk.core.ObjectCollection.createWithArray([body]))
        mi.defineAsFreeMove(m)
        mv = comp.features.moveFeatures.add(mi)
        mv.name = 'Drill %s to initial' % tid
        _set_attr(ln, 'drill_move', mv.entityToken)
        _set_attr(ln, 'drill_T', T_hash(T))
    return body


def sync(des, diam_screw_mm=2.4, diam_kwire_mm=2.0):
    """One parametric drill per tagged trajectory, built on the trajectory line itself.

    The drill is a pipe along the editable line, in the Drills component; a distal drill
    is then moved by T (final -> initial) with its own Move feature. Editing the line
    moves screw, drill and whatever is built on the drill at the next compute - no
    re-sync. Sync is only needed for new lines, a changed fragment, a new T or diameter.
    """
    T = stored_T(des)
    if T is None:
        raise RuntimeError('No rigid move stored yet: run the Case tab first.')
    trs = trajectories(des)
    if not trs:
        raise RuntimeError('No tagged trajectory lines: tag them in the Screws tab.')
    comp, occ = _drill_comp(des)
    M = local_move(T, occ)
    st = drill_state(des, T)
    rep = {'created': [], 'rebuilt': [], 'kept': [], 'resized': [], 'orphans': [],
           'legacy_twins': sorted(twins(des)), 'max_err_mm': 0.0}
    for tid, (ln, frag, role) in sorted(trs.items()):
        d = diam_kwire_mm if role == 'kwire' else diam_screw_mm
        pipe = _feature_of(des, ln, 'drill_pipe', adsk.fusion.PipeFeature)
        if st[tid] == 'stale':
            mv = _feature_of(des, ln, 'drill_move', adsk.fusion.MoveFeature)
            for f in (mv, pipe):
                if f:
                    f.deleteMe()
            pipe = None
        if pipe is None:
            body = _make_drill(des, comp, ln, tid, frag, role, d, T, M)
            rep['rebuilt' if st[tid] == 'stale' else 'created'].append(tid)
        else:
            if abs(pipe.sectionSize.value - d * MM) > 1e-9:
                pipe.sectionSize.value = d * MM
                rep['resized'].append(tid)
            else:
                rep['kept'].append(tid)
            body = drill_bodies(des).get(tid) or pipe.bodies.item(0)
        a, b = L.twin_ends(T, frag, _world(ln.startSketchPoint), _world(ln.endSketchPoint))
        rep['max_err_mm'] = max(rep['max_err_mm'], _axis_err_mm(body, occ, a, b))
    rep['orphans'] = sorted(t for t in drill_bodies(des) if t not in trs)
    rep['ok'] = rep['max_err_mm'] < DRILL_TOL_MM
    _set_attr(des, 'sync_time', time.strftime('%Y-%m-%d %H:%M:%S'))
    return rep


# --------------------------------------------------------------------------- #
# dialog
# --------------------------------------------------------------------------- #

def _sel(inputs, iid):
    s = inputs.itemById(iid)
    return [s.selection(i).entity for i in range(s.selectionCount)] if s else []


def _status(des):
    if des is None:
        return 'No active design.'
    lines = []
    T = stored_T(des)
    if T:
        lines.append('Move stored: %s, RMS %s mm (%s)' % (_attr(des, 'T_method'), _attr(des, 'T_rms_mm'),
                                                          _attr(des, 'T_time')))
    else:
        lines.append('No move stored yet.')
    bodies = stored_bodies(des)
    for k, label in (('bone_preop', 'Guide bone (whole, pre-op)'),
                     ('bone_postop', 'Implant bone (reconstruction, post-op)')):
        b = bodies.get(k)
        lines.append('%s: %s' % (label, b.name if b else '<b>not set</b>'))
    trs = trajectories(des)
    nd = sum(1 for v in trs.values() if v[1] == 'distal')
    lines.append('Trajectories: %d (%d distal, %d proximal)' % (len(trs), nd, len(trs) - nd))
    if trs:
        ds = drill_state(des, T)
        todo = sorted(t for t, v in ds.items() if v != 'ok')
        lines.append('Drills to sync: %s' % (', '.join(todo) if todo else 'none (they follow the lines)'))
    tw = twins(des)
    if tw:
        lines.append('Old drill copies (do not follow edits): %s' % ', '.join(sorted(tw)))
    un = untagged_bone_screw_lines(des)
    if un:
        lines.append('Untagged Bone Screw lines: %s' % ', '.join(sorted(n for n, _l in un)))
    return '<br>'.join(lines)


def on_created(app, cmd):
    st = state()
    st.pending = None
    des = _design(app)
    cmd.setDialogInitialSize(380, 520)
    cmd.okButtonText = 'Run tab action'
    inp = cmd.commandInputs
    t = inp.addTabCommandInput('tab_case', 'Case').children
    for iid, name, tip, lim in (('prox', 'Proximal', 'Fixed fragment (optional)', (0, 1)),
                                ('dinit', 'Distal initial', 'Distal fragment where it is now (drilling)', (1, 1)),
                                ('dfinal', 'Distal final', 'Distal fragment in its planned position (screws)', (1, 1)),
                                ('bpre', 'Whole bone (pre-op)', 'The bone before the osteotomy, in one '
                                 'piece. The guide is fitted to it.', (1, 1)),
                                ('bpost', 'Reconstruction (post-op)', 'The bone after the osteotomy with '
                                 'the gap closed (a loft or a round between the fragments). The implant '
                                 'is fitted to it.', (1, 1))):
        s = t.addSelectionInput(iid, name, tip)
        s.addSelectionFilter('SolidBodies')
        s.addSelectionFilter('MeshBodies')
        s.setSelectionLimits(*lim)
    t.addTextBoxCommandInput('case_help', '', 'OK computes the move final -> initial and stores it '
                             'in the design. Copies of one body fit exactly; otherwise ICP.', 3, True)

    t = inp.addTabCommandInput('tab_screws', 'Screws').children
    s = t.addSelectionInput('lines', 'Lines', 'Trajectory lines in the final position')
    s.addSelectionFilter('SketchLines')
    s.setSelectionLimits(0, 0)
    dd = t.addDropDownCommandInput('frag', 'Fragment', adsk.core.DropDownStyles.TextListDropDownStyle)
    dd.listItems.add('distal', True)
    dd.listItems.add('proximal', False)
    dd = t.addDropDownCommandInput('role', 'Role', adsk.core.DropDownStyles.TextListDropDownStyle)
    dd.listItems.add('screw', True)
    dd.listItems.add('kwire', False)
    t.addBoolValueInput('untag', 'Remove tags instead', True, '', False)
    t.addBoolValueInput('open_bs', 'Then open Bone Screw', True, '', False)

    t = inp.addTabCommandInput('tab_drills', 'Drills').children
    t.addValueInput('d_screw', 'Screw drill', 'mm', adsk.core.ValueInput.createByReal(0.24))
    t.addValueInput('d_kwire', 'K-wire drill', 'mm', adsk.core.ValueInput.createByReal(0.20))
    t.addTextBoxCommandInput('drill_help', '', 'OK syncs: each tagged line gets a drill built on the '
                             'line itself (distal ones moved to the initial position). Edit the line '
                             'afterwards and the drill and guide follow; sync again only for new lines, '
                             'a new move or a new diameter.', 4, True)

    t = inp.addTabCommandInput('tab_guide', 'Build').children
    dd = t.addDropDownCommandInput('next_guide', 'Open', adsk.core.DropDownStyles.TextListDropDownStyle)
    for k, (label, _cid, _bone) in enumerate(BUILD):
        dd.listItems.add(label, k == 0)
    t.addTextBoxCommandInput('guide_help', '', 'Opens Guide Base (or Bone Curve) with its bone already '
                             'picked: the whole bone for the guide, the reconstruction for the implant. '
                             'Guide Base takes the drill cylinders of the Drills component as drills.', 4, True)
    t = inp.addTabCommandInput('tab_out', 'Output').children
    dd = t.addDropDownCommandInput('next_out', 'Open', adsk.core.DropDownStyles.TextListDropDownStyle)
    for k, (cid, label) in enumerate(NEXT['out']):
        dd.listItems.add(label, k == 0)
    t.addTextBoxCommandInput('out_help', '', 'Trim the guide by its outline, then export the STLs.', 2, True)

    info = inp.addTextBoxCommandInput('info', '', '', 8, True)
    info.isFullWidth = True
    if not is_parametric(app):
        info.formattedText = ('<b>This design is not parametric.</b> The planner keeps its links '
                              'in the timeline; turn on Capture Design History first.')
    else:
        info.formattedText = _status(des)
        bodies = stored_bodies(des)
        for iid, k in (('prox', 'proximal'), ('dinit', 'distal_initial'), ('dfinal', 'distal_final'),
                       ('bpre', 'bone_preop'), ('bpost', 'bone_postop')):
            if bodies.get(k):
                try:
                    inp.itemById(iid).addSelection(bodies[k])
                except Exception:
                    pass


def active_tab(inputs):
    for tid in ('tab_case', 'tab_screws', 'tab_drills', 'tab_guide', 'tab_out'):
        t = inputs.itemById(tid)
        if t and t.isActive:
            return tid
    return 'tab_case'


def on_input_changed(app, cmd, iid):
    pass


def on_validate(cmd):
    app = adsk.core.Application.get()
    if not is_parametric(app):
        return False
    inp = cmd.commandInputs
    tab = active_tab(inp)
    if tab == 'tab_case':
        return all(bool(_sel(inp, k)) for k in ('dinit', 'dfinal', 'bpre', 'bpost'))
    if tab == 'tab_screws':
        return bool(_sel(inp, 'lines')) or bool(inp.itemById('open_bs').value)
    return True


def run_tab(app, inp, tab):
    des = _design(app)
    st = state()
    if tab == 'tab_case':
        prox = (_sel(inp, 'prox') or [None])[0]
        di, df = _sel(inp, 'dinit')[0], _sel(inp, 'dfinal')[0]
        bpre, bpost = _sel(inp, 'bpre')[0], _sel(inp, 'bpost')[0]
        res = compute_T(df, di)
        store_case(des, prox, di, df, res, bpre, bpost)
        msg = 'Move stored (%s), RMS %.4g mm.' % (res['method'], res['rms_mm'])
        if res['rms_mm'] > RMS_WARN_MM:
            msg += ' WARNING: above %.2f mm - check the bodies are the same fragment.' % RMS_WARN_MM
        res['bone_warnings'] = check_bones(di, df, bpre, bpost)
        for w in res['bone_warnings']:
            msg += ' WARNING: ' + w
        return msg, res
    if tab == 'tab_screws':
        lines = _sel(inp, 'lines')
        if inp.itemById('untag').value:
            msg = 'Removed %d tags.' % untag_lines(lines)
        else:
            frag = inp.itemById('frag').selectedItem.name
            role = inp.itemById('role').selectedItem.name
            msg = 'Tagged %s as %s %s.' % (', '.join(tag_lines(des, lines, frag, role)) or 'nothing', frag, role)
        if inp.itemById('open_bs').value:
            st.pending = NEXT['screws'][0][0]
        return msg, None
    if tab == 'tab_drills':
        rep = sync(des, inp.itemById('d_screw').value * CM, inp.itemById('d_kwire').value * CM)
        msg = ('Sync: %d created, %d rebuilt, %d resized, %d kept, orphans %s. Max axis error %.2g mm (%s).'
               % (len(rep['created']), len(rep['rebuilt']), len(rep['resized']), len(rep['kept']),
                  ', '.join(rep['orphans']) or 'none', rep['max_err_mm'], 'OK' if rep['ok'] else 'FAIL'))
        if rep['legacy_twins']:
            msg += (' Old drill copies still in "Drill trajectories" (%s): they do not follow edits; '
                    'delete them and their pipes.' % ', '.join(rep['legacy_twins']))
        return msg, rep
    if tab == 'tab_guide':
        _label, cid, bone_key = BUILD[inp.itemById('next_guide').selectedItem.index]
        bone = stored_bodies(des).get(bone_key)
        if bone is None:
            return 'Store the case first (Case tab): the whole bone and the reconstruction are missing.', None
        # read once by Bone Guide when its dialog opens (pre-picks the bone)
        _set_attr(des, 'next_bone', bone.entityToken)
        st.pending = cid
        return '', None
    st.pending = NEXT['out'][inp.itemById('next_out').selectedItem.index][0]
    return '', None


def on_execute(app, ui, cmd):
    msg, _res = run_tab(app, cmd.commandInputs, active_tab(cmd.commandInputs))
    log(msg)
    if msg:
        ui.messageBox(msg, CMD_NAME)


def on_destroy(app, cmd):
    """Launch the next command only after this one has terminated (no nested command)."""
    st = state()
    cid, st.pending = st.pending, None
    if cid:
        cd = app.userInterface.commandDefinitions.itemById(cid)
        if cd:
            cd.execute()
        else:
            app.userInterface.messageBox('%s is not loaded.' % cid, CMD_NAME)


# --------------------------------------------------------------------------- #
# install
# --------------------------------------------------------------------------- #

def _install_native(app, ui, created_handler_factory):
    old = ui.commandDefinitions.itemById(CMD_ID)
    if old:
        old.deleteMe()
    folder = os.path.join(RES_DIR, 'planner')
    cd = ui.commandDefinitions.addButtonDefinition(CMD_ID, CMD_NAME, TOOLTIP,
                                                   folder if os.path.isdir(folder) else '')
    cd.commandCreated.add(created_handler_factory())
    placed = []
    for pid in PANELS:
        panel = ui.allToolbarPanels.itemById(pid)
        if panel and not panel.controls.itemById(CMD_ID):
            panel.controls.addCommand(cd)
            placed.append(pid)
    return ', '.join(placed)


def _uninstall_native(ui):
    for pid in PANELS:
        panel = ui.allToolbarPanels.itemById(pid)
        c = panel.controls.itemById(CMD_ID) if panel else None
        if c:
            c.deleteMe()
    cd = ui.commandDefinitions.itemById(CMD_ID)
    if cd:
        cd.deleteMe()


def shutdown():
    pass


# --------------------------------------------------------------------------- #
# dev bridge
# --------------------------------------------------------------------------- #

def _find_body(app, name):
    des = _design(app)
    for comp in [des.rootComponent] + [o.component for o in des.rootComponent.allOccurrences]:
        for b in list(comp.bRepBodies) + list(comp.meshBodies):
            if b.name == name:
                return b
    return None


def dev_status(app, job):
    des = _design(app)
    return {'parametric': is_parametric(app), 'status': _status(des).split('<br>'),
            'T': stored_T(des)}


def dev_case(app, job):
    des = _design(app)
    prox = _find_body(app, job['proximal']) if job.get('proximal') else None
    di, df = _find_body(app, job['distal_initial']), _find_body(app, job['distal_final'])
    bpre = _find_body(app, job['bone_preop']) if job.get('bone_preop') else None
    bpost = _find_body(app, job['bone_postop']) if job.get('bone_postop') else None
    res = compute_T(df, di)
    store_case(des, prox, di, df, res, bpre, bpost)
    if bpre and bpost:
        res['bone_warnings'] = check_bones(di, df, bpre, bpost)
    return res


def dev_sync(app, job):
    return sync(_design(app), job.get('d_screw', 2.4), job.get('d_kwire', 2.0))


DEV_COMMANDS = {'status': dev_status, 'case': dev_case, 'sync': dev_sync}

# --- PSI toolbar tab (psi_tab.py, shared by the suite) ----------------------------------- #

PSI_ENTRIES = [(CMD_ID, 'implant')]


def install(*args):
    res = _install_native(*args)
    import psi_tab
    psi_tab.adopt(args[1], PSI_ENTRIES)
    return res


def uninstall(ui):
    import psi_tab
    for cid, _g in PSI_ENTRIES:
        psi_tab.unplace(ui, cid)
    _uninstall_native(ui)
