"""Osteotomy Planner - the working module (hot-reloaded on every command event).

One dialog, four tabs, one case stored in the design (attributes, never order):

  Caso          the fragments (proximal, distal initial / final), the whole bone pre-op,
                the reconstruction post-op, optional ulna and the side. Picks are kept in
                state and the selections cleared (no blue highlight over the bones).
                Proponer: T (final -> initial), anatomical frame and the template lines
                (osp_engine.py) into 'Screw trajectories (editable)', tagged, plus drills.
  Trayectorias  overlay + drag of entry / tip (osp_edit.py); per-line type; Aplicar builds
                the screws (Bone Screw) and syncs the drills.
  Guia          proposed outline (editable closed spline) on the pre-op bone, live mesh
                preview, Construir / Actualizar (Bone Guide) - osp_build.py.
  Implante      the same on the post-op bone, plus the screws' implant tools and bosses.

Buttons set st.pending and call cmd.doExecute(False): the model edit runs in execute and
the dialog stays open. OK only closes.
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
VERSION = '0.3.0'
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


# --------------------------------------------------------------------------- #
# 0.3 dialog: Caso / Trayectorias / Guia / Implante
# --------------------------------------------------------------------------- #

CASE_INPUTS = [  # input id, stored key, label, tooltip, required
    ('prox', 'proximal', 'Fragmento proximal', 'The fixed fragment', True),
    ('dinit', 'distal_initial', 'Distal inicial', 'Distal fragment where it is now (drilling)', True),
    ('dfinal', 'distal_final', 'Distal final', 'Distal fragment in its planned position (screws)', True),
    ('bpre', 'bone_preop', 'Hueso pre-op', 'The whole bone before the osteotomy: the guide sits on it', True),
    ('bpost', 'bone_postop', 'Hueso post-op', 'The reconstruction with the gap closed (loft): the implant '
     'sits on it', True),
    ('ulna', 'ulna', 'Cubito (opcional)', 'Sets the radial direction; without it the radial styloid does', False),
]
KIND_LABELS = [('locking', 'Bloqueo'), ('compression', 'Cortical deslizante'),
               ('cortex', 'Cortical semiesfera')]
OFF = 'Excluir'
ENGINE_NAME = {'proximal': 'prox', 'distal_final': 'dist_final', 'bone_preop': 'pre',
               'bone_postop': 'post', 'ulna': 'ulna'}
FRAG_MESH = {'distal': 'dist_final', 'proximal': 'prox'}
OUTLINE = {'guide': ('Guide outline (editable)', 'bone_preop', 'pre'),
           'implant': ('Implant outline (editable)', 'bone_postop', 'post')}
TABS = ('tab_case', 'tab_traj', 'tab_guide', 'tab_impl')


def _edit():
    import osp_edit
    if getattr(state(), 'edit_loaded', None) is not osp_edit:
        importlib.reload(osp_edit)
        state().edit_loaded = osp_edit
    return osp_edit


def _build_mod():
    import osp_build
    importlib.reload(osp_build)
    return osp_build


def _case(des):
    """Stored bodies plus the ulna, and the side ('R' | 'L')."""
    out = stored_bodies(des)
    tok = _attr(des, 'ulna')
    ents = des.findEntityByToken(tok) if tok else []
    out['ulna'] = ents[0] if ents else None
    return out


def _side(des):
    return _attr(des, 'side', 'R')


def _button(t, iid, label):
    b = t.addBoolValueInput(iid, label, False, '', False)
    b.isFullWidth = True
    return b


def _apply_T_mm(T, q):
    p = L.apply(T, (q[0] * MM, q[1] * MM, q[2] * MM))
    return (p[0] * CM, p[1] * CM, p[2] * CM)


def on_created(app, cmd):
    st = state()
    st.pending = None
    st.cmd = cmd
    st.hidden = []
    st.preview = {}
    st.kind_inputs = {}
    st.gen = getattr(st, 'gen', 0) + 1
    des = _design(app)
    st.case = _case(des) if des else {}
    cmd.setDialogInitialSize(420, 600)
    cmd.okButtonText = 'Cerrar'
    inp = cmd.commandInputs

    t = inp.addTabCommandInput('tab_case', 'Caso').children
    for iid, _k, name, tip, _req in CASE_INPUTS:
        s = t.addSelectionInput(iid, name, tip)
        s.addSelectionFilter('SolidBodies')
        s.addSelectionFilter('MeshBodies')
        s.setSelectionLimits(0, 1)
    dd = t.addDropDownCommandInput('side', 'Lateralidad', adsk.core.DropDownStyles.TextListDropDownStyle)
    side = _side(des) if des else 'R'
    dd.listItems.add('Derecha', side == 'R')
    dd.listItems.add('Izquierda', side == 'L')
    t.addTextBoxCommandInput('case_info', '', '', 7, True)
    _button(t, 'btn_propose', 'Proponer trayectorias')

    t = inp.addTabCommandInput('tab_traj', 'Trayectorias').children
    t.addTextBoxCommandInput('traj_help', '', 'Arrastra la entrada (sobre el hueso; Mayus = mover la '
                             'linea entera) o la punta (gira alrededor de la entrada). El tipo de cada '
                             'linea se elige en la tabla.', 3, True)
    tbl = t.addTableCommandInput('traj_tbl', 'Lineas', 3, '1:4:2')
    tbl.maximumVisibleRows = 14
    tbl.minimumVisibleRows = 4
    _button(t, 'btn_apply', 'Aplicar: tornillos y brocas')

    for key, tab_id, tab_name, c, th, mg in (('guide', 'tab_guide', 'Guia', 0.2, 3.5, 3.6),
                                              ('implant', 'tab_impl', 'Implante', 0.2, 2.2, 3.0)):
        t = inp.addTabCommandInput(tab_id, tab_name).children
        p = key[0]
        t.addValueInput(p + '_margin', 'Margen del contorno', 'mm', adsk.core.ValueInput.createByReal(mg * MM))
        _button(t, p + '_outline', 'Proponer contorno')
        t.addValueInput(p + '_c', 'Holgura', 'mm', adsk.core.ValueInput.createByReal(c * MM))
        t.addValueInput(p + '_t', 'Espesor', 'mm', adsk.core.ValueInput.createByReal(th * MM))
        t.addBoolValueInput(p + '_prev', 'Vista previa', True, '', True)
        _button(t, p + '_build', 'Construir / Actualizar')
        t.addTextBoxCommandInput(p + '_help', '', 'Edita el boceto "%s" y pulsa Construir / Actualizar.'
                                 % OUTLINE[key][0], 2, True)
        if key == 'implant':
            t.addStringValueInput('i_round_ids', 'Redondear tornillos', 'H1')
            _button(t, 'i_round', 'Redondear bosses')
            t.addTextBoxCommandInput('i_round_help', '', 'Redondea los bosses de los tornillos indicados '
                                     '(H1, H2...). Cada uno tarda de 1 a 3 min; hazlo al final.', 2, True)

    info = inp.addTextBoxCommandInput('info', '', '', 4, True)
    info.isFullWidth = True
    if not is_parametric(app):
        info.formattedText = ('<b>This design is not parametric.</b> Turn on Capture Design History first.')
        return
    _edit().wire_mouse(cmd, _on_line_written)
    _refresh_case_info(inp)
    _refresh_table(app, inp)
    _start_session(app)


def _refresh_case_info(inp):
    st = state()
    rows = []
    for _iid, k, name, _tip, req in CASE_INPUTS:
        b = st.case.get(k)
        rows.append('%s: %s' % (name, b.name if b else ('<b>falta</b>' if req else '-')))
    inp.itemById('case_info').formattedText = '<br>'.join(rows)


def _note(inp, msg):
    log(msg)
    i = inp.itemById('info')
    if i:
        i.formattedText = msg


def _rows(des):
    """Tagged lines in a stable order: distal screws, proximal screws, k-wires."""
    out = []
    for tid, (ln, frag, role) in trajectories(des).items():
        a = ln.attributes.itemByName(GROUP, 'kind')
        kind = a.value if a else ('kwire' if role == 'kwire' else 'locking')
        inc = ln.attributes.itemByName(GROUP, 'include')
        out.append({'id': tid, 'line': ln, 'fragment': frag, 'role': role, 'kind': kind,
                    'include': not (inc and inc.value == '0'), 'mesh': FRAG_MESH.get(frag, frag)})
    order = {'distal': 0, 'proximal': 1}
    out.sort(key=lambda r: (r['role'] == 'kwire', order.get(r['fragment'], 2),
                            int(''.join(c for c in r['id'] if c.isdigit()) or 0), r['id']))
    return out


def _refresh_table(app, inp):
    st = state()
    tbl = adsk.core.TableCommandInput.cast(inp.itemById('traj_tbl'))
    tbl.clear()
    st.gen += 1
    st.kind_inputs = {}
    ci = tbl.commandInputs
    for k, r in enumerate(_rows(_design(app))):
        g = st.gen
        name = ci.addTextBoxCommandInput('n%d_%s' % (g, r['id']), '', r['id'], 1, True)
        dd = ci.addDropDownCommandInput('k%d_%s' % (g, r['id']), '', adsk.core.DropDownStyles.TextListDropDownStyle)
        opts = [('kwire', 'K-wire')] if r['role'] == 'kwire' else KIND_LABELS
        for key, label in opts:
            dd.listItems.add(label, r['include'] and r['kind'] == key)
        dd.listItems.add(OFF, not r['include'])
        if dd.selectedItem is None:
            dd.listItems.item(0).isSelected = True
        p0, p1 = _edit().line_ends(r['line'])
        ln = ci.addTextBoxCommandInput('l%d_%s' % (g, r['id']), '', '%.1f mm' % math.dist(p0, p1), 1, True)
        tbl.addCommandInput(name, k, 0)
        tbl.addCommandInput(dd, k, 1)
        tbl.addCommandInput(ln, k, 2)
        st.kind_inputs[dd.id] = (r['id'], dict(opts + [('off', OFF)]))


def _start_session(app):
    des = _design(app)
    st = state()
    rows = _rows(des)
    E = _edit()
    if not rows:
        E.state().session = None
        E.draw(app, None)
        return
    frag = {FRAG_MESH['distal']: st.case.get('distal_final'), FRAG_MESH['proximal']: st.case.get('proximal')}
    s = E.new_session(rows, frag)
    s['active'] = True
    s['extra'] = _draw_preview
    E.draw(app, s, _draw_preview)


def _on_line_written(app, row):
    st = state()
    inp = st.cmd.commandInputs if getattr(st, 'cmd', None) else None
    if inp is None:
        return
    p0, p1 = row['p0'], row['p1']
    box = inp.itemById('l%d_%s' % (st.gen, row['id']))
    if box:
        box.formattedText = '%.1f mm' % math.dist(p0, p1)
    _note(inp, '%s movida. Aplicar reconstruye los tornillos; las brocas y tubos la siguen solos.' % row['id'])


def _sync_visibility(app, tab):
    """Trayectorias: hide the whole pre-op bone and the initial distal fragment so the
    lines sit on the fragments they belong to. Restored on leaving the tab or closing."""
    st = state()
    want = tab == 'tab_traj'
    if want and not st.hidden:
        for k in ('bone_preop', 'distal_initial'):
            b = st.case.get(k)
            if b is not None and b.isValid and b.isLightBulbOn:
                b.isLightBulbOn = False
                st.hidden.append(b)
    elif not want and st.hidden:
        _restore_visibility()


def _restore_visibility():
    st = state()
    for b in getattr(st, 'hidden', []) or []:
        try:
            if b.isValid:
                b.isLightBulbOn = True
        except Exception:
            pass
    st.hidden = []


# --------------------------------------------------------------------------- #
# outline and preview
# --------------------------------------------------------------------------- #

def _outline_sketch(des, key, create=False):
    name = OUTLINE[key][0]
    root = des.rootComponent
    sk = root.sketches.itemByName(name)
    if sk is None and create:
        sk = root.sketches.add(root.xYConstructionPlane)
        sk.name = name
    return sk


def _outline_loop_mm(sk, n=80):
    """The closed outline spline as world mm points (sketch edits included)."""
    if sk is None or sk.sketchCurves.sketchFittedSplines.count == 0:
        return None
    spl = sk.sketchCurves.sketchFittedSplines.item(0)
    ev = spl.worldGeometry.evaluator
    ok, a, b = ev.getParameterExtents()
    pts = []
    for k in range(n):
        ok, p = ev.getPointAtParameter(a + (b - a) * k / n)
        pts.append((p.x * CM, p.y * CM, p.z * CM))
    return pts


def _entries(des, key):
    """Entry points and mean outward normal of the included lines, in the bone's frame:
    the guide sits on the pre-op bone, so distal lines go back to the initial position."""
    T = stored_T(des) if key == 'guide' else None
    E = _edit()
    pts, nsum = [], [0.0, 0.0, 0.0]
    for r in _rows(des):
        if not r['include']:
            continue
        p0, p1 = E.line_ends(r['line'])
        if T and r['fragment'] == 'distal':
            p0, p1 = _apply_T_mm(T, p0), _apply_T_mm(T, p1)
        pts.append(list(p0))
        d = [p0[i] - p1[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in d)) or 1.0
        if r['role'] == 'screw':
            for i in range(3):
                nsum[i] += d[i] / n
    n = math.sqrt(sum(c * c for c in nsum)) or 1.0
    return pts, [c / n for c in nsum]


def propose_outline(app, key, margin_mm):
    des = _design(app)
    st = state()
    name, bone_key, eng = OUTLINE[key]
    bone = st.case.get(bone_key)
    if bone is None:
        raise ValueError('Falta el hueso %s (pestana Caso).' % bone_key)
    pts, normal = _entries(des, key)
    if len(pts) < 3:
        raise ValueError('Hacen falta al menos 3 trayectorias incluidas.')
    srv = _edit().load(eng, bone)
    loop = srv.ask({'op': 'outline', 'name': eng, 'points': pts, 'normal': normal,
                    'margin': margin_mm})['loop']
    sk = _outline_sketch(des, key, create=True)
    for k in range(sk.sketchCurves.count - 1, -1, -1):
        sk.sketchCurves.item(k).deleteMe()
    sk.isComputeDeferred = True
    coll = adsk.core.ObjectCollection.create()
    for q in loop:
        coll.add(sk.modelToSketchSpace(adsk.core.Point3D.create(q[0] * MM, q[1] * MM, q[2] * MM)))
    spl = sk.sketchCurves.sketchFittedSplines.add(coll)
    spl.isClosed = True
    sk.isComputeDeferred = False
    _set_attr(sk, 'normal', json.dumps(normal))
    _set_attr(sk, 'role', key)
    return len(loop)


def update_preview(app, key):
    """Mesh preview of the plate under the current outline sketch (engine 'plate')."""
    st = state()
    inp = st.cmd.commandInputs
    p = key[0]
    if not inp.itemById(p + '_prev').value:
        st.preview.pop(key, None)
        return None
    des = _design(app)
    sk = _outline_sketch(des, key)
    loop = _outline_loop_mm(sk)
    if not loop:
        st.preview.pop(key, None)
        return None
    _name, bone_key, eng = OUTLINE[key]
    a = sk.attributes.itemByName(GROUP, 'normal')
    normal = json.loads(a.value) if a else _entries(des, key)[1]
    srv = _edit().load(eng, st.case[bone_key])
    res = srv.ask({'op': 'plate', 'name': eng, 'loop': loop, 'normal': normal,
                   'c': inp.itemById(p + '_c').value * CM, 't': inp.itemById(p + '_t').value * CM})
    st.preview[key] = res
    return len(res['tris'])


def _draw_preview(g):
    st = state()
    for key, res in (getattr(st, 'preview', None) or {}).items():
        if not res or not res.get('tris'):
            continue
        c = []
        for v in res['verts']:
            c.extend((v[0] * MM, v[1] * MM, v[2] * MM))
        idx = []
        for t in res['tris']:
            idx.extend(t)
        m = g.addMesh(adsk.fusion.CustomGraphicsCoordinates.create(c), idx, [], [])
        rgb = (240, 170, 60) if key == 'guide' else (120, 170, 230)
        m.color = adsk.fusion.CustomGraphicsSolidColorEffect.create(
            adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 255))


def _redraw(app):
    E = _edit()
    E.draw(app, E.state().session, _draw_preview)


# --------------------------------------------------------------------------- #
# actions
# --------------------------------------------------------------------------- #

def do_propose(app, side):
    """T + frame + proposal: the lines go into the editable sketch, tagged; then drills."""
    des = _design(app)
    st = state()
    c = st.case
    missing = [name for _i, k, name, _t, req in CASE_INPUTS if req and c.get(k) is None]
    if missing:
        raise ValueError('Faltan: %s.' % ', '.join(missing))
    res = compute_T(c['distal_final'], c['distal_initial'])
    store_case(des, c['proximal'], c['distal_initial'], c['distal_final'], res,
               c['bone_preop'], c['bone_postop'])
    _set_attr(des, 'ulna', c['ulna'].entityToken if c.get('ulna') else '')
    _set_attr(des, 'side', side)
    E = _edit()
    for k, eng in ENGINE_NAME.items():
        if c.get(k) is not None:
            srv = E.load(eng, c[k])
    srv = E.engine()
    fr = srv.ask({'op': 'case', 'prox': 'prox', 'dist_final': 'dist_final', 'pre': 'pre', 'post': 'post',
                  'ulna': 'ulna' if c.get('ulna') else None, 'side': side})
    lines = srv.ask({'op': 'propose', 'template': None})['lines']
    have = trajectories(des)
    root = des.rootComponent
    sk = root.sketches.itemByName(SCREW_SKETCH)
    if sk is None:
        sk = root.sketches.add(root.xYConstructionPlane)
        sk.name = SCREW_SKETCH
    made, moved = [], []
    for ln in lines:
        p0, p1 = tuple(ln['p0']), tuple(ln['p1'])
        if ln['id'] in have:
            row = {'line': have[ln['id']][0], 'p0': p0, 'p1': p1}
            E.write_back(row)
            sl = row['line']
            moved.append(ln['id'])
        else:
            sl = sk.sketchCurves.sketchLines.addByTwoPoints(
                sk.modelToSketchSpace(adsk.core.Point3D.create(p0[0] * MM, p0[1] * MM, p0[2] * MM)),
                sk.modelToSketchSpace(adsk.core.Point3D.create(p1[0] * MM, p1[1] * MM, p1[2] * MM)))
            sl.attributes.add(GROUP, 'traj_id', ln['id'])
            made.append(ln['id'])
        _set_attr(sl, 'fragment', ln['fragment'])
        _set_attr(sl, 'role', ln['role'])
        if not sl.attributes.itemByName(GROUP, 'kind'):
            _set_attr(sl, 'kind', ln['kind'])
    rep = sync(des)
    msg = ('Movimiento %s (RMS %.3g mm). %d lineas nuevas, %d reajustadas; brocas: %d creadas, %d '
           'reconstruidas.' % (res['method'], res['rms_mm'], len(made), len(moved),
                               len(rep['created']), len(rep['rebuilt'])))
    if fr.get('radial_check_deg') is not None and fr['radial_check_deg'] > 25:
        msg += ' AVISO: el eje radial del cubito y el de la estiloides difieren %.0f grados.' % fr['radial_check_deg']
    for w in check_bones(c['distal_initial'], c['distal_final'], c['bone_preop'], c['bone_postop']):
        msg += ' AVISO: ' + w
    return msg, {'T': res, 'frame': fr, 'lines': lines, 'sync': rep}


def do_apply(app, only=None):
    des = _design(app)
    st = state()
    rows = [r for r in _rows(des) if r['include']]
    B = _build_mod()
    screws = [{'line': r['line'], 'id': r['id'], 'kind': r['kind'], 'len_mm': None} for r in rows
              if r['role'] == 'screw']
    inp = st.cmd.commandInputs if getattr(st, 'cmd', None) else None
    plate = {'clearance': 0.2, 'thickness': inp.itemById('i_t').value * CM if inp else 2.2}
    if only:
        screws = [s for s in screws if s['id'] in only]
    res = B.build_screws(app, des, screws, [st.case['bone_postop']], plate)
    rep = sync(des)
    counts = {}
    for r in res:
        counts[r['status']] = counts.get(r['status'], 0) + 1
    errs = ['%s: %s' % (r['id'], r.get('error')) for r in res if r['status'] == 'error']
    msg = 'Tornillos: %s. Brocas: %d creadas, %d reconstruidas, %d al dia.' % (
        ', '.join('%d %s' % (n, k) for k, n in sorted(counts.items())) or 'ninguno',
        len(rep['created']), len(rep['rebuilt']), len(rep['kept']))
    if errs:
        msg += ' ERRORES: ' + '; '.join(errs)
    return msg, {'screws': res, 'sync': rep}


def do_build(app, key):
    des = _design(app)
    st = state()
    inp = st.cmd.commandInputs if getattr(st, 'cmd', None) else None
    sk = _outline_sketch(des, key)
    if sk is None or sk.sketchCurves.sketchFittedSplines.count == 0:
        raise ValueError('Primero Proponer contorno.')
    curves = [sk.sketchCurves.sketchFittedSplines.item(0)]
    p = key[0]
    params = None
    if inp is not None:
        params = {'clearance': inp.itemById(p + '_c').value * CM, 'thickness': inp.itemById(p + '_t').value * CM}
    B = _build_mod()
    bone = st.case[OUTLINE[key][1]]
    if key == 'guide':
        body = B.update_guide(app, des, bone, curves, params)
    else:
        body = B.update_implant(app, des, bone, curves, params)
    st.preview.pop(key, None)
    name = getattr(body, 'name', None) or str(body)
    return '%s construido: %s.' % ('Guia' if key == 'guide' else 'Implante', name), body


ACTIONS = {'btn_propose': 'propose', 'btn_apply': 'apply', 'g_outline': 'outline:guide',
           'i_outline': 'outline:implant', 'g_build': 'build:guide', 'i_build': 'build:implant',
           'i_round': 'round:implant'}


def active_tab(inputs):
    for tid in TABS:
        t = inputs.itemById(tid)
        if t and t.isActive:
            return tid
    return 'tab_case'


def on_input_changed(app, cmd, iid):
    st = state()
    inp = cmd.commandInputs
    try:
        _sync_visibility(app, active_tab(inp))
        case_ids = {i: k for i, k, _n, _t, _r in CASE_INPUTS}
        if iid in case_ids:
            ents = _sel(inp, iid)
            if ents:
                st.case[case_ids[iid]] = ents[0]
                inp.itemById(iid).clearSelection()       # no blue highlight over the bones
                _refresh_case_info(inp)
            return
        if iid in ACTIONS:
            st.pending = ACTIONS[iid]
            cmd.doExecute(False)
            return
        if iid in st.kind_inputs:
            tid, labels = st.kind_inputs[iid]
            dd = adsk.core.DropDownCommandInput.cast(inp.itemById(iid))
            label = dd.selectedItem.name
            key = [k for k, v in labels.items() if v == label][0]
            ln = trajectories(_design(app))[tid][0]
            _set_attr(ln, 'include', '0' if key == 'off' else '1')
            if key != 'off':
                _set_attr(ln, 'kind', key)
            s = _edit().state().session
            if s:
                for r in s['rows']:
                    if r['id'] == tid:
                        r['include'] = key != 'off'
                        if key != 'off':
                            r['kind'] = key
            _redraw(app)
            return
        for key in ('guide', 'implant'):
            p = key[0]
            if iid in (p + '_c', p + '_t', p + '_prev'):
                n = update_preview(app, key)
                _redraw(app)
                if n:
                    _note(inp, 'Vista previa: %d triangulos.' % n)
                return
    except Exception as ex:
        log(traceback.format_exc())
        _note(inp, 'Error: %s' % ex)


def on_validate(cmd):
    return is_parametric(adsk.core.Application.get())


def run_action(app, action):
    st = state()
    inp = st.cmd.commandInputs
    if action == 'propose':
        side = 'L' if inp.itemById('side').selectedItem.index == 1 else 'R'
        msg, res = do_propose(app, side)
        _refresh_table(app, inp)
        _start_session(app)
        return msg, res
    if action == 'apply':
        return do_apply(app)
    kind, key = action.split(':')
    if kind == 'outline':
        n = propose_outline(app, key, inp.itemById(key[0] + '_margin').value * CM)
        t = update_preview(app, key)
        _redraw(app)
        return 'Contorno de %d puntos en "%s"%s.' % (n, OUTLINE[key][0],
                                                      ', vista previa %d triangulos' % t if t else ''), None
    if kind == 'round':
        return do_round(app, inp.itemById('i_round_ids').value)
    return do_build(app, key)


def do_round(app, ids):
    labels = [x.strip().upper() for x in ids.replace(';', ',').split(',') if x.strip()]
    if not labels:
        raise ValueError('Indica los tornillos a redondear, p. ej. H1, H2.')
    rep = {}
    log = _build_mod().round_implant(app, _design(app), labels, rep)
    done = ['%s (%s)' % (r['screw'], ', '.join('%s %s' % (k, r[k]) for k in ('top', 'foot', 'rim') if k in r))
            for r in log]
    return 'Redondeados en %.0f s: %s.' % (rep['rounds_s'], '; '.join(done) or 'ninguno'), log


def on_execute(app, ui, cmd):
    st = state()
    action, st.pending = st.pending, None
    if not action:
        return                                   # OK = Cerrar
    try:
        msg, _res = run_action(app, action)
    except ValueError as ex:
        msg = str(ex)
    except Exception:
        log(traceback.format_exc())
        msg = 'Error: ' + short_error(traceback.format_exc())
    _note(cmd.commandInputs, msg)
    _redraw(app)


def on_destroy(app, cmd):
    _restore_visibility()
    try:
        E = _edit()
        E.state().session = None
        E.clear_graphics(app)
    except Exception:
        log(traceback.format_exc())
    st = state()
    st.cmd = None
    cid, st.pending = st.pending, None
    if cid and cid not in ACTIONS.values():
        cd = app.userInterface.commandDefinitions.itemById(cid)
        if cd:
            cd.execute()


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
    try:
        _edit().shutdown()
    except Exception:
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


def _dev_case_state(app, job):
    """st.case from body names (job['bodies'] = {stored key: name}) or the stored case."""
    st = state()
    st.case = _case(_design(app))
    for k, name in (job.get('bodies') or {}).items():
        st.case[k] = _find_body(app, name) if name else None
    return st.case


def dev_propose(app, job):
    _dev_case_state(app, job)
    msg, res = do_propose(app, job.get('side', 'R'))
    return {'msg': msg, 'frame': res['frame'], 'lines': res['lines']}


def dev_outline(app, job):
    _dev_case_state(app, job)
    key = job.get('key', 'guide')
    n = propose_outline(app, key, job.get('margin', 3.6))
    sk = _outline_sketch(_design(app), key)
    loop = _outline_loop_mm(sk)
    _name, bone_key, eng = OUTLINE[key]
    t0 = time.time()
    res = _edit().load(eng, state().case[bone_key]).ask(
        {'op': 'plate', 'name': eng, 'loop': loop, 'normal': json.loads(sk.attributes.itemByName(GROUP, 'normal').value),
         'c': job.get('c', 0.2), 't': job.get('t', 3.5)})
    return {'n_loop': n, 'n_tris': len(res['tris']), 'plate_s': round(time.time() - t0, 3)}


def dev_apply(app, job):
    _dev_case_state(app, job)
    msg, res = do_apply(app, job.get('only'))
    return {'msg': msg, 'screws': res['screws']}


def dev_build(app, job):
    _dev_case_state(app, job)
    msg, body = do_build(app, job.get('key', 'guide'))
    return {'msg': msg}


def dev_round(app, job):
    msg, log = do_round(app, ','.join(job.get('labels', ['H1'])))
    return {'msg': msg, 'log': log}


def dev_move(app, job):
    """Move a tagged line's ends (world mm) the way a drag does on mouse-up."""
    row = {'line': trajectories(_design(app))[job['id']][0], 'p0': tuple(job['p0']), 'p1': tuple(job['p1'])}
    _edit().write_back(row)
    return {'p0': row['p0'], 'p1': row['p1']}


DEV_COMMANDS = {'status': dev_status, 'case': dev_case, 'sync': dev_sync, 'propose': dev_propose,
                'outline': dev_outline, 'apply': dev_apply, 'build': dev_build, 'move': dev_move,
                'round': dev_round}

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

