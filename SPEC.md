# Osteotomy Planner 0.3 - specification

The source of truth for the 0.3 rewrite. Each module below has one owner, a fixed
interface, and its own acceptance test. Read this file, then only the files your
module's section points to.

## User workflow (one dialog, four tabs)

1. **Caso**: pick the proximal fragment, the distal fragment (initial), the distal
   fragment (final), the whole bone pre-op, the whole bone post-op (loft), and
   optionally the ulna. Pick the side in a dropdown (Derecha / Izquierda).
   - After picking, the selections are cleared and the bodies are kept in state,
     so no blue highlight is left over the bones.
   - **Proponer** computes T and the anatomical frame, then creates the proposed
     lines in `Screw trajectories (editable)`, already tagged with fragment and role.
2. **Trayectorias**: the proposed lines are drawn over the bones, which are faded
   to about 80 % transparency.
   - Drag a line's entry point or its tip on the bone. Each drag writes the line
     back on mouse-up.
   - The table has one row per line: include checkbox, id, type dropdown
     (Bloqueo / Cortical deslizante / Cortical semiesfera / K-wire) and length.
   - **Aplicar** builds or updates the screws (Bone Screw) and the drills.
3. **Guía**: **Proponer contorno** writes a closed editable sketch spline on the
   pre-op bone, around the drill entries.
   - A live mesh preview of the base plate follows the clearance and thickness
     inputs.
   - **Construir guía** runs Bone Guide `guide_from`, with round tubes on the
     screw drills and pentagonal (AK) tubes on the K-wires.
   - **Actualizar** rebuilds the guide after the outline sketch changes.
4. **Implante**: the same flow on the post-op bone: outline proposal, preview,
   then build.
   - The Implant tools of the screws are cut, their Bosses are joined, then
     `round_bosses`.
   - **Actualizar** rebuilds the implant.

Trajectory edits, whether made by drag or by editing the sketch, propagate through
the parametric pipes and joints already in place. The base plates are not
associative, so they need **Actualizar**.

## Modules

| File | Owner | Runs in | Purpose |
|---|---|---|---|
| `OsteotomyPlanner.py` | orchestrator | Fusion | Shell. Adds the mouse, keyDown and executePreview handlers and forwards each one to core `on_mouse(app, cmd, kind, args)` / `on_preview(app, cmd, args)`. |
| `osp_core.py` | orchestrator | Fusion | Dialog, state, wiring. Keeps compute_T, store_case, tag_lines and sync from 0.2. |
| `osp_engine.py` | agent A | `py -3.10` (numpy) | Resident server: frame, proposal, ray, chord, outline, plate preview. |
| `osp_template.json` | agent A | data | Generic screw template in the anatomical frame. Relative numbers only. |
| `osp_edit.py` | orchestrator | Fusion | Custom-graphics overlay and drag. Adapted from BoneGuide Bone Curve. |
| `osp_build.py` | agent C | Fusion | Screws (BoneScrew API), guide and implant (BoneGuide API), update. |

Fusion's own Python has no numpy, so all numerics go to `osp_engine.py`, through
the same JSON-lines protocol as `BoneGuide/bg_engine.py --serve`: one request per
line on stdin, one answer per line on stdout, and `{"error": ..., "user_error": bool}`
on failure.

## Engine protocol (`osp_engine.py --serve`)

All lengths are in mm, in world coordinates. A mesh is passed as two raw
little-endian files, the same as `bg_core.write_mesh`: float64 xyz coords and
int32 triangle indices.

| Request | Answer |
|---|---|
| `{"op":"load","name":k,"coords":p,"tris":q}` | `{"ok":true,"n_tris":N}`, cached by name |
| `{"op":"case","prox":k,"dist_final":k,"pre":k,"post":k,"ulna":k\|null,"side":"R"\|"L"}` | `{"frame":{"r","v","z","tip","ost"},"dims":{...},"radial_check_deg":a\|null}` |
| `{"op":"propose","template":obj\|null}` | `{"lines":[{"id","fragment","role","kind","p0","p1","len"}]}` (default template if null) |
| `{"op":"ray","name":k,"o":xyz,"d":xyz}` | `{"hit":xyz\|null,"n":xyz\|null}` (first hit, < 1 ms on 2M triangles: use a cell grid or BVH) |
| `{"op":"chord","name":k,"p0":xyz,"d":xyz,"margin":mm}` | `{"len":mm}`, distance from p0 to the far cortex exit, minus the margin |
| `{"op":"outline","name":k,"points":[xyz],"normal":xyz,"margin":mm}` | `{"loop":[xyz]}`, closed, about 40 points ON the bone |
| `{"op":"plate","name":k,"loop":[xyz],"normal":xyz,"c":mm,"t":mm}` | `{"verts":[...],"tris":[...]}`, preview shell, < 0.3 s |
| `{"op":"quit"}` | process exits |

**Anatomical frame**
- `z` is the PCA major axis of `pre`, pointing toward the centroid of `dist_final`.
- `tip` is the most distal point of `post` along z.
- `r` is the radial direction, perpendicular to z:
  - with the ulna: the centroid of `post` minus the centroid of the ulna, both over
    the slice z in [tip-40, tip-10];
  - without it: the distal-most point minus the centroid of the slice
    [tip-25, tip-15], made perpendicular to z, which points to the radial styloid.
- `radial_check_deg` is the angle between the two `r` estimates, when the ulna is
  given.
- `v = s * cross(z, r)`, with s = +1 for R and -1 for L.
- `ost` is the centroid of the points of `prox` within 2 mm of its max z.

**Template.** Each line has `{id, fragment: distal|proximal, role: screw|kwire,
kind, origin: tip|ost, start: [r, v, z], dir: [r, v, z], len, len_rule:
bicortical|unicortical|fixed}`.
- Starts are scaled per axis by the ratio of the case's widths to the template's
  widths: distal widths for origin `tip`, shaft widths for origin `ost`. z is not
  scaled.
- For each line, cast a ray from the start point backwards to the entry on the
  fragment's mesh (distal: `dist_final`; proximal: `prox`). p0 is that entry.
- `bicortical` gives `len = chord - 1.0` rounded down to 2 mm (minimum 8). `fixed`
  keeps the template length.

**Outline**
- Project the points on the plane normal to `normal`.
- Build a 2D hull, dilate it by `margin` and smooth it.
- Resample it to about 40 points, then cast each one along -normal onto the bone,
  from a point outside.

**Plate preview**
- Take the bone triangles whose projection falls inside the loop and that face
  `+normal`.
- Offset their vertices along the vertex normals by `c` (bottom) and `c+t` (top).
- Stitch the rim.

## Build (agent C, `osp_build.py`)

Use the sibling add-ins' functions in place, by importing their modules from
`../BoneScrew` and `../BoneGuide`. Do not copy them.
- Screws: `bs_core.compute`, then `build(..., parametric=True)`, which jointed the
  screws to the line in the reference case. Kinds map as Bloqueo -> `locking`, Cortical
  deslizante -> `compression`, Cortical semiesfera -> `cortex`.
- Guide: `bg_core.guide_from(app, bone_pre, curves=[outline spline], tubes, holes, p)`.
  Tubes are `((o, a, r), 'cyl' | 'pent', name, near, link)`, the same as
  `picked_tubes`.
- Implant: the recipe in `../_dro_workflow/STATUS.md`. Guide Base on `post` with
  c 0.2 and t 2.2, then cut the Implant tools, join the Bosses, `round_bosses`.
- Update deletes the previous run's own features and bodies by their `run` tag,
  never by name, then builds again.
- Base plates try Bone Guide's exact underside (bone offset by c) first. Some
  outlines make it fail ("the lowered face thickened the wrong way"); the run is
  then deleted and rebuilt with `clearance_from = 'face'`, which gives a gap of c
  up to c + the fit deviation (about 0.3 mm). The fallback is recorded in the
  report.
- Compression bosses: Bone Screw's `trim_boss` grows the WHOLE bone with Offset
  Faces. On the 7.6k-face post-op loft that took about 100 s and failed, so
  `_Patched` swaps in `_local_trim_boss`, which crops the bone to a box 3 mm
  around the boss first (12 s).
- Implant tools are cut ONE PER COMBINE. A single Combine Cut with all 9 tools failed
  with ASM_INCONS_REL (one tool face coincident with the plate). Each tool is first
  tried as a temporary boolean on copies. If that is refused, the tool copy is nudged
  by 5 um along z, y or x and cut through a base feature. That cut is not associative
  and is reported as `cut: nudged`. Each cut takes about 2 s; the nudged one took 19 s.
- `round_bosses` is not part of the build. On the 9-boss post-op plate it ran for more
  than 20 min, and Fusion grew to 28 GB. Rounds are a separate, per-boss action.

## Rules

- No patient geometry in this repo. The template holds relative numbers only.
  Test meshes stay in the session scratchpad.
- The add-in code is stdlib only. numpy is allowed in `osp_engine.py` and in
  `tests/`.
- `print` uses ASCII only. No emojis.
- Never open, edit or save a clinical case design. Live tests run on an
  unsaved Untitled document carrying the design attribute
  `OsteotomyPlanner/test_doc`, with read-only copies of the case bodies; every job
  asserts that attribute.
