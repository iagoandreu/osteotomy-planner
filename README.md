# Osteotomy Planner

Fusion 360 add-in: the corrective-osteotomy workflow in one dialog. Screws are planned
with the fragment in its **final** position, and the guide drills it in its **initial**
position. The two are linked by the rigid move T (final -> initial), so every drill is
its screw moved by T. The correspondence is exact by construction and is re-applied
whenever a screw line is edited.

The design must be **parametric** (Capture Design History on). The links live in the
timeline, and the dialog refuses to run on a direct design.

## How to use

**PSI > Implant > Osteotomy Planner** (also **Solid > Create**). **OK** runs the action
of the tab that is open. The box at the bottom shows the case state: the stored move,
the trajectories, and which drills are out of sync.

1. **Case**
   - Pick the **Proximal** fragment (fixed, optional), the **Distal initial** body
     (where the fragment is now) and the **Distal final** body (its planned position).
   - Pick the two bones the devices are fitted to. Both are required:
     - **Whole bone (pre-op)**: the bone before the osteotomy, in one piece. The guide
       sits on it.
     - **Reconstruction (post-op)**: the bone after the osteotomy with the gap closed
       by a loft or a round between the fragments. The implant sits on it.
   - It warns when the distal initial fragment is not inside the whole bone's box, or
     the distal final one not inside the reconstruction's (2 mm tolerance). That catches
     a swapped or wrong body.
   - OK computes T and stores it in the design with its RMS and method:
     - copies of the same body (same node count) give an exact fit;
     - other bodies are registered by principal axes + ICP.
   - Copies of one B-Rep solid are fitted on their vertices first (exact, about 1e-13 mm).
   - Above 0.05 mm RMS it warns that the bodies may not be the same fragment.
2. **Screws**
   - Draw the trajectories as lines in the ONE root sketch **Screw trajectories (editable)**
     (Bone Screw makes it; older designs keep **Screw trajectories**), in the final
     position. This is the only place a trajectory is edited. Lines made by Bone Screw's parametric mode are found automatically and
     keep their names.
   - Select lines, choose **Fragment** (distal / proximal) and **Role** (screw / kwire),
     and press OK to tag them. Tags are attributes (`traj_id`, `fragment`, `role`), so
     identity never depends on line order.
   - **Remove tags instead** untags the selection. **Then open Bone Screw** opens it
     after OK.
3. **Drills**
   - OK runs **Sync**. Each tagged line gets a drill in component **Drills**: a pipe
     along the trajectory line ITSELF (screw drill 2.4 mm, K-wire 2.0 mm by default),
     then, for a distal line, a Move feature by T into the initial position. Proximal
     drills stay where the line is.
   - There is no copy of the line, so editing a trajectory moves its screw, its drill
     and the guide tube and hole built on it (Guide Base 0.4+) at the next compute -
     no re-sync. Sync again only for new lines, a changed fragment, a new T (that
     drill is rebuilt) or a new diameter.
   - Drill bodies carry `drill_of` = the trajectory id. Drills whose line is gone are
     reported as orphans and are not deleted.
   - Designs synced before 0.2 have twin lines in **Drill trajectories**; they do not
     follow edits. Sync reports them; delete them and their pipes once the new drills
     are in.
   - Check: the largest distance between a drill's axis and its transformed line must
     stay below 1e-3 mm. The message reports it as OK or FAIL.
4. **Build**
   - Opens Guide Base or Bone Curve with the bone already picked: the whole bone for the
     guide, the reconstruction for the implant.
   - The pick is passed as a one-shot design attribute (`OsteotomyPlanner/next_bone`),
     which Bone Guide reads when its dialog opens.
   - Guide Base takes the drill cylinders as its drills, and builds round tubes and holes
     on their trajectory lines.
5. **Output**: opens Polygon Trim or Batch STL Export.

## Files

| File | What it is |
|---|---|
| `OsteotomyPlanner.py` | Shell: registers the command and hot-reloads the core on each event. |
| `osp_core.py` | Dialog, case storage, tagging, sync (parametric drills on the lines). |
| `osp_link.py` | Rigid-link maths (stdlib only): Horn fit, ICP, inverse, twin ends, source hash. |
| `tests/test_link.py` | Verification with a known T: `py -3.10 tests/test_link.py`. |
| `psi_tab.py` | Shared PSI toolbar tab (same file in every add-in of the suite). |

## Install

`powershell -ExecutionPolicy Bypass -File install.ps1`, then start it from
**Utilities > Add-Ins** (or restart Fusion; `runOnStartup` is on).

## Validation

The output is clinical geometry, so every case keeps its evidence: the T RMS and method
stored in the design, and the drill-axis error reported by each sync. `tests/test_link.py`
checks the maths against a known T. In a real distal-radius case (9 screws, 5 distal,
4 proximal) the B-Rep vertex fit gave RMS 1.5e-13 mm and every twin matched its
transformed source to 0.0 mm. In 0.2 a test design (one distal, one proximal line on
a block) gave drill, guide tube and guide hole axes 0.0000 deg / 0.0000 mm off the
transformed line both after Sync and after editing both lines and recomputing, with
the tube's 0.4 mm gap to the bone kept. The exact fit gives |dT| < 1e-9, and ICP stays
within 0.5 mm on a resampled copy.
