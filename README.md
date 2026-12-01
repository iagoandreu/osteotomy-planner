# Osteotomy Planner

Fusion 360 add-in: the corrective-osteotomy workflow in one dialog. Screws are planned
with the fragment in its **final** position, and the guide drills it in its **initial**
position. The two are linked by the rigid move T (final -> initial), so every drill is
its screw moved by T. The correspondence is exact by construction and is re-applied
whenever a screw line is edited.

The design must be **parametric** (Capture Design History on). The links live in the
timeline, and the dialog refuses to run on a direct design.

## How to use (0.3)

**PSI > Implant > Osteotomy Planner** opens one dialog with four tabs. Each button runs its
action straight away; OK closes the dialog. SPEC.md has the full design.

1. **Caso**
   - Pick the proximal fragment, the distal fragment (initial), the distal fragment (final),
     the whole bone pre-op, the reconstruction post-op (loft) and, optionally, the ulna.
   - Choose the side (Derecha / Izquierda).
   - Picks are kept in the dialog and the selection is cleared, so no blue highlight is
     left on the bones.
   - **Proponer** computes T and the anatomical frame and writes the proposed lines into
     `Screw trajectories (editable)`. Starting from a generic template, it places screws
     in the distal fragment and the shaft, puts the K-wires on the side away from the
     ulna, and mirrors everything by side.
2. **Trayectorias**
   - The bones fade to about 80 % and the lines are drawn over them.
   - Drag a line's entry along the bone (Shift moves the whole line) or swing its tip
     around the entry. The sketch line is written on mouse-up.
   - The table has one row per line. Its type dropdown is Bloqueo, Cortical deslizante,
     Cortical semiesfera, K-wire or off.
   - **Aplicar** builds or updates the screws (Bone Screw, jointed to their lines) and the
     drills (pipes on the lines, distal ones moved by T).
3. **Guia**
   - **Proponer contorno** writes an editable closed spline on the pre-op bone. A mesh
     preview follows Holgura and Espesor.
   - **Construir / Actualizar** runs Guide Base with round tubes on the screw drills and
     pentagonal tubes on the K-wires.
4. **Implante**
   - The same flow on the post-op bone. Then the screws' bosses are joined and their
     implant tools cut, one Combine per tool.
   - **Redondear bosses** rounds the screws you list (e.g. `H1, H2`). Each screw takes
     1-3 min, so do it once the plan is final.

Line edits, by drag or in the sketch, carry through to the screws, drills and guide
tubes. The guide and implant bases are not associative: press **Construir / Actualizar**
after you change an outline or a trajectory. Each rebuild deletes the previous run,
found by its `run` tag, never by its name.

Report notes:
- `fallback: clearance from the fitted face`: Bone Guide's exact bone-offset underside
  was refused, so the gap runs from c up to c + the fit deviation (about 0.3 mm).
- `cut: nudged`: an implant tool coincided with a plate face. It was cut by a copy moved
  5 um, which does not follow later line edits, so rebuild the implant after you move
  that screw.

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
