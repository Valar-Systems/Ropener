# Fusion build history

One-time scripts that changed the Fusion model **Ropener 1.4.0**, recovered verbatim
from the Claude Code session of 2026-11-30 to 2026-12-02 (dates are UTC). Each file
has a short header saying what it built. Only the final successful version of each
change is kept: failed runs (rolled back by Fusion), runs that reverted themselves,
read-only checks and Build Guide staging/restore scripts are left out.

These are a record, not tools. Re-running one on a model that already has the change
may duplicate it or fail; most of them abort if their component already exists.

| File | What it changed |
| --- | --- |
| `2026-11-30_arm_left_groove_fill.py` | arm-left: "Groove fill 0.0003" join that removes the sliver in the arm-connector slot wall. |
| `2026-11-30_arm_nut_slots.py` | arm-left and arm-right: clamp-nut slot moved to exactly 11.2-13.2 mm with thin fill/cut extrudes (its ring-trim part reverted itself). |
| `2026-11-30_arm_right_ring_trim.py` | arm-right: "Ring trim" cut removing the 0.002 mm ring around the clamp-screw hole. |
| `2026-11-30_xhp4_plug_move.py` | Moves the `XHP-4:1` plug into the PCB's XH header (position captured in the timeline). |
| `2026-11-30_motor_wires.py` | New `motor-wires` component: four 1 mm wires from the motor to the XH plug (also nudges the plug -0.0101 mm). |
| `2026-12-01_rope_drop.py` | New `rope-drop` component: the rope from the elbow down around the drive gear and back. |
| `2026-12-01_foam_squares.py` | New `foam-squares` component (five 1" squares on the wall plate); also created the first `ring-zip-ties`, since replaced by `../zip_ties.py`. |
| `2026-12-01_grommet_curtain_1.py` | New `grommet-curtain` component (pleated panel, 4 grommets, glide tape) and the first `back-tab` component. |
| `2026-12-01_grommet_curtain_2_glide_tape_colour.py` | Tints the `Glide tape` appearance light blue. |
| `2026-12-02_back_tab.py` | Rebuilds the `back-tab` tab on the front of the left carriage, under the clamp's toothed jaw. |

## Not here

- **Zip ties** (`zip-ties`, and the ring ties in `ring-zip-ties`): rebuilt by
  [`../zip_ties.py`](../zip_ties.py), so the original one-time builds are left out.
- **Pivot holes on both arms** (centred at 5.9 mm): the API can't move faces, so the
  scripted attempts failed and were undone; the fix was made by hand in the Fusion UI.
- **Extrude30 on arm-left** (broken reference): two replacement attempts were
  reverted, and the feature was left as it is.
- **Appearance, visibility and camera changes** made for the Build Guide renders:
  see [`../../build-guide/`](../../build-guide).
