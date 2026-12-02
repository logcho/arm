# Simulation (MuJoCo)

The RustWorks parts in `../cad`, running as a physics model so you can test
kinematics, trajectories and servo torque before (and alongside) the real build.

```bash
pip install -r requirements.txt                       # adds mujoco
.venv/bin/python -m mujoco.viewer --mjcf="$PWD/sim/arm.xml"  # interactive viewer; joint sliders under "Control"
.venv/bin/python sim/demo.py                          # runs a routine, writes demo.png + snapshot.png
```

Run these from the repo root. Give the viewer an **absolute** path (that's what
`$PWD` is for): on macOS its window library changes the working directory on
startup, so a relative `sim/arm.xml` fails with "error opening file".

Or open `simulation.ipynb` at the repo root.

### Seeing the servos

The servos sit inside the printed cradles, so they're mostly hidden. The viewer
can show or hide groups of parts (Rendering panel, or number keys):

| Key | Group | Parts |
|---|---|---|
| `1` | printed parts | bracket, links, retainers |
| `2` | servos | both STS3215 bodies and their (silver) horns |

Press `1` to hide the printed parts and see the servos inside.

## Files

| File | What it is |
|---|---|
| `arm.xml` | The MuJoCo model (MJCF): bodies, the two hinge joints, servo actuators, sensors |
| `meshes/*.stl` | Exported from the RustWorks parts. Re-export after changing the CAD (see below) |
| `arm_sim.py` | Python wrapper: `ArmSim` (`set_targets`, `step`, `angles`, `torques`), plus `fk`, `ik`, `move`, `line` |
| `demo.py` | Example routine and plots |

## Conventions

- Degrees and millimetres in Python, matching the CAD and the notebook.
- `q1` is the shoulder angle from horizontal, and `q2` is the elbow angle relative to link 1. Counter-clockwise is positive. At (0, 0) the arm points straight out.
- The model keeps the CAD's Y-up frame inside a `cad_frame` body, so positions in `arm.xml` read straight off the CAD.
- Joint limits come from the CAD sweeps: shoulder −20° to 210°, elbow ±180°. Parts don't collide with each other in the sim, so the limits do that job.

## What's modeled, and what's a guess

| Thing | Value | Confidence |
|---|---|---|
| Geometry, joint axes, link lengths | From CAD | Good (but the servo outline is a guess) |
| Part masses | Printed parts ≈ PETG at ~70 % fill; STS3215 ≈ 55 g; payload 100 g | Rough. Weigh real parts and update `mass=` |
| Servo | Position control, `kp` = 50 N·m/rad, torque capped at 1.8 N·m, speed capped at 260 °/s | Rough. A real STS3215 runs its own internal controller |
| Gearbox | `armature` 0.003 kg·m², `damping` 0.1, `frictionloss` 0.02 | Guess |

Not modeled: gear backlash, printed parts flexing, bearing friction, cable drag,
or how voltage sag reduces servo torque.

## Updating after a CAD change

1. Re-export the STL for any part you changed from RustWorks (`export`, format `stl`) into `meshes/`.
2. If a part's mass changed, update its `mass=` in `arm.xml`.
3. If a joint moved, update the matching `body pos=` in `arm.xml`.

## Moving to real hardware

`ArmSim` exposes a hardware-like interface (`set_targets`, `step`, `angles`,
`torques`). A real-arm class with the same methods, talking to the servos
through the bus adapter, lets the same trajectory code drive either one.
