# Ring-and-wire haptic feedback

Translational and rotational haptic feedback on the dVRK MTMs for the ring-and-wire
task, plus task event markers sent to COBI Studio for fNIRS recording.

While the user guides the ring along the wire:

- a **translational force** pulls the ring's centre back toward the wire, and
- a **rotational torque** turns the ring's axis to follow the wire's direction.

Feedback is only sent while the **coag pedal** is pressed, and only to the hand
whose PSM is **holding the ring** (MTML ↔ PSM1, MTMR ↔ PSM2).

## Files

| File | What it is |
|---|---|
| `ring_wire_task.py` | **Main script.** Haptic feedback + event tracking + COBI markers. |
| `wire_haptics_core.py` | Shared math: wire centerline, closest point, force and torque. No ROS. |
| `haptics_gains.yaml` | Gains, deadbands and force/torque limits. |
| `task_events.py` | Detects task events (start, checkpoints, touches, drops, end). No ROS. |
| `cobi.py` | COBI Studio connection. Run it alone to test the link. |
| `move_ring_along_wire.py` | Test tool: moves the ring along the wire by itself. |
| `record.sh` | Records ring and wire poses to a ros2 bag. |
| `mesh_to_curve_tools/` | Turns any wire mesh into a centerline curve and collision capsules. See *The two wires*. |
| `json_method_example/` | The older Blender/JSON way of describing the wire, kept for reference. |

## Running the task

1. Start the dVRK.
2. Start the scene (repo root), with one of the two wires:
   - original wire: `./run_env_ring_wire_LND_420006.sh`
   - smoother wire: `./run_env_ring_wire_smooth_LND_420006.sh`
3. Start the usual teleoperation script.
4. Start the task script, telling it which wire is loaded:

```bash
python3 ring_wire_task.py                 # original wire
python3 ring_wire_task.py --wire smooth   # smoother wire
```

The `--wire` setting must match the scene you started. The script builds the
wire's centerline from that wire's mesh, so with the wrong setting the feedback
pulls the ring toward the other wire's shape.

If the task is restarted in AMBF, stop and restart `ring_wire_task.py` too. Event
tracking begins when the ring passes the start trigger while being held.

### Options

| Option | Effect |
|---|---|
| `--no-grasp-check` | Send feedback even when no PSM is holding the ring. Needed with `move_ring_along_wire.py`. |
| `--gui` | Window with sliders to tune the gains live. Copy values you like into `haptics_gains.yaml`. |
| `--debug` | Publishes `/debug/radial_error`, `/debug/angular_error`, `/debug/force_magnitude`, `/debug/torque_x/y/z`, `/debug/ring_pos_x/y/z` for PlotJuggler. |
| `--sim` | Laptop testing without the dVRK: no coag pedal or MTM velocity needed, damping off. |
| `--mtm-perturb` | While the clutch is held, MTML motion is added to the ring pose the feedback sees, so you can push the ring off the wire and feel the response. (Clutch normally pauses feedback; with this option it doesn't.) |
| `--no-cobi` | Don't connect to COBI. Events are still printed. |
| `--no-events` | Feedback only: no event tracking, no COBI. |
| `--wire NAME` | Which wire is loaded in AMBF: `original` (default) or `smooth`. Also on `move_ring_along_wire.py`. |
| `--gains FILE` | Use a different gains file. |
| `--cobi-host IP`, `--cobi-port N` | COBI connection (defaults: `10.162.34.171`, `6400`). |

### Common combinations

```bash
# Real experiment (feedback + events + COBI)
python3 ring_wire_task.py

# Practice / demo without fNIRS
python3 ring_wire_task.py --no-cobi

# Tuning gains while teleoperating
python3 ring_wire_task.py --no-cobi --gui --debug

# Feeling the feedback with the ring moved by the test tool
python3 ring_wire_task.py --no-events --no-grasp-check --debug
python3 move_ring_along_wire.py --perturb          # in a second terminal

# Laptop, no dVRK
python3 ring_wire_task.py --sim --no-events --no-grasp-check --debug

# Any of the above with the smoother wire: add --wire smooth to both scripts
python3 ring_wire_task.py --no-events --no-grasp-check --debug --wire smooth
python3 move_ring_along_wire.py --perturb --wire smooth
```

Use `--mtm-perturb` on **either** `ring_wire_task.py` or `move_ring_along_wire.py`,
not both at once. In the task script it shifts the ring pose the feedback sees. In
the mover it actually moves the ring. Using both applies the push twice.

## Event markers sent to COBI

| Marker | Event |
|---|---|
| 0 | Task started: ring passes the start trigger while held |
| 1–5 | Ring passes checkpoint 1–5 (each once) |
| 6 | Ring touched the wire (every new touch while held) |
| 7 | Ring dropped (was held, now released) |
| 10 | Task ended: ring passes the end trigger |

At the end, total ring–wire contact time and trial duration are printed.
Markers 8 (ring came off) and 9 (PSM touched wire) were reserved in the original
script but switched off, and are not sent.

To test the COBI link on its own: `python3 cobi.py` (sends markers 1, 2, 3).

## How the feedback is computed

All of this lives in `wire_haptics_core.py` and runs at 200 Hz:

1. **Wire shape.** At startup the chosen wire's mesh (`high_res/wire_visual.OBJ` in its
   environment folder) is turned into a smooth B-spline centerline, parameterised by `t` from 0 to 1.
2. **Closest point.** The ring's centre is expressed in the wire's frame and the
   closest centerline point is found (coarse search, then refine).
3. **Translational force.** Spring `kp_pos` × (distance − `linear_deadband`) toward the
   wire, minus damping `kd_pos` on MTM velocity along that direction.
4. **Rotational torque.** Angle between the ring's Z axis and the wire tangent
   (folded to 0–90°, since the ring has no front or back). Spring `kp_rot` ×
   (angle − `angular_deadband`), minus damping `kd_rot` on MTM angular velocity.
5. **Output.** Rotated from the wire frame into the MTM console frame and clipped
   to `max_force` / `max_torque` per axis.

Safety checks: feedback is zero when coag is released, when the clutch is pressed,
when the ring is more than 15 mm from the wire, and when `move_ring_along_wire.py`
stops sending commands for 0.5 s.

The scene is scaled ×10 relative to real metres (`SCENE_SCALE`). Gains in
`haptics_gains.yaml` are in real units, and the code converts them.

## The two wires

| `--wire` | AMBF environment | launch.yaml | Run script |
|---|---|---|---|
| `original` | `ADF/Phantoms/ring_wire_env/` | #17 | `run_env_ring_wire_LND_420006.sh` |
| `smooth` | `ADF/Phantoms/ring_wire_env_smooth/` | #18 | `run_env_ring_wire_smooth_LND_420006.sh` |

Each environment has its own folder with its own `high_res/` and `low_res/` meshes,
so changing one never overwrites the other. Both use the same body names
(`wire_visual`, `ring_visual`, `start_trigger`, `checkpoint1`…), so the ROS topics
are the same and every script works with either one. **Load only one at a time**:
never load #17 and #18 together.

`ring_wire_env_smooth/` started as an exact copy of the original environment. Until
the smooth wire mesh is put in, it's the same scene.

### Making or changing the smooth wire

The centerline tool traces the wire ring by ring, so the wire mesh must be:

- **a tube made only of quads** (four-sided faces, with no triangles or n-gons)
- **open at both ends** (no end caps)
- **one continuous tube**, not joined to the base or anything else

In Blender:

1. Make a copy of `blender/working_ringwire_task.blend` (e.g.
   `working_ringwire_task_smooth.blend`) and open it. Delete the old wire, but keep
   the new wire's origin where the old one was, so the `wire_visual` location in the ADF
   still applies.
2. **Add → Curve → Bezier** (or Path) and shape the new wire.
3. In **Object Data properties → Geometry → Bevel**, choose **Round** and set
   **Depth** to the wire radius. Leave **Fill Caps** off.
4. **Direction:** the curve should *start* at the end-trigger end of the task.
   The mesh tool puts t = 0 at the curve's start, and the ring travels from high t
   to low t. Use **Segments → Switch Direction** if needed.
5. **Object → Convert → Mesh** and name the object `wire_visual`.
6. Export with **File → Export → Wavefront (.obj)**: **Selected Only** on,
   **Triangulate** off, same axis settings as the original wire. Save it as
   `ADF/Phantoms/ring_wire_env_smooth/high_res/wire_visual.OBJ`, and copy it to
   `low_res/wire_visual.OBJ`.
7. If you move the start trigger, checkpoints, end trigger, base or the ring's
   starting position to fit the new wire, save them into
   `ring_wire_env_smooth/`, **not** `ring_wire_env/`.

Then, from this folder:

```bash
# 1. Check the centerline (3D view of mesh + fitted curve; errors say what's wrong with the mesh)
python3 mesh_to_curve_tools/find_mesh_centerline.py ../../../ADF/Phantoms/ring_wire_env_smooth/high_res/wire_visual.OBJ --visualize

# 2. Write the new wire's collision capsules into the smooth environment's ADF
#    (add --radius R if the new wire is thicker or thinner)
python3 mesh_to_curve_tools/mesh_to_capsule_collision.py \
    ../../../ADF/Phantoms/ring_wire_env_smooth/high_res/wire_visual.OBJ \
    --adf ../../../ADF/Phantoms/ring_wire_env_smooth/default.yaml
```

Finally, test it with the ring mover, as under *Common combinations* (with `--wire smooth`).
The mover's perturbation windows (`trans_perturb_t`, `rot_perturb_t` in
`move_ring_along_wire.py`) were tuned for the original wire's straight sections.
Watch the t values it prints and adjust them for the new wire.

### Adding a third wire

Copy an environment folder, add a line to `launch.yaml` and a run script with the new
index, then add the wire's name and mesh path to `WIRES` at the top of
`wire_haptics_core.py`. After that, `--wire <name>` works in both scripts.

## Notes from testing (Lydia)

- On the wire, t = 1 is the left end and t = 0 is the right end. Both ends are
  embedded in the base, so the ring's starting position is actually at t ≈ 0.986.
- With the ring mover, the ring stays well aligned on the straight sections but
  drifts through the peaks and troughs. That's why `--perturb` puts one sideways
  push on the first straight section (before the first peak) and one tilt on the
  third straight section (after the first trough, before the second peak).
