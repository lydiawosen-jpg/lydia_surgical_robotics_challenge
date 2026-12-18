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
| `mesh_to_curve_tools/` | Turns any wire mesh into a centerline curve and collision capsules. |
| `json_method_example/` | The older Blender/JSON way of describing the wire, kept for reference. |

## Running the task

1. Start the dVRK.
2. Start the scene: `./run_env_ring_wire_LND_420006.sh` (repo root).
3. Start the usual teleoperation script.
4. Start the task script:

```bash
python3 ring_wire_task.py
```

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

1. **Wire shape.** At startup the wire mesh (`ADF/Phantoms/ring_wire_env/high_res/wire_visual.OBJ`)
   is turned into a smooth B-spline centerline, parameterised by `t` from 0 to 1.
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

## Using a different wire

1. Model the new wire as a tube mesh and export it to
   `ADF/Phantoms/ring_wire_env/high_res/wire_visual.OBJ`.
2. Regenerate the wire's collision capsules in the ADF:
   `python3 mesh_to_curve_tools/mesh_to_capsule_collision.py`
3. Check the centerline: `python3 mesh_to_curve_tools/find_mesh_centerline.py --visualize`
   (3D view of the mesh and fitted curve), or query a point with `mesh_to_curve_tools/query_curve.py x y z`.

The task script and the mover read the same mesh, so nothing else needs to change.

## Notes from testing (Lydia)

- On the wire, t = 1 is the left end and t = 0 is the right end. Both ends are
  embedded in the base, so the ring's starting position is actually at t ≈ 0.986.
- With the ring mover, the ring stays well aligned on the straight sections but
  drifts through the peaks and troughs. That's why `--perturb` puts one sideways
  push on the first straight section (before the first peak) and one tilt on the
  third straight section (after the first trough, before the second peak).
