# Older method: wire as Bézier curves exported from Blender (reference only)

Before the mesh method (`../wire_haptics_core.py`), the wire's centerline was drawn
by hand in Blender as a Bézier curve and exported to JSON. The task script then
found the closest point on that curve. It's kept here so you can see how the
problem was first approached. **The current scripts don't use these files.**

## Files

- `Control_points_coordinates_wire.py`: run inside Blender's Python console. It
  reads the curve object named `backup_curve` and writes each segment's four
  control points (P0–P3) to `my_bezier_curve.json`.
- `my_bezier_curve.json`: the exported curve, a list of cubic Bézier segments.
- `Calculating_ring_wire_error.py`: standalone demo. It loads the JSON, minimises
  the distance from a fixed ring position to each segment, and prints the closest
  point and distance.

## Why it was replaced

- The curve had to be redrawn by hand in Blender for every new wire, and could
  drift from the actual wire mesh.
- The mesh method builds the centerline directly from the wire `.OBJ`, so any
  wire shape works and the curve always matches the collision geometry.

The full original task script that used this method (`Ros_tracking_min_distance.py`)
is in the git history of the `convex-hull-ring` branch (commit `368d48a`).
