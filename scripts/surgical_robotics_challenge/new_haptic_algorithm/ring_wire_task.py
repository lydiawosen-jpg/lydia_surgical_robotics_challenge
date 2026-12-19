#!/usr/bin/env python3
"""
Ring-and-wire task: haptic feedback on the dVRK MTMs + event markers for fNIRS.

Every loop (200 Hz) this script:
  1. finds the closest point on the wire to the ring (wire shape comes from the
     wire mesh, see wire_haptics_core.WireCurve)
  2. computes a translational force pulling the ring back onto the wire, and a
     rotational torque turning the ring's axis to follow the wire
  3. sends that force/torque to the MTMs (only while the coag pedal is pressed,
     and by default only to the hand whose PSM is holding the ring)
  4. tracks task events (start, checkpoints, wire touches, drops, end) and sends
     each one to COBI Studio as a marker for the fNIRS recording

Run order: start the dVRK -> ./run_env_ring_wire_LND_420006.sh (or
./run_env_ring_wire_smooth_LND_420006.sh plus --wire smooth) -> teleoperation
script -> this script. If the task is restarted in AMBF, restart this script too
(the event tracking starts over when the ring passes the start trigger).

Options (combine as needed; see README.md for common combinations):
  --no-grasp-check  send feedback even when no PSM is holding the ring
                    (needed when move_ring_along_wire.py moves the ring)
  --gui             window with sliders to tune gains while running
  --debug           publish error/force/torque on /debug/* for PlotJuggler
  --sim             laptop testing without the dVRK: no coag pedal or MTM
                    velocities needed, damping off
  --mtm-perturb     while the clutch is held, MTML motion is added to the ring
                    pose, so you can push the ring off the wire and feel the response
  --no-cobi         don't connect to COBI (events are still printed)
  --no-events       feedback only: no event tracking and no COBI
  --wire NAME       which wire is loaded in AMBF: original (launch #17, default)
                    or smooth (launch #18). Must match the environment you started.
  --gains FILE      gains file to use (default: haptics_gains.yaml)
"""

import os
import sys
import threading
import time
from argparse import ArgumentParser

import numpy as np
import PyKDL
import rclpy
from rclpy.node import Node
from ambf_msgs.msg import RigidBodyState, RigidBodyCmd, ActuatorCmd, GhostObjectState, ContactSensorState
from geometry_msgs.msg import WrenchStamped, TwistStamped, PoseStamped
from std_msgs.msg import Bool, Float32
from sensor_msgs.msg import Joy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.append(HERE)
sys.path.append(os.path.join(HERE, '..', '..'))
from surgical_robotics_challenge.utils.utilities import pose_to_frame  # noqa: E402
import wire_haptics_core as core  # noqa: E402
from task_events import TaskEventTracker, EVENT_CODES, CHECKPOINTS  # noqa: E402
from cobi import CobiConnection, DEFAULT_HOST, DEFAULT_PORT  # noqa: E402

LOOP_RATE_HZ = 200
MOVER_TIMEOUT_S = 0.5            # zero feedback if move_ring_along_wire.py stops sending
RING_OFF_DISTANCE = 0.015 * core.SCENE_SCALE  # ring this far from the wire = came off (15 mm)
MTM_TRANSLATION_SCALE = 0.2 * core.SCENE_SCALE  # MTM-to-ring scaling for --mtm-perturb

PHANTOM = '/ambf/env/phantom'


def to_np(v):
    """PyKDL.Vector or geometry_msgs Vector3 -> numpy array."""
    if isinstance(v, PyKDL.Vector):
        return np.array([v.x(), v.y(), v.z()])
    return np.array([v.x, v.y, v.z])


def object_names(objects):
    """Sensed-object lists from AMBF can hold strings or String messages."""
    return [o.data if hasattr(o, 'data') else str(o) for o in objects]


class RingWireTask(Node):
    def __init__(self, options):
        super().__init__('ring_wire_task')
        self.opt = options
        self.gains = core.load_gains(options.gains)

        self.wire = core.WireCurve(core.wire_mesh_path(options.wire))
        self.get_logger().info(
            f"Loaded '{options.wire}' wire centerline ({len(self.wire.control_points)} control points)")

        # Latest values from ROS (filled in by the callbacks)
        self.T_wire_world = None
        self.T_camera_world = None
        self.ring_msg = None
        self.twist = {'L': None, 'R': None}
        self.ring_held = {'L': False, 'R': False}  # MTML drives PSM1, MTMR drives PSM2
        self.coag_pressed = False
        self.clutch_pressed = False
        self.mtm_pose = None
        self.mtm_pose_at_clutch = None
        self.last_ring_cmd_time = None
        self.mover_timeout_reported = False
        self.ring_off_reported = False

        # Event tracking and COBI
        self.events = None if options.no_events else TaskEventTracker()
        self.cobi = None
        if self.events is not None and not options.no_cobi:
            self.cobi = CobiConnection(options.cobi_host, options.cobi_port)

        self._make_subscribers()
        self._make_publishers()

        # Tell the MTMs to interpret wrench orientation in absolute (camera) terms
        for side in 'LR':
            self.orientation_abs_pub[side].publish(Bool(data=True))

        self.control_thread = threading.Thread(target=self.run_control_loop, daemon=True)
        self.control_thread.start()
        self.get_logger().info("Ring-and-wire task ready.")

    # ---------------------------------------------------------------- ROS setup

    def _make_subscribers(self):
        sub = self.create_subscription
        sub(RigidBodyState, f'{PHANTOM}/wire_visual/State',
            lambda m: setattr(self, 'T_wire_world', pose_to_frame(m.pose)), 1)
        sub(RigidBodyState, f'{PHANTOM}/ring_visual/State',
            lambda m: setattr(self, 'ring_msg', m), 1)
        sub(RigidBodyState, f'{PHANTOM}/CameraFrame/State',
            lambda m: setattr(self, 'T_camera_world', pose_to_frame(m.pose)), 1)
        # Heartbeat from move_ring_along_wire.py (only present during ring-mover tests)
        sub(RigidBodyCmd, f'{PHANTOM}/ring_visual/Command', self.ring_cmd_callback, 1)

        for side, mtm, psm in (('L', 'MTML', 'psm1'), ('R', 'MTMR', 'psm2')):
            sub(TwistStamped, f'/{mtm}/measured_cv',
                lambda m, s=side: self.twist.__setitem__(s, m), 1)
            sub(ActuatorCmd, f'/ambf/env/ghosts/{psm}/Actuator0/Command',
                lambda m, s=side: self.grasp_callback(s, m), 1)

        sub(Joy, '/console1/operator_present',
            lambda m: setattr(self, 'coag_pressed', bool(m.buttons[0])), 1)
        sub(Joy, '/console1/clutch', self.clutch_callback, 1)
        sub(PoseStamped, '/MTML/measured_cp', self.mtm_pose_callback, 1)

        if self.events is not None:
            for sensor in ['start_trigger', *CHECKPOINTS, 'end_trigger']:
                sub(GhostObjectState, f'{PHANTOM}/{sensor}/State',
                    lambda m, s=sensor: self.events.sensed.__setitem__(
                        s, object_names(m.sensed_objects)), 1)
            sub(ContactSensorState, f'{PHANTOM}/ring_contact_sensor/State',
                lambda m: setattr(self.events, 'ring_contacts',
                                  [e.object_name.data for e in m.contact_events]), 1)

    def _make_publishers(self):
        pub = self.create_publisher
        self.wrench_pub = {s: pub(WrenchStamped, f'/{m}/body/servo_cf', 1)
                           for s, m in (('L', 'MTML'), ('R', 'MTMR'))}
        self.orientation_abs_pub = {s: pub(Bool, f'/{m}/body/set_cf_orientation_absolute', 1)
                                    for s, m in (('L', 'MTML'), ('R', 'MTMR'))}
        self.debug_pub = {}
        if self.opt.debug:
            for name in ['radial_error', 'force_magnitude', 'angular_error',
                         'torque_x', 'torque_y', 'torque_z',
                         'ring_pos_x', 'ring_pos_y', 'ring_pos_z']:
                self.debug_pub[name] = pub(Float32, f'/debug/{name}', 1)

    # ---------------------------------------------------------------- callbacks

    def grasp_callback(self, side, msg):
        self.ring_held[side] = bool(msg.actuate) and 'ring_visual' in msg.body_name.data

    def clutch_callback(self, msg):
        pressed = bool(msg.buttons[0])
        if not pressed:
            self.mtm_pose_at_clutch = None
        elif not self.clutch_pressed:
            self.mtm_pose_at_clutch = self.mtm_pose
        self.clutch_pressed = pressed

    def mtm_pose_callback(self, msg):
        self.mtm_pose = pose_to_frame(msg.pose)
        if self.clutch_pressed and self.mtm_pose_at_clutch is None:
            self.mtm_pose_at_clutch = self.mtm_pose

    def ring_cmd_callback(self, _msg):
        self.last_ring_cmd_time = time.time()
        self.mover_timeout_reported = False

    def debug(self, name, value):
        if name in self.debug_pub:
            self.debug_pub[name].publish(Float32(data=float(value)))

    # ---------------------------------------------------------------- geometry

    def ring_frame_in_wire(self):
        """Ring pose in the wire frame (plus the MTM offset when --mtm-perturb is active)."""
        T_ring_world = pose_to_frame(self.ring_msg.pose)
        if (self.opt.mtm_perturb and self.clutch_pressed and
                self.mtm_pose_at_clutch is not None and self.mtm_pose is not None):
            mtm_to_camera = PyKDL.Rotation.RotX(-core.MTM_BASE_TILT_RAD)
            cam = self.T_camera_world.M
            translation = cam * (MTM_TRANSLATION_SCALE *
                                 (mtm_to_camera * (self.mtm_pose.p - self.mtm_pose_at_clutch.p)))
            rotation_mtm = self.mtm_pose.M * self.mtm_pose_at_clutch.M.Inverse()
            rotation = cam * (mtm_to_camera * rotation_mtm * mtm_to_camera.Inverse()) * cam.Inverse()
            T_ring_world = PyKDL.Frame(rotation * T_ring_world.M, T_ring_world.p + translation)
        return self.T_wire_world.Inverse() * T_ring_world

    # ---------------------------------------------------------------- output

    def zero_wrench(self):
        for side in 'LR':
            self.wrench_pub[side].publish(WrenchStamped())

    def feedback_allowed(self):
        """Pedal rules: coag must be pressed; clutch pauses feedback (unless it's used for --mtm-perturb)."""
        if self.opt.sim:
            return True
        if not self.coag_pressed:
            return False
        if self.clutch_pressed and not self.opt.mtm_perturb:
            return False
        return True

    def publish_wrench(self, forces, torques):
        """forces/torques: dict side -> numpy vector in the wire frame."""
        if not self.feedback_allowed():
            self.zero_wrench()
            return

        # wire frame -> camera frame -> MTM console frame
        R_wire_to_camera = self.T_camera_world.M.Inverse() * self.T_wire_world.M
        R_console = PyKDL.Rotation.RPY(core.MTM_BASE_TILT_RAD, 0, 0)

        def to_mtm(v):
            return to_np(R_console * (R_wire_to_camera * PyKDL.Vector(*v)))

        for side in 'LR':
            msg = WrenchStamped()
            if self.opt.no_grasp_check or self.ring_held[side]:
                f = core.clip_vector(to_mtm(forces[side]), self.gains['max_force'])
                t = core.clip_vector(to_mtm(torques[side]), self.gains['max_torque'])
                msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z = map(float, f)
                msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z = map(float, t)
            self.wrench_pub[side].publish(msg)

    # ---------------------------------------------------------------- events

    def update_events(self):
        self.events.ring_held = self.ring_held['L'] or self.ring_held['R']
        for event in self.events.update():
            code = EVENT_CODES[event]
            if event == 'wire_touched':
                print(f"Ring touched wire ({self.events.wire_touch_count})", flush=True)
            elif event.startswith('checkpoint'):
                print(f"Passed checkpoint {event[-1]}", flush=True)
            else:
                print(event.replace('_', ' ').capitalize(), flush=True)
            if event == 'task_ended':
                print(f"Total contact time: {self.events.contact_time:.2f} s", flush=True)
                print(f"Trial duration: {self.events.duration:.2f} s", flush=True)
            if self.cobi is not None:
                self.cobi.send(code)

    # ---------------------------------------------------------------- control loop

    def control_loop(self):
        if self.events is not None:
            self.update_events()

        # Wait until every input we need has arrived
        if self.ring_msg is None or self.T_wire_world is None or self.T_camera_world is None:
            return
        if not self.opt.sim and (self.twist['L'] is None or self.twist['R'] is None):
            return

        # Safety: if the ring-mover test script stops, stop the feedback too
        if (self.last_ring_cmd_time is not None and
                time.time() - self.last_ring_cmd_time > MOVER_TIMEOUT_S):
            if not self.mover_timeout_reported:
                print("Ring mover stopped sending commands - feedback off", flush=True)
                self.mover_timeout_reported = True
            self.zero_wrench()
            return

        g = self.gains
        T_ring_wire = self.ring_frame_in_wire()
        ring_com = to_np(T_ring_wire.p)
        ring_z = to_np(T_ring_wire.M.UnitZ())
        t, distance, wire_point = self.wire.closest_point(ring_com)

        self.debug('ring_pos_x', ring_com[0])
        self.debug('ring_pos_y', ring_com[1])
        self.debug('ring_pos_z', ring_com[2])
        self.debug('radial_error', distance)

        # Safety: no feedback once the ring is off the wire
        if distance > RING_OFF_DISTANCE:
            if not self.ring_off_reported:
                print("Ring is off the wire - feedback off", flush=True)
                self.ring_off_reported = True
            self.zero_wrench()
            return
        self.ring_off_reported = False

        # Translational feedback
        f_spring, direction = core.linear_spring_force(
            distance, wire_point, ring_com, g['kp_pos'],
            g['linear_deadband'] * core.SCENE_SCALE)

        # Rotational feedback
        angle_deg, tangent = core.rotational_error(self.wire, t, ring_z)
        torque_spring = core.alignment_torque(
            angle_deg, tangent, ring_z, g['kp_rot'], g['angular_deadband'])

        forces, torques = {}, {}
        for side in 'LR':
            if self.opt.sim:
                forces[side], torques[side] = f_spring, torque_spring
                continue
            tw = self.twist[side].twist
            forces[side] = f_spring - core.linear_damping(to_np(tw.linear), g['kd_pos'], direction)
            torques[side] = torque_spring - core.angular_damping(to_np(tw.angular), g['kd_rot'])

        self.debug('force_magnitude', np.linalg.norm(forces['L']))
        self.debug('angular_error', angle_deg)
        self.debug('torque_x', torque_spring[0])
        self.debug('torque_y', torque_spring[1])
        self.debug('torque_z', torque_spring[2])

        self.publish_wrench(forces, torques)

    def run_control_loop(self):
        period = 1.0 / LOOP_RATE_HZ
        while rclpy.ok():
            start = time.perf_counter()
            self.control_loop()
            remaining = period - (time.perf_counter() - start)
            if remaining > 0:
                time.sleep(remaining)

    def shutdown(self):
        self.zero_wrench()
        if self.cobi is not None:
            self.cobi.close()


# -------------------------------------------------------------------- gain GUI

def run_gui(gains):
    """Sliders + text boxes that edit the gains dict in place while the task runs."""
    import tkinter as tk

    slider_max = {'max_force': 10.0, 'max_torque': 2.0, 'kp_pos': 500.0, 'kd_pos': 50.0,
                  'kp_rot': 0.5, 'kd_rot': 1.0, 'linear_deadband': 0.01, 'angular_deadband': 20.0}

    root = tk.Tk()
    root.title('Wire haptics gains')
    text_vars, sliders = {}, {}
    syncing = False

    def on_text(name):
        def update(*_):
            nonlocal syncing
            try:
                value = float(text_vars[name].get())
            except (ValueError, tk.TclError):
                return  # ignore half-typed values
            gains[name] = value
            syncing = True
            sliders[name].set(value)
            syncing = False
        return update

    def on_slider(name):
        def update(value):
            if not syncing:
                text_vars[name].set(f'{float(value):.4g}')
        return update

    for row, (name, value) in enumerate(gains.items()):
        upper = slider_max.get(name, max(value * 5, 1.0))
        tk.Label(root, text=name, anchor='w').grid(row=row, column=0, sticky='w', padx=6, pady=2)
        text_vars[name] = tk.StringVar(value=str(value))
        sliders[name] = tk.Scale(root, from_=0.0, to=upper, resolution=upper / 1000,
                                 orient=tk.HORIZONTAL, length=240, showvalue=False,
                                 command=on_slider(name))
        sliders[name].set(value)
        text_vars[name].trace_add('write', on_text(name))
        tk.Entry(root, textvariable=text_vars[name], width=10).grid(row=row, column=1, padx=6, pady=2)
        sliders[name].grid(row=row, column=2, padx=6, pady=2)
    root.mainloop()


# -------------------------------------------------------------------- main

def parse_options():
    p = ArgumentParser(description="Ring-and-wire task: MTM haptic feedback + fNIRS event markers.")
    p.add_argument('--no-grasp-check', action='store_true',
                   help='Send feedback even when no PSM is holding the ring')
    p.add_argument('--gui', action='store_true', help='Window for tuning gains live')
    p.add_argument('--debug', action='store_true', help='Publish /debug/* topics for PlotJuggler')
    p.add_argument('--sim', action='store_true',
                   help='Laptop testing without the dVRK (no coag pedal or MTM velocities, no damping)')
    p.add_argument('--mtm-perturb', action='store_true',
                   help='While the clutch is held, MTML motion is added to the ring pose')
    p.add_argument('--no-cobi', action='store_true', help="Don't connect to COBI Studio")
    p.add_argument('--no-events', action='store_true', help='Feedback only (no events, no COBI)')
    p.add_argument('--wire', default=core.DEFAULT_WIRE,
                   help=f"Which wire is loaded in AMBF: {' or '.join(core.WIRES)} "
                        f"(default: {core.DEFAULT_WIRE}), or a path to a wire .OBJ")
    p.add_argument('--gains', default=core.DEFAULT_GAINS_FILE, help='Gains YAML file')
    p.add_argument('--cobi-host', default=DEFAULT_HOST)
    p.add_argument('--cobi-port', type=int, default=DEFAULT_PORT)
    return p.parse_known_args()


def main():
    options, ros_args = parse_options()
    rclpy.init(args=ros_args)
    node = RingWireTask(options)
    try:
        if options.gui:
            # Tk needs the main thread, so ROS spins in the background
            threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
            run_gui(node.gains)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
