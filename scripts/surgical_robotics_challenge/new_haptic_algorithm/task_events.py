"""
Event tracking for the ring-and-wire task (no ROS here, so it can be tested on its own).

ring_wire_task.py feeds this the latest sensor readings every loop and calls
update(). update() returns the events that just happened; each one is sent to
COBI as a marker so it lines up with the fNIRS recording.

Sensors in the AMBF scene (see ADF/Phantoms/ring_wire_env/default.yaml):
  start_trigger, checkpoint1-5, end_trigger  - ghost objects the ring passes through
  ring_contact_sensor                        - reports what the ring is touching
"""

import time

# Marker values sent to COBI. 8 and 9 were reserved in the original script for
# "ring came off" and "PSM touched wire", which were switched off there.
EVENT_CODES = {
    'task_started': 0,
    'checkpoint1': 1,
    'checkpoint2': 2,
    'checkpoint3': 3,
    'checkpoint4': 4,
    'checkpoint5': 5,
    'wire_touched': 6,
    'ring_dropped': 7,
    'task_ended': 10,
}

CHECKPOINTS = ['checkpoint1', 'checkpoint2', 'checkpoint3', 'checkpoint4', 'checkpoint5']


def contains(object_names, keyword):
    """True if any sensed object name contains keyword (e.g. 'ring')."""
    return any(keyword in name for name in object_names)


class TaskEventTracker:
    def __init__(self):
        # What each sensor currently detects: sensor name -> list of object names.
        # ring_wire_task.py keeps these up to date from the ROS callbacks.
        self.sensed = {name: [] for name in ['start_trigger', *CHECKPOINTS, 'end_trigger']}
        self.ring_contacts = []
        self.ring_held = False  # True while either PSM is grasping the ring

        self.started = False
        self.ended = False
        self.checkpoints_passed = set()
        self.wire_touch_count = 0

        # "armed" flags: an event can fire again only after the condition clears
        self._touch_armed = False  # set once the ring is seen not touching the wire
        self._drop_armed = False   # set once the ring is seen being held

        self.start_time = None
        self.duration = 0.0
        self.contact_time = 0.0       # total seconds the ring touched the wire
        self._contact_start = None

    def update(self, now=None):
        """Check all events once. Returns a list of event names that just happened."""
        now = time.perf_counter() if now is None else now
        events = []
        touching_wire = contains(self.ring_contacts, 'wire')

        # Task start: ring passes the start trigger while being held
        if not self.started and contains(self.sensed['start_trigger'], 'ring') and self.ring_held:
            self.started = True
            self.start_time = now
            events.append('task_started')

        if self.started:
            # Checkpoints: each is reported once
            for name in CHECKPOINTS:
                if name not in self.checkpoints_passed and contains(self.sensed[name], 'ring'):
                    self.checkpoints_passed.add(name)
                    events.append(name)

            # Contact timer: total time the ring is touching the wire
            if touching_wire and self._contact_start is None:
                self._contact_start = now
            elif not touching_wire and self._contact_start is not None:
                self.contact_time += now - self._contact_start
                self._contact_start = None

        if not touching_wire:
            self._touch_armed = True
        if self.ring_held:
            self._drop_armed = True

        if self.started and not self.ended:
            # Wire touched: each new touch while the ring is held
            if self._touch_armed and touching_wire and self.ring_held:
                self._touch_armed = False
                self.wire_touch_count += 1
                events.append('wire_touched')

            # Ring dropped: was held, now nobody holds it
            if self._drop_armed and not self.ring_held:
                self._drop_armed = False
                events.append('ring_dropped')

            # Task end: ring passes the end trigger
            if contains(self.sensed['end_trigger'], 'ring'):
                self.ended = True
                self.duration = now - self.start_time
                events.append('task_ended')

        return events
