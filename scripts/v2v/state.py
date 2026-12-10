"""Wire format and ordering for the state-only V2V prototype (no ROS dependency)."""
import json
import math


def decode(raw, vehicle, map_id):
    if len(raw) > 16384:
        raise ValueError('oversized state')
    m = json.loads(raw)
    if not isinstance(m, dict) or m.get('schema_version') != 1:
        raise ValueError('unsupported schema')
    for key, expected in [('vehicle_id', vehicle), ('map_id', map_id), ('frame_id', 'map')]:
        if m.get(key) != expected:
            raise ValueError('unexpected ' + key)
    for key in ('session_id', 'route_id', 'velocity_frame'):
        if not isinstance(m.get(key), str) or not m[key]:
            raise ValueError('missing ' + key)
    for key in ('sequence', 'generated_at_ns', 'pose_at_ns', 'velocity_at_ns'):
        if type(m.get(key)) is not int or m[key] < (0 if key == 'sequence' else 1):
            raise ValueError('invalid ' + key)
    for key in ('x', 'y', 'yaw', 'speed_mps'):
        if type(m.get(key)) not in (float, int) or not math.isfinite(m[key]):
            raise ValueError('invalid ' + key)
    # Local source times cannot substantially follow transmission time.
    if max(m['pose_at_ns'], m['velocity_at_ns']) > m['generated_at_ns'] + 50_000_000:
        raise ValueError('source timestamp follows transmission')
    simulation_fields = ('simulated_latency_ns', 'simulated_arrival_at_ns')
    if any(key in m for key in simulation_fields):
        if not all(key in m for key in simulation_fields):
            raise ValueError('incomplete simulated timing')
        latency = m['simulated_latency_ns']
        arrival = m['simulated_arrival_at_ns']
        if type(latency) is not int or not 0 <= latency <= 60_000_000_000:
            raise ValueError('invalid simulated_latency_ns')
        if type(arrival) is not int or arrival != m['generated_at_ns'] + latency:
            raise ValueError('invalid simulated_arrival_at_ns')
    return m


def fixed_margin_timing(m, margin_s):
    if not isinstance(margin_s, (int, float)) or not math.isfinite(margin_s) or margin_s < 0:
        raise ValueError('invalid fixed margin')
    arrival = m.get('simulated_arrival_at_ns')
    if arrival is None:
        return None
    due = arrival + round(margin_s * 1_000_000_000)
    return {
        'fixed_margin_ns': round(margin_s * 1_000_000_000),
        'hypothetical_due_at_ns': due,
        'message_to_due_ns': due - m['generated_at_ns'],
        'pose_measurement_to_due_ns': due - m['pose_at_ns'],
    }


class Order:
    def __init__(self):
        self.session = None
        self.sequence = -1
        self.generated = -1
        self.retired = set()

    def accept(self, m):
        session = m['session_id']
        if session in self.retired or m['generated_at_ns'] < self.generated:
            return False
        if session == self.session and m['sequence'] <= self.sequence:
            return False
        if self.session is not None and session != self.session:
            self.retired.add(self.session)
        self.session, self.sequence = session, m['sequence']
        self.generated = m['generated_at_ns']
        return True


def health(m, now_ns, receive_gap, clocks_synced, stale):
    if m is None:
        return 'NO DATA'
    if receive_gap > stale:
        return 'LINK STALE'
    if not clocks_synced:
        return 'CLOCK SYNC UNVERIFIED'
    ages = [(now_ns - m[k]) / 1e9 for k in
            ('generated_at_ns', 'pose_at_ns', 'velocity_at_ns')]
    if min(ages) < -0.05:
        return 'CLOCK/TIMESTAMP ERROR'
    if max(ages) > stale:
        return 'STATE STALE'
    return 'FRESH STATE (not a merge decision)'
