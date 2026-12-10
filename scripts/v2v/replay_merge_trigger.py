"""Exercise one merge request per armed trial using a recorded advisor log."""

import argparse
import json
from pathlib import Path


class MergeTrigger:
    """Consume one fresh GO after this trial observes a clearance."""

    def __init__(self, request_merge, *, vehicle='utav04', map_id='roundabout'):
        self.request_merge = request_merge
        self.vehicle = vehicle
        self.map_id = map_id
        self.last_stamp = None
        self.clearance = None
        self.consumed = False

    def observe(self, event, now_ns):
        if self.consumed:
            return
        stamp = event.get('recorded_monotonic_ns')
        if (
            type(stamp) is not int or not 0 <= now_ns - stamp <= 150_000_000
            or event.get('vehicle_id') != self.vehicle
            or event.get('map_id') != self.map_id
            or event.get('clocks_synced') is not True
        ):
            self.clearance = None
            return
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        run_id = event.get('run_id')
        phase, decision = event.get('phase'), event.get('decision')
        if phase == 'CLEARING' and decision == 'WAIT' and run_id:
            elapsed = event.get('elapsed_since_clear_rx_s')
            if isinstance(elapsed, (int, float)) and 0 <= elapsed <= 60:
                self.clearance = (run_id, stamp - round(elapsed*1e9))
            else:
                self.clearance = None
        elif phase == 'GO' and decision == 'GO':
            if self.clearance is None:
                return
            clear_run, clear_stamp = self.clearance
            wait_s, window_s = event.get('fixed_wait_s'), event.get('go_window_s')
            if (
                run_id != clear_run
                or not isinstance(wait_s, (int, float)) or not 0 < wait_s <= 60
                or not isinstance(window_s, (int, float)) or not 0 < window_s <= 60
                or not wait_s*1e9 <= now_ns - clear_stamp < (wait_s+window_s)*1e9
            ):
                self.clearance = None
                return
            self.consumed = True
            self.request_merge(event)
        else:
            self.clearance = None


def load_transitions(path):
    with path.open(encoding='utf-8') as stream:
        for line_number, line in enumerate(stream, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except ValueError as exc:
                raise ValueError(f'{path}:{line_number}: invalid JSON') from exc
            if row.get('event') in ('run_start', 'phase_transition'):
                yield line_number, row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('advisor_log', type=Path)
    parser.add_argument('--arm-at-line', type=int, required=True,
                        help='first log line in the trial to replay')
    args = parser.parse_args()
    requests = []
    trigger = MergeTrigger(lambda event: requests.append(event['recorded_at_ns']))
    go_count = 0
    for number, row in load_transitions(args.advisor_log):
        if number < args.arm_at_line:
            continue
        if row['decision'] == 'GO':
            go_count += 1
        trigger.observe(row, row['recorded_monotonic_ns'])
    print(json.dumps(dict(mode='offline', observed_go_transitions=go_count,
                          simulated_merge_requests=len(requests),
                          request_recorded_at_ns=requests), indent=2))
    return 0 if len(requests) == 1 else 1


if __name__ == '__main__':
    raise SystemExit(main())
