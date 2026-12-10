# State-only V2V bridge

Current operator-confirmed roles: **utav04 circulates; utav14 waits and enters**.
The earlier PDFs described the opposite roles; follow the current setup here.

This prototype reads utav04's `/amcl_pose`, `/odom`, and local TF in domain 15,
publishes `/fleet/utav04/state` in shared domain 50, then republishes that state on
utav14's `/v2v/peer_state` in domain 14. It never publishes navigation goals,
transforms, joystick messages, or motor commands. It is not an entry
controller. The receiver logs actual message-receipt time plus the configured
fixed wait as a hypothetical deadline; it does not decide that entry is safe
or command motion.

The bridge uses JSON in `std_msgs/msg/String` so both existing Jazzy images can
run it without a custom-message build. Covariance fields are not repurposed.
The vehicle-specific shared topic and local peer topic replace the old
`/car15/state` and `/car_b/state` names. The message type also differs from
the Odometry sketch in the PDFs. Do not run the old
Odometry relay or advisor against these topics. A future advisor must decode
this envelope (or use a dedicated custom ROS message).

## Running

Run these commands on the **host**, not inside a container. The launcher uses
the existing `airfield-pkg-ut_automata:latest` image, host networking, and host IPC
(matching Airfield's ROS containers for Fast DDS shared-memory delivery), without
hardware devices or a navigation/driver launch. It does not need the full stack
running on the entering car to receive the circulating car's state. If utav14's
localization and odometry are running, the receiver also logs its own pose/speed
and map-frame separation from utav04; those fields are null when unavailable.
The circulating car needs its normal localization and odometry running for the
transmitter to have inputs.

On utav04, copy this directory from A if necessary:

```bash
scp -r utav14@10.159.76.12:/home/utav14/roboracer_ws/scripts/v2v ~/roboracer_ws/scripts/
```

Before transmitting, start utav04's domain-15 navigation stack with the verified map.
The `navstack_car15` plan has its own tmux session name so it cannot attach to the
domain-0 `navstack` session:

```bash
MAP=roundabout airfield project up navstack_car15
```

Then on utav04:

```bash
cd ~/roboracer_ws
bash scripts/v2v/run 10.159.76.12 tx --private-domain 15 --vehicle utav04 --map-id roundabout \
  --publish-interval-min-ms 100 --publish-interval-max-ms 300 \
  --simulated-latency-min-ms 0 --simulated-latency-max-ms 300
```

For the initial pass-only baseline, use a regular, undelayed stream instead of
those experiment settings:

```bash
bash scripts/v2v/run 10.159.76.12 tx --private-domain 15 --vehicle utav04 --map-id roundabout --rate 10 --simulated-latency-min-ms 0 --simulated-latency-max-ms 0
```

On utav14, run the receiver:

```bash
bash scripts/v2v/run 10.159.65.67 rx --private-domain 14 --vehicle utav04 --map-id roundabout \
  --fixed-margin-s 0.30 --log /logs/round1.jsonl
```

The receiver on utav14 prints positions/speed once per second and appends every accepted
message to its `data/v2v_logs/received.jsonl`, including receiver timestamps. Ctrl+C
stops either bridge. The launcher does not start or stop the driving stack.
Wi-Fi addresses can change; recheck them before using these examples.
The transmitter can sample a 100–300 ms send interval and uniformly sampled
0–300 ms simulated latency. This value does not delay network delivery, but the
per-lap shadow marker treats it as a virtual receive delay before adding the
fixed margin. For a zero-latency baseline, use the fixed 10 Hz command above
with both simulated-latency bounds set to zero.

`--map-id roundabout` is a label, **not proof** that both maps match. Before
interpreting coordinates together, compare the occupancy image, map resolution,
and origin on both cars, and localize each on the same saved map. The map was
not present on utav14 during initial implementation. Do not remap or overwrite
the existing map on utav04. Use each car's private-domain launch plan, not plain
`navstack` (domain 0), and select `MAP=roundabout` when starting navigation.
Starting either hardware stack requires an operator following the lab's normal
wheel-stand and joystick procedures; the bridge launcher alone does not.

## Interpreting timestamps

Each packet carries separate Unix/ROS-system timestamps in nanoseconds:

- `generated_at_ns`: transmitter serialization time.
- `pose_at_ns`: time of the current odometry sample whose pose was transformed
  into map coordinates using `map -> odom` at that same time.
- `velocity_at_ns`: the original odometry timestamp.
- `localization_at_ns`: original raw AMCL timestamp when available; null if a
  raw AMCL pose has not arrived since transmitter startup.
- `pose_source`: `map_correction_composed_with_odometry` distinguishes the
  current propagated position from old raw-AMCL recordings.
- `simulated_latency_ns`: sampled artificial latency for this message.
- `simulated_arrival_at_ns`: generated time plus simulated latency; a modeled
  sender-clock arrival, not the actual receive time. The per-lap shadow marker
  uses the sampled latency as a virtual delay after actual receiver arrival.

Repeated transmissions retain original measurement timestamps. A fresh packet
can contain stale measurements. An old raw AMCL pose can occur while stationary.
The transmitter now applies timestamp-matched map correction to the pose from
the same odometry message as speed; it does not re-date old AMCL measurements
or wait for a duplicate `odom -> base_link` TF stream. Missing map transforms
suppress transmission, and stopped odometry keeps its old measurement time so
the receiver can identify staleness. Existing JSON timing fields and analysis
outputs remain available. A fresh propagated position is not proof of correct
map alignment or a localization-error bound.
The transmitter uses reliable, transient-local QoS for `/amcl_pose` so it can
receive AMCL's retained pose even when started after localization.
No arrival predictor or automatic entry is added by this fix. Receiver-local
pose/separation snapshots still use raw AMCL and can themselves be old; do not
treat them as synchronized ground truth or use them to authorize motion.

The console defaults to `CLOCK SYNC UNVERIFIED`. Verify time synchronization
and acceptable offset on **both** cars before passing `--clocks-synced`.
`timedatectl show -p NTPSynchronized` is a first check, not a bound on relative
clock error. Chrony tracking/source reports can give offset and uncertainty.
With the flag, the three printed ages refer to packet/pose/velocity respectively.
Any age above `--stale` (default 0.5 s), a future timestamp beyond 50 ms, or a
receive gap beyond the threshold prevents a fresh-state label. This label is
diagnostic only and never authorizes entry. The receiver log records a
receiver-clock deadline as `received_at_ns + --fixed-margin-s`.
Separately, it records a counterfactual sender-clock deadline as
`simulated_arrival_at_ns + --fixed-margin-s`; simulated latency is metadata and
is not actual network delay. No actual network delay or loss is injected.
Generate a CSV, JSON summary, and SVG plots from a receiver log with:

```bash
python3 scripts/v2v/analyze_v2v.py data/v2v_logs/round1.jsonl \
  --output-dir data/v2v_reports/round1 --fixed-margin-s 0.30
```

The report includes sampled-latency and interval statistics, sequence gaps,
shadow fixed-margin timing, sender trajectory, and age-qualified map-frame
separation when utav14's pose was logged. Separation remains a localization
estimate, not ground truth or a safety decision. Cross-robot age and separation
are included only when `--clocks-synced` is explicitly supplied.

### Observer ground truth: safe time and entry performance

The bridge does not determine when the merge is physically safe. The
fixed-margin deadline is a logged hypothetical recommendation, not an actual
GO. Sampled latency is metadata, not a delay to delivery. To compare a
hypothetical deadline with an independent physical observation, an observer
can mark events on utav14. Create a unique `trial-id`
for each pass and use that same ID for all its marks. Record `safe_to_enter`
when an independent observer's predefined clearance criterion is met,
`clear_trigger_received` when selecting the received peer message that the
baseline would use, then `entry_started` and `entry_complete` if an operator
actually performs the entry. Marks are timestamps of the operator's command;
include realistic observer reaction and timestamping uncertainty. These tools
do not command the robot.

For a per-lap shadow baseline, run the following on utav14 when the observer
sees utav04 pass the agreed entrance reference point. It selects the first
receiver message logged after the mark, waits that message's sampled simulated
latency plus the configured fixed margin, then prints and records
`SHADOW WOULD ENTER NOW`. The packet itself is delivered normally; only the
shadow indication is delayed. Use a unique ID for each lap pass, for example
`trial_01_lap_01`. The event is advisory only and is never published to a
vehicle-control topic:

```bash
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/shadow_trial_01.jsonl \
  --trial-id trial_01_lap_01 \
  --event entrance_passed \
  --operator observer1 \
  --uncertainty-ms 500 \
  --receiver-log data/v2v_logs/trial_01.jsonl
```

The timestamp is when the observer starts this command; include observer
reaction time in `--uncertainty-ms`. Repeat once per lap with a new pass ID.
Analysis of the receiver and shadow-event logs produces a per-pass CSV and SVG
showing actual message receipt, virtual receipt, and hypothetical would-enter
time relative to the observer mark. This models latency in the advisory timing;
it does not delay the network packet or control the car.

Example (run on utav14; use a different trial ID for each pass):

```bash
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth.jsonl --trial-id trial-001 \
  --event safe_to_enter --operator observer1 --uncertainty-ms 500 \
  --note "Independent observer confirmed the predefined merge area clear"

python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth.jsonl --trial-id trial-001 \
  --event clear_trigger_received --operator observer1 \
  --receiver-log data/v2v_logs/round1.jsonl \
  --note "Selected latest received state as the baseline trigger"

python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth.jsonl --trial-id trial-001 \
  --event entry_started --operator observer1
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth.jsonl --trial-id trial-001 \
  --event entry_complete --operator observer1
```

`clear_trigger_received` captures the latest receiver-log sample's session,
sequence, actual receiver timestamp, and both deadline estimates. This makes
the selected trigger auditable. `hypothetical_due_minus_safe_ms` compares
actual logged receipt plus the fixed wait with the independent safe-time mark.
`simulated_deadline_minus_safe_ms` separately compares the sender's generation
time plus sampled latency metadata plus the fixed wait; the metadata is not
actual network delay. Both are advisory deadline comparisons, not proof of
safe/unsafe entry.
`entry_start_after_safe_s`, `entry_duration_s`, and conflict/near-miss counts
come from observer marks, not autonomous event detection; entry timing includes
uncertainty bounds based on the marked event uncertainties. Unmarked/incomplete
trials are reported as such, not inferred as successes.

For the actual receiver-receipt deadline comparison, both the deadline and
observer mark are in utav14's clock. A measured sender-minus-receiver offset is
still required for message-age metrics, separation freshness, and the separate
simulated-arrival comparison. `timing_probe.py check` reports
`server_minus_client_offset_ms_at_best_rtt`; when utav04 is the probe server
and utav14 the client, this is the required sender-minus-receiver estimate.
Use the uncertainty bound supported by the probe report and repeat the check
for each experiment session:

```bash
python3 scripts/v2v/analyze_v2v.py data/v2v_logs/round1.jsonl \
  --ground-truth-log data/v2v_logs/ground_truth.jsonl \
  --output-dir data/v2v_reports/round1 --fixed-margin-s 0.30 \
  --clocks-synced --sender-minus-receiver-offset-ms -4.7 \
  --clock-uncertainty-ms 5
```

Replace both example clock values with the measured estimate and conservative
uncertainty bound for that run; do not use them as clock results. Positive
offset means utav04's clock is ahead of utav14's; the analyzer corrects sender
timestamps into utav14's clock before comparing them. Without clock
verification, entry durations from observer marks are still reported, but
cross-robot message-age metrics, simulated-deadline comparisons, and fresh
inter-robot distance samples are omitted. The actual-receipt deadline
comparison remains available because both it and the safe-time mark use
utav14's clock. Ground-truth mode adds
`ground_truth_events.csv`, `ground_truth_trials.csv`, and
`ground_truth_timing.svg` to the regular report. Distance is a timestamp-age
filtered map estimate; independent tracking is needed to claim physical
separation accuracy. Conflict/near-miss marks and a small number of trials do
not establish statistical safety.

The envelope also includes sender/session/sequence IDs, frame (`map`), map and
route labels, x/y in meters, yaw in radians, signed forward speed in m/s, and
the original velocity frame. Heading describes the pose measurement time, and
speed describes the same odometry measurement time in new propagated states.
Wrong-map, malformed, duplicate, reordered, and retired-session messages are
rejected. Receiver sequence gaps can include DDS/application loss, not just
radio loss. Restart both bridge ends after a sender clock reset.

## Checks

Pure-Python validation/order/freshness tests:

```bash
python3 -m unittest discover -s scripts/v2v -p test_state.py -v
```

`test_ros.py` tests the full tx/rx chain on test domains 71/72/73, changing
position values, stale source measurements despite repeated fresh transmissions,
and absence of command topics. Run it only in an isolated hardware-free image:

```bash
docker run --rm --network none --read-only --tmpfs /tmp --cap-drop ALL \
  --security-opt no-new-privileges -e HOME=/tmp \
  -e PYTHONDONTWRITEBYTECODE=1 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v "$PWD/scripts/v2v:/v2v:ro" --entrypoint /bin/bash \
  airfield-pkg-ut_automata:latest \
  -lc 'source /opt/ros/jazzy/setup.bash; python3 /v2v/test_ros.py'
```

## Pass-only baseline: current setup

The goal is still utav14 waiting until utav04 has passed and fully cleared the
entrance. Conformal prediction and ETA-based decisions are deferred. The advisor
has no goals/drive-command interface; `GO` is a shadow recommendation only.

`pass_gate_config.json` now expects `utav04`. Its two points still need physical
review on the present track: `geometry_reviewed` remains false. Do not infer that
changing the sender ID validated the clearance point or built a merge maneuver.

Keep the receiver running on utav14, then use a second utav14 host terminal:

```bash
bash scripts/v2v/run 10.159.65.67 advisor --private-domain 14 --config /v2v/pass_gate_config.json --clocks-synced
```

The `advisor` launcher mode is restored alongside existing bridge modes, and
explicit `--log`/`--log=...` options are preserved. Advice logs default to
`data/v2v_logs/pass_advice.jsonl`. Both cars stay stationary for setup. After
checking geometry, observe one pass with utav14 parked before connecting any
merge controller. Reliable looping is accepted as completed by the team; this
change does not retest or alter utav04 navigation.

November 30 checks: 19 state/timing/pass-detector tests passed. The isolated
hardware-free bridge test passed with rotation/translation into map coordinates,
current pose and velocity at the same timestamp, original AMCL time preserved,
stale odometry detection, missing-map-TF handling, and teammate logging/report
generation intact. Updated code still needs deployment and live verification
on utav04. The unchanged `test_analyze_v2v.py` has a pre-existing import mismatch:
it requests `advisor_summary`, `receiver_summary`, and `distribution`, which
the current `analyze_v2v.py` does not provide. Its existing CLI report generation
did pass the bridge integration test; the mismatched test was not deleted or
silently claimed to pass.

Before changes, the full V2V directory was copied under
`data/v2v_backups/2026-11-30_before_freshness_1796083546148244183/`.
The prior utav04 copy remains separate under `data/utav04_latest/v2v/`.

## Roundabout merge after the December 3 border contact

The roundabout Nav2 launch loads `roundabout_safety.yaml` with a footprint
based on the car model, a 0.25 m/s forward limit, and a lidar stop polygon
named `BorderStop`. A collision-monitor stop cancels an active V2V goal.

For the next merge preview, use `--goal 0.90 1.43 94`. The saved-map planner
check used an entrance pose of `--start 1.202 -0.344 109`. Use a tighter
start check with `--start-position-tolerance-m 0.05` and
`--start-heading-tolerance-deg 7`. The merge connector's
`--behavior-tree` should name the installed
`share/av_navigation/config/roundabout_merge.xml` in the Nav2 server
container. This tree uses the Ackermann planner and omits recovery
maneuvers. Verify the new run on track with utav04 parked before arming
another two-car trial.

The continuous-path alternative keeps the same V2V clearance trigger and sends
one `FollowPath` goal through entry and almost one lap. The path starts at
`(1.10, -0.42, 110°)` and ends short of the join point so Nav2 cannot count
the first visit to that point as the end of the lap. It uses the roundabout
safety profile and requires the whole path to be clear in the live costmap.

```bash
bash scripts/v2v/run 10.159.65.67 merge --private-domain 14 \
  --path /v2v/roundabout_merge_path.json
```

This previews the path check. For a live lap, both operators must stage
utav04 clear of the entire path after it passes. The verified gap and run
budget must cover travel around the loop as well as the merge.

For a short right-turn demo, use `--path /logs/short_merge_20261203_path.json
--controller-id MergeArc`. This takes the entrance arc at up to 0.18 m/s.
The path starts at `(1.10, -0.42, 110°)` and finishes at about
`(0.97, 0.48, 79°)`. The controller tracks the curve forward with Nav2's
collision check and the same lidar stop zone.

## Offline conformal clearance comparison

### Final paper timing replay

Run this from the repository root with Python 3 and Poppler's `pdftotext`:

```bash
python3 scripts/v2v/conformal_paper_replay.py \
  --supplement-pdf /path/to/roundabout_data_logs.pdf \
  --archive data/v2v_exports/roundabout_trials_05_06_07_08_10.zip \
  --output-dir paper_replay
```

The script reads the 300 simulated calibration cases and the printed
separation-model inputs from the supplement. It computes receive intervals and
simulated delays for the same 50 marked passes from the original ZIP. It writes
`calibration_cases.csv`, `replayed_decisions.csv`, and `summary.json`.
The coverage on the 300 cases is calibration coverage. The signed-error check
uses the 45 complete timing records. The time-to-motion and safety outcomes
are modeled. No robot or ROS connection is needed.

### Earlier clearance-bound analysis

For each pass, give both observer marks the same unique trial ID. While the
circulating car is in the 0.5 m before the approach gate, record
`approach_sample` with `mark_ground_truth.py --receiver-log <current-rx-log>`.
After it reaches the physically verified rear-clear point, record
`safe_to_enter` with a note and realistic observer timing uncertainty. Use a
consistent observation procedure and keep utav14 parked for these recordings.
Restart the transmitter between the calibration and held-out test sessions.
Record the respective sender-minus-receiver clock offsets and their uncertainty.

```bash
python3 scripts/v2v/conformal_clearance.py CALIBRATION.jsonl TEST.jsonl \
  --config scripts/v2v/pass_gate_config.json \
  --calibration-offset-ms CAL_OFFSET --test-offset-ms TEST_OFFSET \
  --clock-uncertainty-ms OFFSET_UNCERTAINTY
```

The script predicts clearance from distance along the loop and forward speed,
then compares a fixed 0.30 s margin and a split-conformal margin on the same
held-out passes. It uses one score per pass and needs at least 19 valid
calibration passes for a finite 95% margin. This minimum does not establish
that successive laps are independent. Use representative repeat runs and
report the actual held-out count and skipped trials. Observer timing uncertainty
is included in the clearance reference. Results describe offline clearance-time
coverage and delay relative to that reference. The on-car pass advisor still
uses the observed pass, and this comparison has no actuation interface.

### Age-aware conformal comparison

Add `--age-threshold-ms 180` to the clearance comparison to fit separate
buffers for pose ages below 180 ms and at or above 180 ms. It uses
clock-corrected pose age at prediction time. Choose the threshold before
evaluating the test runs. Each age group needs at least 19 calibration
passes at 95% or 9 at 90%. The report leaves a group's margin unset
when it has too few passes for a finite quantile.

The December 1 baseline runs can also be replayed against the baseline's
clearance model. In this replay, message age is the sender's pose age at
transmission plus the logged simulated latency. It excludes the real
one-way network delay, which wasn't measured for those runs.

```bash
python3 scripts/v2v/conformal_shadow_report.py \
  --calibration data/v2v_logs/shadow_trial_{05,06,07}.jsonl \
  --test data/v2v_logs/shadow_trial_{08,10}.jsonl \
  --receiver-log-dir data/v2v_logs --age-threshold-ms 180 --alpha .10 \
  --output-dir data/v2v_reports/conformal_age_aware_90
```

The three-way chart uses 90% nominal calibration because the fresh group
has 11 calibration passes. For the 95% report, use `--alpha .05` and a
separate output directory. These replays evaluate the modeled clearance
target, and repeated laps within a run may be dependent.
