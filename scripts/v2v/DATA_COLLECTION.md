# V2V baseline data collection

This guide collects telemetry and fixed-margin **shadow** results:

- **utav04** is the circulating-state sender (ROS domain 15).
- **utav14** is the receiver/logger (ROS domain 14) and stays parked for the
  shadow run.
- The fixed-margin deadline is recorded for analysis only. The V2V scripts do
  not command either robot or authorize an entry.

The first stationary link check needs no movement. For a moving telemetry run,
only utav04 circulates, under the lab's approved operator/spotter procedure;
utav14 remains parked. Do not connect this script to drive, navigation-goal,
or entry commands.

## 1. Prepare

Use the robots' current Wi-Fi addresses. Last known:

| Robot | Wi-Fi IP | V2V role |
|---|---|---|
| utav04 | `10.159.65.67` | sender |
| utav14 | `10.159.76.12` | receiver |

The VPN addresses used for SSH may differ. The addresses passed to `scripts/v2v/run`
must be the peer's reachable robot address for ROS discovery.

On utav14, confirm the V2V scripts are present:

```bash
cd ~/roboracer_ws
ls scripts/v2v/run scripts/v2v/analyze_v2v.py scripts/v2v/mark_ground_truth.py
```

If utav04 needs the scripts, copy them from a utav14 terminal. This uses
utav04's last-known VPN address:

```bash
scp -r ~/roboracer_ws/scripts/v2v \
  utav04@10.1.0.104:~/roboracer_ws/scripts/
```

If that address is no longer reachable, use utav04's current verified SSH
address. Verify any newly presented SSH host key with the robot's trusted
console fingerprint; do not disable host-key checking.

On utav04, confirm the copy:

```bash
cd ~/roboracer_ws
ls scripts/v2v/run
```

Before the V2V transmitter can send valid poses, utav04 must already have its
**lab-approved domain-15 localization/odometry stack** running with the
`roundabout` map. Confirm with the operator which startup plan is valid for
utav04. The workspace used to prepare this guide does not contain a verified
`navstack_car15` plan, so do not substitute the generic domain-0 plan or
utav14's domain-14 plan. If the correct stack is not running, stop here and
get the approved utav04 startup procedure.

TurboVNC is not needed to run the V2V, clock-check, or analysis scripts. Use
it only if your independently verified robot startup procedure requires a
desktop/RViz view. Keep the approved hardware checklist, operator, spotter,
and emergency stop in place for any moving-robot work.

## 2. Start a stationary communication check

Use a unique name per run. These commands create `round1.jsonl` on utav14.
Start the receiver first, on **utav14**:

```bash
cd ~/roboracer_ws
bash scripts/v2v/run 10.159.65.67 rx \
  --private-domain 14 \
  --vehicle utav04 \
  --map-id roundabout \
  --fixed-margin-s 0.30 \
  --log /logs/round1.jsonl
```

Leave that terminal running. On **utav04**, start the transmitter while both
robots are stationary:

```bash
cd ~/roboracer_ws
bash scripts/v2v/run 10.159.76.12 tx \
  --private-domain 15 \
  --vehicle utav04 \
  --map-id roundabout \
  --rate 10 \
  --simulated-latency-min-ms 0 \
  --simulated-latency-max-ms 300
```

Check that utav04 reports `transmitting source states` and utav14's accepted
`count` rises with `rejected=0`. Initial `NO DATA` while discovery starts is
normal. Confirm utav04's reported x/y match its expected localized map position;
zero x/y and zero speed are only expected if that is its actual pose and it is
stationary.

The receiver log is saved on the utav14 host at:

```text
~/roboracer_ws/data/v2v_logs/round1.jsonl
```

Stop both scripts with Ctrl+C. This check validates the link and logger, not
motion, one-way latency, or entry performance.

## 3. Collect a moving shadow run

Use a new log filename for every run. Start the receiver on **utav14** before
the run:

```bash
cd ~/roboracer_ws
bash scripts/v2v/run 10.159.65.67 rx \
  --private-domain 14 \
  --vehicle utav04 \
  --map-id roundabout \
  --fixed-margin-s 0.30 \
  --log /logs/circle_trial_001.jsonl
```

In another terminal on **utav04**, start the transmitter before the approved
circulation run:

```bash
cd ~/roboracer_ws
bash scripts/v2v/run 10.159.76.12 tx \
  --private-domain 15 \
  --vehicle utav04 \
  --map-id roundabout \
  --rate 10 \
  --simulated-latency-min-ms 0 \
  --simulated-latency-max-ms 0
```

Only utav04 circulates for this shadow run; utav14 remains parked. Follow the
lab's separate approved procedure for any physical motion. Do not use a V2V
recommendation to authorize an entry.

The sender samples simulated latency between 0 and 300 ms. It does not delay
network delivery. The receiver logs actual arrival; for each observer-marked
pass, the shadow tool treats the selected message's sampled latency as a
virtual delay, then waits the 0.30-second fixed margin before printing its
advisory. Clock calibration is still required for cross-robot one-way message
age.

### Per-lap shadow "would enter" indication

The observer runs this on **utav14** when utav04 passes the agreed entrance
reference point. It marks that moment, selects the first message received after
the mark, treats it as virtually received after its sampled simulated latency,
then waits the fixed margin configured on the receiver (0.30 seconds in these
instructions) and prints/logs `SHADOW WOULD ENTER NOW`. The real message is
not delayed, and the tool never sends a vehicle-control command. Use the same
receiver log for the trial and a unique ID for each lap:

```bash
cd ~/roboracer_ws
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/shadow_circle_trial_001.jsonl \
  --trial-id circle_trial_001_lap_01 \
  --event entrance_passed \
  --operator observer1 \
  --uncertainty-ms 500 \
  --receiver-log data/v2v_logs/circle_trial_001.jsonl
```

Repeat once per lap, changing the ID to `circle_trial_001_lap_02` through
`circle_trial_001_lap_10`. Run the command at each observed pass; its timestamp
is when you start the command, so include observer reaction time in the
uncertainty. It waits for the next receiver message, its sampled latency, and
the configured margin before printing the shadow indication. The first
message after the command is the trigger; no one-foot position threshold is
used.

Analyze the matching receiver and shadow-event logs together:

```bash
python3 scripts/v2v/analyze_v2v.py \
  data/v2v_logs/circle_trial_001.jsonl \
  --ground-truth-log data/v2v_logs/shadow_circle_trial_001.jsonl \
  --output-dir data/v2v_reports/circle_trial_001_shadow \
  --fixed-margin-s 0.30
```

This adds `shadow_would_enter.csv` and `shadow_would_enter.svg`, showing the
time from each observer mark to actual receipt, virtual receipt, and the
hypothetical shadow indication. Simulated latency affects the advisory timing,
not delivery of the network message.

### Optional independent event marks

Event marks are observer timestamps, not automatic detections. Use one unique
trial ID per pass. The independent observer should use a pre-agreed
safe-to-enter criterion and record realistic timestamping/reaction uncertainty.
Run these commands on **utav14** at the corresponding observed event:

```bash
cd ~/roboracer_ws
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth_trial_001.jsonl \
  --trial-id trial_001 \
  --event safe_to_enter \
  --operator observer1 \
  --uncertainty-ms 500 \
  --note "Independent observation met the predefined clearance criterion"
```

To mark the receiver message selected as the analysis trigger, run this when
that message has just arrived; it captures the latest receiver-log record and
its fixed-margin deadlines:

```bash
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth_trial_001.jsonl \
  --trial-id trial_001 \
  --event clear_trigger_received \
  --operator observer1 \
  --receiver-log data/v2v_logs/circle_trial_001.jsonl \
  --note "Observer selected the latest received message for comparison"
```

This marker does not mean the bridge detected clearance or published a `GO`.
Only record `entry_started` or `entry_complete` for an actual, separately
approved, operator-controlled trial. Those markers do not control the robot.
If such a trial is independently approved, run these on utav14 at the observed
events:

```bash
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth_trial_001.jsonl \
  --trial-id trial_001 \
  --event entry_started \
  --operator observer1 \
  --uncertainty-ms 500
```

```bash
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth_trial_001.jsonl \
  --trial-id trial_001 \
  --event entry_complete \
  --operator observer1 \
  --uncertainty-ms 500
```

If a conflict or near-miss is observed, document it rather than inferring it
from the message log:

```bash
python3 scripts/v2v/mark_ground_truth.py \
  --log data/v2v_logs/ground_truth_trial_001.jsonl \
  --trial-id trial_001 \
  --event near_miss_observed \
  --operator observer1 \
  --uncertainty-ms 500 \
  --note "Describe the independent observation"
```

## 4. Measure clock offset

Do this while the receiver is recording. Use the same current Wi-Fi addresses
as the V2V commands.

On **utav04**, run the temporary timestamp server in a separate terminal:

```bash
cd ~/roboracer_ws
python3 scripts/v2v/timing_probe.py serve \
  --bind 10.159.65.67 \
  --allow-peer 10.159.76.12 \
  --seconds 900
```

On **utav14**, run the client check in another terminal:

```bash
cd ~/roboracer_ws
python3 scripts/v2v/timing_probe.py check \
  --server 10.159.65.67 \
  --seconds 20 \
  --receiver-log data/v2v_logs/circle_trial_001.jsonl \
  --output data/v2v_logs/timing_circle_trial_001.json
```

Read the best-RTT sender-minus-receiver estimate and a conservative interval
half-width from the saved report:

```bash
python3 -c 'import json; x=json.load(open("data/v2v_logs/timing_circle_trial_001.json"))["summary"]["server_minus_client_offset_ms_at_best_rtt"]; e=x["server_minus_client_ms"]; u=max(abs(e-x["lower_ms"]),abs(x["upper_ms"]-e)); print(f"sender_minus_receiver_offset_ms={e:.3f}"); print(f"clock_uncertainty_ms={u:.3f}")'
```

Here utav04 is the server and utav14 is the client, so the reported offset is
sender clock minus receiver clock. Save these values with the run. The estimate
depends on the probe's clock and network assumptions; it is not a permanent
clock correction or a safety guarantee.

## 5. Stop and compile the report

After the run, press Ctrl+C in both V2V terminals. On **utav14**, confirm the
new log has records:

```bash
cd ~/roboracer_ws
wc -l data/v2v_logs/circle_trial_001.jsonl
```

Create a report without cross-robot clock-derived metrics:

```bash
python3 scripts/v2v/analyze_v2v.py \
  data/v2v_logs/circle_trial_001.jsonl \
  --output-dir data/v2v_reports/circle_trial_001 \
  --fixed-margin-s 0.30
```

If observer marks were recorded, include them in a separate report:

```bash
python3 scripts/v2v/analyze_v2v.py \
  data/v2v_logs/circle_trial_001.jsonl \
  --ground-truth-log data/v2v_logs/ground_truth_trial_001.jsonl \
  --output-dir data/v2v_reports/circle_trial_001_ground_truth \
  --fixed-margin-s 0.30
```

For clock-corrected message age, modeled arrival deadline, and fresh
map-frame distance estimates, run the analyzer with the measured values printed
above. Replace the two example numbers with the values from your timing report:

```bash
python3 scripts/v2v/analyze_v2v.py \
  data/v2v_logs/circle_trial_001.jsonl \
  --output-dir data/v2v_reports/circle_trial_001_clock_corrected \
  --fixed-margin-s 0.30 \
  --clocks-synced \
  --sender-minus-receiver-offset-ms -4.7 \
  --clock-uncertainty-ms 5
```

Do not use `-4.7` or `5` unless those are the measured values for this run.
The analyzer checks that any logged fixed margin matches `--fixed-margin-s`.

If observer marks were recorded, make an additional clock-corrected
ground-truth report:

```bash
python3 scripts/v2v/analyze_v2v.py \
  data/v2v_logs/circle_trial_001.jsonl \
  --ground-truth-log data/v2v_logs/ground_truth_trial_001.jsonl \
  --output-dir data/v2v_reports/circle_trial_001_clock_corrected_ground_truth \
  --fixed-margin-s 0.30 \
  --clocks-synced \
  --sender-minus-receiver-offset-ms -4.7 \
  --clock-uncertainty-ms 5
```

Again, replace the example offset and uncertainty with measured values.

The report folder contains:

- `summary.json`: counts and summary statistics.
- `samples.csv`: per-message timings, sequence gaps, positions, and eligible
  distance estimates.
- `ground_truth_events.csv` and `ground_truth_trials.csv`: observer marks and
  per-trial timing comparisons, when a ground-truth log was supplied.
- `simulated_latency.svg`, `fixed_margin.svg`, `trajectory.svg`, and
  `inter_vehicle_distance.svg`.
- `ground_truth_timing.svg` when a ground-truth log was supplied.

Inspect the summary on utav14:

```bash
python3 -m json.tool data/v2v_reports/circle_trial_001/summary.json
```

If clock synchronization was checked, inspect the clock-corrected report too:

```bash
python3 -m json.tool data/v2v_reports/circle_trial_001_clock_corrected/summary.json
```

Interpret `inter_vehicle_distance_m` only as a map/localization estimate, not
independently measured physical distance. `hypothetical_due_minus_safe_ms`
compares the receiver's actual logged receipt plus the fixed wait with the
observer's safe-time mark; the separately reported simulated deadline remains
a metadata-based model, not actual network delay or a real `GO`. Stationary
link checks and shadow runs do not establish collision avoidance or automatic
entry performance. Keep run conditions, map, fixed margin, clock-check report,
and observer identity/uncertainty with the outputs.

## 6. Copy files to the presentation computer

From the presentation computer, copy the raw log, observer marks, timing report,
and report folder from utav14. `10.1.0.114` is utav14's last-known VPN address;
use its current verified SSH address if different.

```bash
scp \
  utav14@10.1.0.114:~/roboracer_ws/data/v2v_logs/circle_trial_001.jsonl \
  utav14@10.1.0.114:~/roboracer_ws/data/v2v_logs/timing_circle_trial_001.json \
  .
```

If you recorded observer marks, also copy them:

```bash
scp \
  utav14@10.1.0.114:~/roboracer_ws/data/v2v_logs/ground_truth_trial_001.jsonl \
  .
```

Copy the report folders that you generated:

```bash
scp -r \
  utav14@10.1.0.114:~/roboracer_ws/data/v2v_reports/circle_trial_001 \
  .
```

If generated, copy the clock-corrected report separately:

```bash
scp -r \
  utav14@10.1.0.114:~/roboracer_ws/data/v2v_reports/circle_trial_001_clock_corrected \
  .
```

Insert the `.svg` charts into presentation software that supports SVG. Use
`summary.json` for reported metrics and `samples.csv` or the ground-truth CSVs
for tables and additional plots. The stationary 137-message check is useful
for demonstrating that the link/logger work; it is not a moving-roundabout
result. Do not report unmeasured latency, entry performance, or physical
separation as experimental findings.
