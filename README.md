# Age-Aware Safety Margins for Low-Delay Coordination at Connected Roundabouts

How should a vehicle adjust its roundabout entry margin when the information
it receives is older? We used two lab cars to record vehicle-to-vehicle (V2V)
messages, then compared fixed, pooled conformal, and age-aware conformal
margins by replaying the same 50 marked passes. The repository contains the
logging code, replay analysis, and configuration used for the physical testbed.

## Repository layout

```text
scripts/v2v/          V2V logging and paper replay scripts
data/                 Data supplement, raw five-run archive, and trial configs
results/paper_replay/ Generated CSVs and summary statistics
plans/                Airfield launch plans for both cars
packages/ and rviz2/  Robot software changes, map, and visualization config
hardware/             ROS bag, trial logs, and utav04 navigation reference
```

## Data

The raw archive contains 3,497 received packets and the observer records for
50 passes across five runs. The data supplement documents how passes were
matched to packets and provides the 300 simulated calibration errors and
the inputs to the separation model. Time-to-motion, separation, and safety
flags in the policy comparison are modeled. [Data supplement](data/roundabout_data_logs.pdf) ·
[Raw archive](data/v2v_exports/roundabout_trials_05_06_07_08_10.zip)

## Reproduce the numerical results

Install Python 3 and Poppler's `pdftotext`, then run from the repository root.

```bash
python3 scripts/v2v/conformal_paper_replay.py \
  --supplement-pdf data/roundabout_data_logs.pdf \
  --archive data/v2v_exports/roundabout_trials_05_06_07_08_10.zip \
  --output-dir results/paper_replay
```

The script calibrates on 300 simulated arrival errors, matches each pass
marker to the next packet in the original five-run archive, and applies all
three margins to each pass. The signed-error coverage check uses the 45
records with complete timing fields. The replay needs no ROS installation
or robot connection.

| Policy | Mean pass-to-advisory time | Stale coverage on the calibration set |
| --- | ---: | ---: |
| Fixed | 0.502 s | 98.8% (82/83) |
| Pooled conformal | 0.392 s | 89.2% (74/83) |
| Age-aware conformal | 0.391 s | 96.4% (80/83) |

The replay exports calibration cases, decisions by pass and policy, and
summary statistics. [Replay outputs](results/paper_replay)

## Physical testbed

The lab cars use an NVIDIA Jetson Orin Nano for ROS 2, a Hokuyo UST-10LX
LiDAR for range sensing, and a VESC for throttle and steering. Start with
charged LiPo batteries, SSH access to both cars over the lab network or
VPN, and a paired PlayStation controller for each car. Before a track run,
check that `/scan` and `/odom` are publishing on each car and that the
operator can reach the motor-enable cutoff.

The launch plans use ROS domain 15 on utav04 and domain 14 on utav14. Copy the
relevant source and configuration files into the lab's Airfield workspace
and rebuild the modified packages before launching. Use the roundabout map
and initialize each car's pose in RViz.

| Car | Role in data collection | Launch command |
| --- | --- | --- |
| utav04 | Circulating car and V2V transmitter | `MAP=roundabout airfield project up navstack_car15` |
| utav14 | Car at the entrance and V2V receiver | `MAP=roundabout airfield project up navstack_car14` |

Use the current peer addresses in the data collection commands. Both
car-specific launch plans referenced above are included. The utav04 reference
folder contains its recorded loop waypoints and navigation settings.
[Launch plans](plans) · [V2V data collection commands](scripts/v2v/DATA_COLLECTION.md) ·
[utav04 navigation reference](hardware/utav04-reference)

The bag and connector logs record separate physical merge development trials.
They include attempts that canceled or aborted, and the study does not assign
those attempts to the three replay policies.
[ROS bag and connector logs](hardware)

### Base software revisions

| Repository | Commit |
| --- | --- |
| RoboRacer workspace | `1abdca123f8defeb46f2639243c24a0d8316cb1d` |
| av_navigation | `0a4944aba04508e8c75162513ebd037d80e2de23` |
| ut_automata | `66894c3c32dc4e7538eb49588d1c6b6642c7ea7e` |

[RoboRacer workspace](https://github.com/ut-av/roboracer_ws) ·
[av_navigation](https://github.com/ut-av/av_navigation) ·
[ut_automata](https://github.com/ut-amrl/ut_automata)
