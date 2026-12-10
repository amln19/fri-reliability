"""Recompute the paper's 300-case calibration and 50-pass timing replay."""

import argparse
import csv
import json
import math
import re
import subprocess
from pathlib import Path
from statistics import mean, stdev
from zipfile import ZipFile


RUNS = ("05", "06", "07", "08", "10")
POLICIES = ("Fixed", "Pooled", "Age-aware")
AGE_CUTOFF_S = 0.20
ALPHA = 0.05


def age_bin(delay):
    return "fresh" if delay < AGE_CUTOFF_S else "stale"


def pdf_rows(pdf, first, last, pattern):
    text = subprocess.check_output(
        ["pdftotext", "-layout", "-f", str(first), "-l", str(last), str(pdf), "-"],
        text=True,
    )
    return [line.split() for line in text.splitlines() if re.match(pattern, line)]


def load_supplement(pdf):
    calibration = {}
    for number, delay, group, error, *_ in pdf_rows(pdf, 3, 8, r"^\s*\d+\s+[\d.]+\s+(fresh|stale)\s"):
        calibration[int(number)] = dict(
            encounter=int(number), delay_s=float(delay), age_bin=group, absolute_error_s=float(error)
        )
    if set(calibration) != set(range(1, 301)):
        raise ValueError("Expected calibration encounters 1 through 300 in the supplement")

    complete = set()
    for row in pdf_rows(pdf, 2, 2, r"^\s*trial_\d+_lap_\d+\s"):
        if len(row) == 16:
            complete.add(row[0])

    model = {}
    for row in pdf_rows(pdf, 9, 11, r"^\s*(Fixed|Pooled|Age-aware)\s+trial_\d+_lap_\d+\s"):
        policy, trial = row[:2]
        model[policy, trial] = dict(
            actuation_delay_s=float(row[5]),
            signed_error_s=float(row[7]),
            separation_noise_m=float(row[8]),
        )
    return list(calibration.values()), complete, model


def load_timing(path):
    timing = {}
    packet_count = 0
    with ZipFile(path) as archive:
        for run in RUNS:
            stem = f"roundabout_trials_05_06_07_08_10/trial_{run}/logs"
            with archive.open(f"{stem}/trial_{run}.jsonl") as stream:
                packets = sorted(map(json.loads, stream), key=lambda p: p["received_monotonic_ns"])
            packet_count += len(packets)
            with archive.open(f"{stem}/shadow_trial_{run}.jsonl") as stream:
                events = [row for row in map(json.loads, stream) if row["event"] == "shadow_would_enter"]
            if len(events) != 10:
                raise ValueError(f"Expected ten marked passes for run {run}")
            for event in events:
                trial = event["trial_id"]
                mark = event["entrance_passed_monotonic_ns"]
                packet = next((p for p in packets if p["received_monotonic_ns"] >= mark), None)
                if packet is None or packet["received_monotonic_ns"] != event["receiver_log_received_monotonic_ns"]:
                    raise ValueError(f"{trial}: archived event does not match the first packet after the marker")
                state = packet["state"]
                if (state["session_id"], state["sequence"], state["simulated_latency_ns"]) != (
                    event["session_id"], event["sequence"], event["simulated_latency_ns"]
                ):
                    raise ValueError(f"{trial}: archived event and packet metadata disagree")
                if trial in timing:
                    raise ValueError(f"Duplicate marked pass: {trial}")
                timing[trial] = dict(
                    pass_to_receipt_s=(packet["received_monotonic_ns"] - mark) / 1e9,
                    added_delay_s=state["simulated_latency_ns"] / 1e9,
                )
    return timing, packet_count


def quantile(errors):
    rank = math.ceil((len(errors) + 1) * (1 - ALPHA))
    if rank > len(errors):
        raise ValueError("Too few calibration errors for a finite conformal margin")
    return sorted(errors)[rank - 1]


def summarize(policy_rows):
    return dict(
        passes=len(policy_rows),
        mean_advisory_s=mean(row["advisory_s"] for row in policy_rows),
        mean_advisory_by_age_s={
            group: mean(row["advisory_s"] for row in policy_rows if row["age_bin"] == group)
            for group in ("fresh", "stale")
        },
        signed_error_coverage={
            group: dict(
                cases=len(group_rows),
                covered=sum(abs(row["signed_error_s"]) <= row["margin_s"] for row in group_rows),
            )
            for group in ("fresh", "stale")
            if (group_rows := [row for row in policy_rows if row["age_bin"] == group and row["complete_timing"]])
        },
        mean_modeled_time_to_motion_s=mean(row["modeled_time_to_motion_s"] for row in policy_rows),
        max_modeled_time_to_motion_s=max(row["modeled_time_to_motion_s"] for row in policy_rows),
        mean_modeled_separation_m=mean(row["modeled_separation_m"] for row in policy_rows),
        min_modeled_separation_m=min(row["modeled_separation_m"] for row in policy_rows),
        **{key: sum(row[key] for row in policy_rows) for key in (
            "near_conflict_flag", "stop_flag", "collision_flag", "modeled_attempts"
        )},
    )


def replay(timing, calibration, complete, model, packet_count):
    if len(timing) != 50 or len(complete) != 45 or not complete <= timing.keys():
        raise ValueError("Expected 50 matched passes, including 45 complete timing records")
    if set(model) != {(policy, trial) for policy in POLICIES for trial in timing}:
        raise ValueError("Expected one separation-model input per policy and matched pass")
    errors = {
        group: [row["absolute_error_s"] for row in calibration if row["age_bin"] == group]
        for group in ("fresh", "stale")
    }
    pooled = quantile(errors["fresh"] + errors["stale"])
    margins = {
        "Fixed": dict.fromkeys(errors, 0.30),
        "Pooled": dict.fromkeys(errors, pooled),
        "Age-aware": {group: quantile(values) for group, values in errors.items()},
    }

    rows = []
    policies = {}
    for policy, by_age in margins.items():
        policy_rows = []
        for trial, inputs in timing.items():
            group = age_bin(inputs["added_delay_s"])
            margin = by_age[group]
            advisory = inputs["pass_to_receipt_s"] + inputs["added_delay_s"] + margin
            modeled = model[policy, trial]
            separation = 0.90 * (0.15 + margin + modeled["signed_error_s"]) + modeled["separation_noise_m"]
            policy_rows.append(dict(
                policy=policy, trial_id=trial, **inputs, **modeled,
                age_bin=group, complete_timing=trial in complete, margin_s=margin, advisory_s=advisory,
                modeled_time_to_motion_s=advisory + modeled["actuation_delay_s"],
                modeled_separation_m=separation, near_conflict_flag=int(separation < 0.20),
                stop_flag=int(separation < 0.10), collision_flag=int(separation <= 0),
                modeled_attempts=1 + int(separation < 0.10),
            ))
        rows.extend(policy_rows)
        policies[policy] = dict(
            margin_s=by_age,
            calibration_coverage={
                group: dict(cases=len(values), covered=sum(error <= by_age[group] for error in values))
                for group, values in errors.items()
            },
            **summarize(policy_rows),
        )
    delay_spread = {}
    for key in ("pass_to_receipt_s", "added_delay_s"):
        values = [row[key] for row in timing.values()]
        delay_spread[key] = dict(mean=mean(values), sd=stdev(values), min=min(values), max=max(values))
    return rows, dict(
        calibration_cases=len(calibration), matched_passes=len(timing), received_packets=packet_count,
        complete_timing_records=len(complete), alpha=ALPHA, age_cutoff_s=AGE_CUTOFF_S,
        delay_spread_s=delay_spread, policies=policies,
    )


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--supplement-pdf", type=Path, required=True)
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    calibration, complete, model = load_supplement(args.supplement_pdf)
    timing, packet_count = load_timing(args.archive)
    rows, summary = replay(timing, calibration, complete, model, packet_count)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_csv(args.output_dir / "calibration_cases.csv", calibration)
    write_csv(args.output_dir / "replayed_decisions.csv", rows)
    (args.output_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")


if __name__ == "__main__":
    main()
