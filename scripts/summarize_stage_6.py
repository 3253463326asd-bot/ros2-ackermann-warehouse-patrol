#!/usr/bin/env python3
"""Build comparison CSV and plots from explicitly selected raw Fortress runs."""
import argparse
import csv
import json
import math
import os
from pathlib import Path

from validate_stage_3 import ground_truth


def read(path):
    return json.loads((path / "summary.json").read_text())


def make_plots(args, suite, left, right):
    os.environ.setdefault("MPLCONFIGDIR", str(args.output / "mpl"))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.grid": True, "grid.alpha": .25, "axes.axisbelow": True})
    fig, (tracks, clearances, speed) = plt.subplots(1, 3, figsize=(13.3, 4.7))
    fig.suptitle("Ackermann Fortress 6.18.0   |   Verified experiment results",
                 fontsize=16, fontweight="bold", ha="left", x=.04)
    for path, report, label, color in [(args.left, left, "Left detour", "#21695e"),
                                       (args.right, right, "Right detour", "#ac572f")]:
        world = ground_truth(path)
        tracks.plot([p[1] for p in world], [p[2] for p in world], label=label, lw=2, color=color)
        fx, fy, radius = report["fixture_xy_radius_m"]
        tracks.add_patch(Circle((fx, fy), radius, edgecolor=color, facecolor="none", lw=1.7))
        target = report["target_map_xy_yaw"]
        tracks.plot(target[0], target[1], marker="x", color=color, ms=7)
    tracks.set(xlabel="World X (m)", ylabel="World Y (m)", title="Nav2 detours")
    tracks.set_aspect("equal", adjustable="box")
    tracks.set_ylim(-1.02,1.02)
    tracks.legend(loc="upper left", frameon=False, fontsize=8)

    ids = ["front_r1", "front_r2", "front_r3", "direct_control",
           "noise", "fixed_delay", "packet_loss", "lateral_wrench"]
    labels = ["CBF #1", "CBF #2", "CBF #3", "Direct", "Noise", "Delay", "Loss", "Wrench"]
    values = [suite[i]["minimum_conservative_clearance_m"] for i in ids]
    clearances.barh(labels, values, color=["#ac572f" if i == "direct_control" else "#365b85" for i in ids])
    clearances.axvline(0, color="#24384b", lw=1)
    clearances.set(xlabel="Conservative clearance (m)", title="Same rigid cylinder")
    clearances.invert_yaxis()

    for tag, label, color in [("front_r1", "CBF-QP", "#365b85"),
                              ("direct_control", "Direct", "#ac572f")]:
        with (args.matrix / tag / "ros_feedback.csv").open() as f:
            data = list(csv.DictReader(f))
        speed.plot([float(p["sim_s"]) for p in data], [float(p["speed_mps"]) for p in data],
                   label=label, color=color, lw=1.6)
    speed.set(xlabel="Simulation time (s)", ylabel="Rear-axle speed (m/s)",
              title="Actual speed feedback")
    speed.legend(frameon=False, loc="upper right")
    fig.text(.04, .015, "Disks and paths belong to separate mirrored runs. Clearance uses a conservative vehicle envelope.",
             fontsize=9, color="#4a5d70")
    fig.tight_layout(rect=(.015,.07,.99,.90), w_pad=2.3)
    with (args.output / "stage6_experiments.png").open("xb") as f:
        fig.savefig(f, dpi=170, format="png")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    for field in ("matrix", "wrench", "left", "right", "crossing", "output"):
        ap.add_argument("--" + field, type=Path, required=True)
    args = ap.parse_args()
    matrix = read(args.matrix)
    matrix.update(read(args.wrench))
    left, right, crossing = read(args.left), read(args.right), read(args.crossing)["crossing"]
    def proof_pass():
        return (all(v["pass"] for v in matrix.values()) and
                all(v["pass"] for v in (left, right, crossing)))
    args.output.mkdir()
    package = {"static_and_faults": matrix, "left_detour": left, "right_detour": right,
               "crossing": crossing,
               "evidence": {name: str(getattr(args, name).resolve()) for name in
                            ("matrix", "wrench", "left", "right", "crossing")},
               "pass": proof_pass()}
    with (args.output / "summary.json").open("x") as f:
        json.dump(package, f, indent=2)
    with (args.output / "comparison.csv").open("x", newline="") as f:
        w = csv.writer(f)
        w.writerow(("case", "conservative_clearance_m", "contact_messages",
                    "peak_speed_mps", "final_speed_mps", "max_steer_rad", "pass"))
        for name, item in matrix.items():
            if name != "repeatability":
                w.writerow((name, item["minimum_conservative_clearance_m"],
                            item["fixture_contact_messages"], item["max_measured_speed_mps"],
                            item["final_measured_speed_mps"], item["max_abs_filtered_steering_rad"],
                            item["pass"]))
    make_plots(args, matrix, left, right)
    return 0 if package["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

