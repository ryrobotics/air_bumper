#!/usr/bin/env python3
"""Check recorded runs against the checks A-E listed in docker/REPLICATION_LOG.md."""
import json
import math
import os
import re
import sys

GLASS = {"glass door 1 (y=-3)": -3.0, "glass door 2 (y=-13)": -13.0}


def load(folder):
    with open(os.path.join(folder, "run.jsonl"), encoding="utf-8") as handle:
        return [json.loads(line) for line in handle]


def of(rows, kind):
    return [r for r in rows if r["kind"] == kind]


def summary(name, rows):
    start = of(rows, "command")
    t0 = start[0]["t"] if start else rows[0]["t"]
    flown = [r for r in of(rows, "pose") if r["t"] >= t0]
    end = of(rows, "end")[0]
    peak = max((max(abs(r["acc"][0]), abs(r["acc"][1])) for r in of(rows, "imu") if r["t"] >= t0 + 5), default=0)
    print(f"[demo] {name}: end = {end['why']} after {end['t'] - t0:.1f} s sim, "
          f"{of(rows, 'wall')[0]['seconds']:.0f} s wall")
    print(f"[demo]   final position (Gazebo) {flown[-1]['truth'][:3]}, lowest y {min(r['truth'][1] for r in flown):.2f}, "
          f"peak |ax|,|ay| seen in mavros/imu/data {peak:.1f} m/s2")
    imu = [r["t"] for r in of(rows, "imu") if r["t"] >= t0]
    print(f"[demo]   mavros/imu/data at {(len(imu) - 1) / (imu[-1] - imu[0]):.0f} Hz of simulation time")
    for r in of(rows, "waypoint"):
        print(f"[demo]   WP{r['index']} reached at {r['t'] - t0:.1f} s, Gazebo position {r['truth'][:3]}")
    late = [r for r in flown if r["t"] > t0 + 10]
    return t0, end, min((r["truth"][2] for r in late), default=0), min((r["truth"][3] for r in late), default=0)


def framework(folder, grad):
    rows = load(folder)
    t0, _, low, up = summary(os.path.basename(folder), rows)
    crashes, reacts = of(rows, "crash"), of(rows, "react")
    first = {}
    for r in crashes:
        ax, ay, az = r["point"]
        phi, theta = math.degrees(math.atan2(ay, ax)), math.degrees(math.acos(az / math.hypot(ax, ay, az)))
        where = next((k for k, y in GLASS.items() if abs(r["truth"][1] - y) < 1.2), "elsewhere")
        first.setdefault(where, phi)
        print(f"[demo]   detection at {r['t'] - t0:.1f} s, {where}, x {r['truth'][0]:.2f} y {r['truth'][1]:.2f}: "
              f"intensity {math.hypot(ax, ay, az):.1f} m/s2, phi {phi:.1f} deg, theta {theta:.1f} deg")
    # displacement as air_bumper_node prints it: target minus its own current position
    with open(os.path.join(folder, "air_bumper.log"), encoding="utf-8", errors="replace") as handle:
        printed = re.findall(r"React Pose x:(\S+), y:(\S+), z:(\S+)", handle.read())
    moves = []
    for r, text in zip(reacts, printed):
        dx, dy, dz = (float(v) for v in text)
        moves.append(math.hypot(dx, dy))
        after = [p["truth"][1] - r["truth"][1] for p in of(rows, "pose") if r["t"] + 2 < p["t"] < r["t"] + 3]
        print(f"[demo]   reaction at {r['t'] - t0:.1f} s: dx {dx:+.2f} dy {dy:+.2f} dz {dz:+.2f}, xy {moves[-1]:.3f} m; "
              f"moved in y after 2-3 s: {sum(after) / max(len(after), 1):+.2f} m")
    print(f"[demo]   after take-off: lowest z {low:.2f} m, largest tilt {math.degrees(math.acos(max(-1, min(1, up)))):.0f} deg")
    ok = {
        "B waypoints 1-3 reached": len(of(rows, "waypoint")) == 3,
        "C both glass doors detected, first azimuth within 30 deg of -90": all(
            k in first and abs(first[k] + 90) <= 30 for k in GLASS),
        "D reaction 0.46 +/- 0.01 m, no crash": len(moves) == len(reacts) > 0 and (grad or all(abs(m - 0.46) <= 0.01 for m in moves))
        and low > 0.3 and up > 0.5,
    }
    with open(os.path.join(folder, "lidar_stats.json"), encoding="utf-8") as handle:
        stats = json.load(handle)
    print(f"[demo]   LiDAR before the first hit: {stats}")
    ok["E LiDAR sees the frame, not the glass"] = stats["frame_points"] > 0 and stats["glass_points"] == 0
    return ok


def main():
    checks = {}
    for folder in sys.argv[1:]:
        part = os.path.basename(folder)
        if part == "baseline":
            rows = load(folder)
            summary(part, rows)
            checks["baseline: A WP1 not reached"] = not of(rows, "waypoint") and bool(of(rows, "command"))
        else:
            checks.update({f"{part}: {k}": v for k, v in framework(folder, part == "grad").items()})
    for name, good in checks.items():
        print(f"[demo] {'ok  ' if good else 'FAIL'} {name}")
    passed = all(checks.values())
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'} ({sum(checks.values())}/{len(checks)} checks)")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
