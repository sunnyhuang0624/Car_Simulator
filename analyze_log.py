#!/usr/bin/env python3
"""Summarize and compare car_sim run logs (the CSV written by isaac/road_sim.py --log).

  python analyze_log.py results/run_traffic.csv
  python analyze_log.py glossy.csv matte.csv --labels glossy matte --plot compare.png

Metrics are over engaged rows only, starting `--skip` seconds after engagement (default 20 s,
while the car is still speeding up from rest).
"""
import argparse
import csv
import math


def load(path):
  with open(path) as f:
    rows = list(csv.DictReader(f))
  out = []
  for r in rows:
    try:
      out.append({k: float(v) if v not in ("", "nan") else math.nan for k, v in r.items()})
    except ValueError:
      continue
  return out


def summarize(rows, skip=20.):
  eng = [r for r in rows if r["engaged"] > 0.5]
  if not eng:
    return {"engaged_s": 0.}
  t0, t1 = eng[0]["scenario_time"], eng[-1]["scenario_time"]
  late = [r for r in eng if r["scenario_time"] >= t0 + skip]
  lane = [abs(r["lane_offset"]) for r in late]
  gaps = [r["lead_gap"] for r in eng if not math.isnan(r["lead_gap"]) and r["lead_gap"] > 0]
  # first disengagement after engaging, if any
  first_eng = rows.index(eng[0])
  dis = next((r["scenario_time"] for r in rows[first_eng:] if r["engaged"] < 0.5), None)
  return {
    "engaged_s": t1 - t0,
    "disengaged_at": dis,
    "lane_mean": sum(lane) / len(lane) if lane else math.nan,
    "lane_max": max(lane) if lane else math.nan,
    "over_line_pct": 100. * sum(1 for x in lane if x > 1.85 - 0.9) / len(lane) if lane else math.nan,
    "heading_max": max((abs(r["heading_error_deg"]) for r in late), default=math.nan),
    "min_gap": min(gaps) if gaps else math.nan,
    "v_max": max(r["speed"] for r in eng),
    "collisions": int(sum(r["collision"] for r in rows)),
  }


def fmt(name, m):
  if not m.get("engaged_s"):
    return f"{name}: never engaged"
  dis = f"disengaged at {m['disengaged_at']:.1f} s" if m["disengaged_at"] is not None else "no disengagement"
  return (f"{name}: engaged {m['engaged_s']:.1f} s ({dis}), lane offset mean {m['lane_mean']:.2f} m / "
          f"max {m['lane_max']:.2f} m, wheels over the line {m['over_line_pct']:.0f}% of the time, "
          f"min lead gap {m['min_gap']:.1f} m, top speed {m['v_max']:.1f} m/s, collisions {m['collisions']}")


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("logs", nargs="+")
  ap.add_argument("--labels", nargs="+")
  ap.add_argument("--skip", type=float, default=20.)
  ap.add_argument("--plot", help="save lane offset / speed / lead gap vs time (png)")
  ap.add_argument("--tmax", type=float, default=None, help="plot up to this scenario time")
  a = ap.parse_args()
  labels = a.labels or a.logs
  data = [load(p) for p in a.logs]
  for name, rows in zip(labels, data):
    print(fmt(name, summarize(rows, a.skip)))

  if a.plot:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 13})
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True)
    for name, rows in zip(labels, data):
      eng = [r for r in rows if r["engaged"] > 0.5 and (a.tmax is None or r["scenario_time"] <= a.tmax)]
      t = [r["scenario_time"] for r in eng]
      axes[0].plot(t, [r["lane_offset"] for r in eng], label=name)
      axes[1].plot(t, [r["speed"] for r in eng], label=name)
      axes[2].plot(t, [r["lead_gap"] for r in eng], label=name)
    for y in (0.95, -0.95):  # tyre on the lane line (half lane 1.85 m minus half car 0.9 m)
      axes[0].axhline(y, color="0.6", ls="--", lw=1)
    axes[0].set_ylabel("lane offset (m)")
    axes[1].set_ylabel("speed (m/s)")
    axes[2].set_ylabel("lead gap (m)")
    axes[2].set_xlabel("scenario time (s)")
    axes[0].legend(loc="upper left", fontsize=11)
    fig.tight_layout()
    fig.savefig(a.plot, dpi=120)
    print(f"plot: {a.plot}")


if __name__ == "__main__":
  main()
