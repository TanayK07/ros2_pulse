#!/usr/bin/env python3
"""CPU cost of one topic_state_monitor (and of the probe) from the runs of run_blocks.sh.

    analyze.py <dir with one sub-directory per job>

Every effect is a difference within one block on one runner; the mean and its standard error are
over all blocks.
"""
import glob
import json
import math
import os
import statistics
import sys

PROCS = {  # name: what identifies its command line
    "pointcloud_container": ("__node:=pointcloud_container ", "__ns:=/ "),
    "state_monitor container": ("__node:=container ", "__ns:=/system/component_state_monitor "),
}
TOPIC = "/perception/obstacle_segmentation/pointcloud"


def load(run):
    a, b = (json.load(open(f"{run}/{f}.json")) for f in ("before", "after"))
    out = {"all processes": (b["busy"] - a["busy"]) / 100,
           "busy_pct": 100 * (b["busy"] - a["busy"]) / (b["busy"] - a["busy"] + b["idle"] - a["idle"])}
    for name, keys in PROCS.items():
        pids = [p for p, v in b["procs"].items() if all(k in v["cmd"] + " " for k in keys)]
        if len(pids) != 1 or pids[0] not in a["procs"]:
            raise ValueError(f"{run}: {name}: pids {pids}")
        out[name] = (b["procs"][pids[0]]["run_ns"] - a["procs"][pids[0]]["run_ns"]) / 1e9
        out[name + " ticks"] = (b["procs"][pids[0]]["ticks"] - a["procs"][pids[0]]["ticks"]) / 100
    counts = {"pub_inter": 0, "pub_intra": 0, "recv_inter": 0}
    for log in glob.glob(f"{run}/pulse/*.log"):
        for line in open(log):
            w = json.loads(line)
            for t in w["topics"]:
                if t["topic"] == TOPIC:
                    for k in counts:
                        counts[k] += t.get(k + "_hz", 0) * w["window_s"]
    out["counts"] = {k: round(v) for k, v in counts.items()}
    # with the probe on, the counts have to agree with the condition
    meta = json.load(open(f"{run}/meta.json"))
    if meta["probe"] and (out["counts"]["recv_inter"] > 0) != bool(meta["monitor"]):
        raise ValueError(f"{run}: monitor={meta['monitor']} but {out['counts']} on {TOPIC}")
    out["died"] = sorted({l.split("[ERROR] [")[1].split("]")[0] for l in open(f"{run}/launch.log")
                          if "process has died" in l})
    return out


def mean_sem(xs):
    return statistics.mean(xs), statistics.stdev(xs) / math.sqrt(len(xs)) if len(xs) > 1 else math.nan


def main():
    blocks = {}
    for run in sorted(glob.glob(f"{sys.argv[1]}/*/b?_m?_p?")):
        job, name = run.split("/")[-2:]
        block, m, p = name.split("_")
        try:
            blocks.setdefault((job, block), {})[(int(m[1]), int(p[1]))] = load(run)
        except (OSError, ValueError, KeyError) as exc:
            print(f"left out: {exc}")
    full = {k: v for k, v in blocks.items() if len(v) == 4}
    print(f"{len(full)} complete blocks of {len(blocks)}\n")
    names = [*PROCS, "all processes"]
    print("CPU seconds per playback, mean over the blocks")
    print(f"{'monitor probe':16}" + "".join(f"{n:>26}" for n in names) + f"{'runner busy':>14}")
    for c in ((0, 0), (1, 0), (0, 1), (1, 1)):
        print(f"{c[0]:>7} {c[1]:>5}   " + "".join(
            f"{statistics.mean(b[c][n] for b in full.values()):>26.3f}" for n in names)
            + f"{statistics.mean(b[c]['busy_pct'] for b in full.values()):>13.0f}%")
    clouds = [b[(1, 1)]["counts"]["recv_inter"] for b in full.values()]
    print(f"\nclouds the monitor received per playback: {min(clouds)} to {max(clouds)}")
    for c in ((0, 1), (1, 1)):
        print(f"monitor {c[0]}: published inter/intra per playback: "
              f"{statistics.mean(b[c]['counts']['pub_inter'] for b in full.values()):.0f} / "
              f"{statistics.mean(b[c]['counts']['pub_intra'] for b in full.values()):.0f}")
    n = statistics.mean(clouds)
    for title, pairs in (
            ("the monitor, without the probe", [((1, 0), (0, 0))]),
            ("the monitor, with the probe", [((1, 1), (0, 1))]),
            ("the monitor, both", [((1, 0), (0, 0)), ((1, 1), (0, 1))]),
            ("the probe, both", [((0, 1), (0, 0)), ((1, 1), (1, 0))])):
        print(f"\ncost of {title}")
        for name in [*names, *(n + " ticks" for n in PROCS)]:
            d = [statistics.mean(b[x][name] - b[y][name] for x, y in pairs) for b in full.values()]
            m, s = mean_sem(d)
            base = statistics.mean(b[y][name] for b in full.values() for _, y in pairs)
            print(f"  {name:32} {m:+8.3f} +/- {s:.3f} s   {1000 * m / n:+7.2f} ms per cloud   {100 * m / base:+6.1f} %")
    died = {}
    for k, b in blocks.items():
        for c, r in b.items():
            for d in r["died"]:
                died.setdefault(d, {}).setdefault(f"m{c[0]}p{c[1]}", 0)
                died[d][f"m{c[0]}p{c[1]}"] += 1
    print("\nprocesses that died, runs per condition:", json.dumps(died))
    for f in glob.glob(f"{sys.argv[1]}/*/size/cloud_size.txt"):
        rows = [l.split() for l in open(f) if len(l.split()) == 4 and l[0].isdigit()]
        if rows:
            print(f"cloud size: {len(rows)} clouds, median {int(rows[-1][3]) / 1e6:.2f} MB, "
                  f"max {max(int(r[2]) for r in rows) / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
