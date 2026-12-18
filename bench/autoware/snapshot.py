#!/usr/bin/env python3
"""CPU time of every process so far, as JSON on stdout.

ticks: utime + stime from /proc/<pid>/stat (10 ms units, includes threads that have exited).
run_ns: time on a cpu summed over the live threads, from /proc/<pid>/task/*/schedstat.
"""
import glob
import json

procs = {}
for stat in glob.glob("/proc/[0-9]*/stat"):
    pid = stat.split("/")[2]
    try:
        fields = open(stat).read().rsplit(") ", 1)[1].split()
        cmd = open(f"/proc/{pid}/cmdline").read().replace("\0", " ").strip()
        run_ns = sum(int(open(t).read().split()[0]) for t in glob.glob(f"/proc/{pid}/task/*/schedstat"))
    except (OSError, IndexError, ValueError):
        continue
    if cmd:
        procs[pid] = {"ticks": int(fields[11]) + int(fields[12]), "run_ns": run_ns, "cmd": cmd[:400]}
cpu = [int(x) for x in open("/proc/stat").readline().split()[1:]]
json.dump({"procs": procs, "busy": cpu[0] + cpu[1] + cpu[2] + cpu[5] + cpu[6], "idle": cpu[3] + cpu[4]}, __import__("sys").stdout)
