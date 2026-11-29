# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# ROS_TOPIC_STATS_OUTPUT_DIR (0.9.3): with ROS_TOPIC_STATS_OUTPUT_FILE unset, the probe writes
# <dir>/topic_freq.<pid>.log, so a launcher can give each stack a directory of its own without
# pointing TMPDIR there. An explicit OUTPUT_FILE still wins, and a relative OUTPUT_DIR is ignored
# (as a relative TMPDIR is) with one line on stderr.

import os
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import probe_harness as ph  # noqa: E402  # pyright: ignore[reportMissingImports]


def _run(env_extra, run_s=3.0, cwd=None):
    """Run one probed talker; return (pid, stderr). OUTPUT_FILE is unset unless given."""
    so, node = ph.probe_paths()
    env = dict(os.environ)
    env.pop("ROS_TOPIC_STATS_OUTPUT_FILE", None)
    env.pop("ROS_TOPIC_STATS_OUTPUT_DIR", None)
    env["LD_PRELOAD"] = so
    env["ROS_TOPIC_STATISTICS_PUBLISH_PERIOD"] = "1.0"
    env.update(env_extra)
    p = subprocess.Popen([node, "talker"], env=env, cwd=cwd,
                         stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    try:
        time.sleep(run_s)
    finally:
        p.terminate()
        try:
            _, err = p.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()
            _, err = p.communicate()
    return p.pid, err


def test_output_dir_holds_the_per_process_log():
    with tempfile.TemporaryDirectory() as out, tempfile.TemporaryDirectory() as tmp:
        pid, err = _run({"ROS_TOPIC_STATS_OUTPUT_DIR": out + "/", "TMPDIR": tmp})
        log = os.path.join(out, f"topic_freq.{pid}.log")
        assert os.path.exists(log), f"no {log}; dir has {os.listdir(out)}\n{err}"
        assert "TOPIC" in open(log).read()
        assert os.listdir(tmp) == [], f"probe wrote under TMPDIR too: {os.listdir(tmp)}"
        assert f"out={log}" in err, err


def test_output_file_wins_over_output_dir():
    with tempfile.TemporaryDirectory() as out, tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "shared.log")
        _run({"ROS_TOPIC_STATS_OUTPUT_DIR": out, "ROS_TOPIC_STATS_OUTPUT_FILE": path})
        assert os.path.exists(path)
        assert os.listdir(out) == []


def test_relative_output_dir_is_ignored_with_a_warning():
    with tempfile.TemporaryDirectory() as cwd, tempfile.TemporaryDirectory() as tmp:
        os.mkdir(os.path.join(cwd, "runs"))
        pid, err = _run({"ROS_TOPIC_STATS_OUTPUT_DIR": "runs", "TMPDIR": tmp}, cwd=cwd)
        assert os.path.exists(os.path.join(tmp, f"topic_freq.{pid}.log")), (
            f"tmp has {os.listdir(tmp)}\n{err}")
        assert os.listdir(os.path.join(cwd, "runs")) == []
        assert err.count("ROS_TOPIC_STATS_OUTPUT_DIR 'runs' is not an absolute path") == 1, err
