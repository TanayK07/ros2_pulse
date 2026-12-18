# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# ros2_pulse and CARET (tier4/caret_trace) preloaded into the same processes, under a live LTTng
# session. Both are LD_PRELOAD libraries over the same ros_trace_* functions, so only the first
# one in LD_PRELOAD is called by rclcpp / rcl, and the second one sees a call only if the first
# forwards it.
#
#   libros2_pulse.so:libcaret.so   works: the probe forwards every call, CARET records the same
#                                  event types as it does alone.
#   libcaret.so:libros2_pulse.so   the probe is blind: CARET replaces the init tracepoints
#                                  (ros_trace_rcl_node_init, rcl_publisher_init,
#                                  rcl_subscription_init, ...) with its own and does not call the
#                                  next library, so the probe never learns a topic name.
#
# The second order is pinned too, because CARET's setenv_caret.bash puts libcaret.so first. If
# CARET starts forwarding those calls, test_caret_first_hides_the_topics turns red and the README
# note about the order can go.
#
# Not part of colcon test: it needs caret_trace built in the same workspace. Run by
# .github/workflows/caret.yml.

import collections
import os
import re
import subprocess
import sys
import time

import pytest
from ament_index_python.packages import get_package_prefix

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "integration"))
import probe_harness as ph  # noqa: E402  # pyright: ignore[reportMissingImports]

TOPIC = "/chatter"
RUN_S = 10.0
EVENT_RE = re.compile(r"\b(ros2(?:_caret)?:\w+):")
OUT = os.environ.get("CARET_TEST_OUT", "/tmp/caret_stacking")


def libs():
    pulse, _ = ph.probe_paths()
    caret = os.path.join(get_package_prefix("caret_trace"), "lib", "libcaret.so")
    assert os.path.exists(caret), f"libcaret.so not found: {caret}"
    return {"pulse": pulse, "caret": caret}


def lttng(*argv):
    r = subprocess.run(["lttng", *argv], capture_output=True, text=True, check=False)
    assert r.returncode == 0, f"lttng {' '.join(argv)} failed\n{r.stdout}\n{r.stderr}"


def run_pair(leg, order):
    """Talker and listener as separate processes with `order` preloaded, inside one session.

    Returns ({"talker": log, "listener": log}, Counter of event types in the trace).
    """
    d = os.path.join(OUT, leg)
    os.makedirs(d)
    _, node = ph.probe_paths()
    so = libs()
    session = f"caret_{leg}_{os.getpid()}"
    lttng("create", session, "--output", os.path.join(d, "trace"))
    try:
        lttng("enable-event", "-u", "ros2:*")
        lttng("enable-event", "-u", "ros2_caret:*")
        lttng("start")
        procs = []
        for mode in ("listener", "talker"):
            env = ph.make_env(":".join(so[k] for k in order), os.path.join(d, f"{mode}.log"))
            with open(os.path.join(d, f"{mode}.stderr"), "w", encoding="utf-8") as err:
                procs.append(subprocess.Popen([node, mode], env=env, stdout=err, stderr=err))
        time.sleep(RUN_S)
        early = [p.poll() for p in procs]
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(timeout=15)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
        assert early == [None, None], f"{leg}: a node died during the run, exit codes {early}"
        lttng("stop", session)
    finally:
        subprocess.run(["lttng", "destroy", session], capture_output=True, check=False)

    logs = {}
    for mode in ("talker", "listener"):
        path = os.path.join(d, f"{mode}.log")
        logs[mode] = ""
        if os.path.exists(path):
            with open(path, encoding="utf-8") as f:
                logs[mode] = f.read()
    r = subprocess.run(["babeltrace2", os.path.join(d, "trace")],
                       capture_output=True, text=True, check=False)
    events = collections.Counter(m.group(1) for m in map(EVENT_RE.search, r.stdout.splitlines())
                                 if m)
    with open(os.path.join(d, "events.txt"), "w", encoding="utf-8") as f:
        f.writelines(f"{n:8d} {name}\n" for name, n in sorted(events.items()))
    return logs, events


@pytest.fixture(scope="module", name="caret_alone")
def _caret_alone():
    _, events = run_pair("caret_alone", ["caret"])
    # Without these the comparison below would pass on an empty trace.
    for name in ("ros2_caret:rcl_node_init", "ros2_caret:rcl_publisher_init",
                 "ros2_caret:rcl_subscription_init", "ros2:rcl_publish", "ros2:callback_start"):
        assert events[name] > 0, f"CARET alone recorded no {name}: {dict(events)}"
    return events


@pytest.fixture(scope="module", name="pulse_first")
def _pulse_first():
    return run_pair("pulse_first", ["pulse", "caret"])


def test_pulse_first_counts(pulse_first):
    """The probe's own rates are right with CARET behind it."""
    logs, _ = pulse_first
    ph.assert_rate_within(logs["talker"], TOPIC, ph.KNOWN_RATE_HZ, field="topic", rel_tol=0.30)
    ph.assert_rate_within(logs["listener"], TOPIC, ph.KNOWN_RATE_HZ, field="inter", rel_tol=0.30)


def test_pulse_first_leaves_caret_complete(pulse_first, caret_alone):
    """CARET records every event type it records alone, and as many of the per-message ones."""
    _, events = pulse_first
    missing = sorted(set(caret_alone) - set(events))
    assert not missing, f"lost with the probe in front: {missing}\n{dict(events)}"
    for name, alone in caret_alone.items():
        if alone >= 100:
            assert events[name] == pytest.approx(alone, rel=0.30), (
                f"{name}: {events[name]} with the probe in front, {alone} alone")


def test_caret_first_hides_the_topics():
    """Documents the order that does not work; see the header."""
    logs, _ = run_pair("caret_first", ["caret", "pulse"])
    for mode, text in logs.items():
        assert TOPIC not in text, (
            f"the probe now reports {TOPIC} behind CARET ({mode}): CARET forwards its init "
            f"tracepoints, so the order note in README.md is out of date\n{text}")
