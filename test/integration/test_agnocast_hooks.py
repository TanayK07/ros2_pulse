# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# agnocast hooks end to end through the BUILT probe, without agnocast itself. agnocast needs its
# kernel module to move a single message, which a CI runner cannot load, but what the probe sees
# of agnocast is only libagnocast's calls into the ros_trace_agnocast_* functions. A child
# process loads the probe library and makes exactly the calls agnocast 2.x makes (same
# signatures, same id shapes): node init, publisher and subscription init, then per message a
# publish, a create_callable for the callback subscription and a take for the take
# subscription, with the re-takes and empty takes TakeSubscription produces. The probe writes
# its one exit window as jsonl, which must carry the exact counts under the agnocast keys.
#
# Whether libagnocast.so really reaches these symbols through its PLT is a property of the
# shipped deb, checked separately by .github/workflows/agnocast.yml.

import json
import os
import subprocess
import sys
import tempfile
import textwrap

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import probe_harness as ph  # noqa: E402  # pyright: ignore[reportMissingImports]

N = 100
PID = 4242

CHILD = textwrap.dedent(f"""
    import ctypes, sys, time
    from ctypes import c_void_p, c_char_p, c_size_t, c_int64, c_uint64
    lib = ctypes.CDLL(sys.argv[1])
    def sig(name, *args):
        f = getattr(lib, name)
        f.argtypes = list(args)
        f.restype = None
        return f
    node_init = sig("ros_trace_agnocast_node_init", c_void_p, c_char_p, c_char_p)
    pub_init = sig("ros_trace_agnocast_publisher_init", c_void_p, c_void_p, c_char_p, c_size_t)
    sub_init = sig("ros_trace_agnocast_subscription_init", c_void_p, c_void_p, c_void_p,
                   c_void_p, c_char_p, c_char_p, c_size_t, c_uint64)
    publish = sig("ros_trace_agnocast_publish", c_void_p, c_int64)
    callable_ = sig("ros_trace_agnocast_create_callable", c_void_p, c_int64, c_uint64)
    take = sig("ros_trace_agnocast_take", c_void_p, c_void_p, c_int64)

    NODE, PUB, CB_SUB, TAKE_SUB = 0x1000, 0x2000, 0x3000, 0x4000
    CB_ID = ({PID} << 32) | 1
    node_init(NODE, b"lidar", b"/sensing")
    pub_init(PUB, NODE, b"/points", 5)
    sub_init(CB_SUB, NODE, 0x9000, 0x9100, b"cb", b"/points", 5, CB_ID)
    sub_init(TAKE_SUB, NODE, 0x9200, 0x9100, b"dummy_take/scan", b"/scan", 1, 0)
    for i in range({N}):
        publish(PUB, i)
        callable_(0x7000 + i, i, CB_ID)
        take(TAKE_SUB, 0x6000 + i, i)
        take(TAKE_SUB, 0x6000 + i, i)  # take(allow_same_message=true): same entry again
        take(TAKE_SUB, None, 0)        # nothing to take
    callable_(0x8000, 0, ({PID} << 32) | 99)  # an id no subscription_init named
    time.sleep(1.0)  # a window long enough that hz * window_s recovers the counts
""")


def _counts(rec, topic):
    for t in rec["topics"]:
        if t["topic"] == topic:
            return t
    return None


def test_agnocast_hooks_count_through_the_probe():
    so, _ = ph.probe_paths()
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "stats.jsonl")
        env = dict(os.environ)
        env.pop("LD_PRELOAD", None)
        env.update({"ROS_TOPIC_STATS_OUTPUT_FILE": out, "ROS_TOPIC_STATS_FORMAT": "jsonl",
                    "ROS_TOPIC_STATISTICS_PUBLISH_PERIOD": "60"})
        subprocess.run([sys.executable, "-c", CHILD, so], env=env, check=True, timeout=30)
        with open(out) as f:
            recs = [json.loads(line) for line in f if line.strip()]
    assert len(recs) == 1, recs  # one exit window
    rec = recs[0]
    w = rec["window_s"]
    assert w >= 0.9, rec

    pts = _counts(rec, "/points")
    assert pts is not None, rec
    assert round(pts["pub_inter_hz"] * w) == N, pts
    assert round(pts["pub_agnocast_hz"] * w) == N, pts
    assert round(pts["recv_inter_hz"] * w) == N, pts
    assert round(pts["recv_agnocast_hz"] * w) == N, pts
    assert pts["recv_endpoint_seen"] is True

    scan = _counts(rec, "/scan")
    assert scan is not None, rec
    assert round(scan["recv_agnocast_hz"] * w) == N, scan  # re-takes and empty takes excluded
    assert "pub_inter_hz" not in scan

    assert "/sensing/lidar" in rec["nodes"], rec
    nodes = {e["node"] for e in rec["endpoints"]}
    assert nodes == {"/sensing/lidar"}, rec["endpoints"]
    for e in rec["endpoints"]:
        assert round(e["agnocast_hz"] * w) == N, e


# The ros-jazzy-agnocastlib 2.3.4 shape: the inits (and takes) come from the user's binary and
# reach the probe, but libagnocast.so never calls its publish / create_callable tracepoints. The
# publisher and the callback subscription must then stay out of the output entirely: bound, they
# would read as live topics at 0 Hz and fire every rate rule and node rule on them.
CHILD_UNPROVEN = textwrap.dedent(f"""
    import ctypes, sys, time
    from ctypes import c_void_p, c_char_p, c_size_t, c_int64, c_uint64
    lib = ctypes.CDLL(sys.argv[1])
    def sig(name, *args):
        f = getattr(lib, name)
        f.argtypes = list(args)
        f.restype = None
        return f
    node_init = sig("ros_trace_agnocast_node_init", c_void_p, c_char_p, c_char_p)
    pub_init = sig("ros_trace_agnocast_publisher_init", c_void_p, c_void_p, c_char_p, c_size_t)
    sub_init = sig("ros_trace_agnocast_subscription_init", c_void_p, c_void_p, c_void_p,
                   c_void_p, c_char_p, c_char_p, c_size_t, c_uint64)
    take = sig("ros_trace_agnocast_take", c_void_p, c_void_p, c_int64)

    NODE, PUB, CB_SUB, TAKE_SUB = 0x1000, 0x2000, 0x3000, 0x4000
    node_init(NODE, b"lidar", b"/sensing")
    node_init(0x1100, b"fusion", b"/perception")
    pub_init(PUB, NODE, b"/points", 5)
    sub_init(CB_SUB, NODE, 0x9000, 0x9100, b"cb", b"/objects", 5, ({PID} << 32) | 1)
    sub_init(TAKE_SUB, 0x1100, 0x9200, 0x9100, b"dummy_take/scan", b"/scan", 1, 0)
    for i in range({N}):
        take(TAKE_SUB, 0x6000 + i, i)  # the take path is reachable on every distro
    time.sleep(1.3)  # several 0.3 s windows: the first and the exit one are never judged
""")


def test_unreachable_publish_and_callable_hooks_report_nothing(tmp_path):
    so, _ = ph.probe_paths()
    spec = tmp_path / "spec.yaml"
    spec.write_text("topics:\n"
                    "  /points:  {min_hz: 9, side: pub}\n"
                    "  /objects: {min_hz: 9}\n"
                    "nodes: [/sensing/lidar]\n")
    out = tmp_path / "stats.jsonl"
    env = dict(os.environ)
    env.pop("LD_PRELOAD", None)
    env.update({"ROS_TOPIC_STATS_OUTPUT_FILE": str(out), "ROS_TOPIC_STATS_FORMAT": "jsonl",
                "ROS_TOPIC_STATISTICS_PUBLISH_PERIOD": "0.3",
                "ROS_TOPIC_STATS_EXPECTED": str(spec)})
    subprocess.run([sys.executable, "-c", CHILD_UNPROVEN, so], env=env, check=True, timeout=30)
    recs = [json.loads(line) for line in out.read_text().splitlines() if line.strip()]
    judged = [r for r in recs if not r.get("partial")]
    assert len(judged) >= 2, recs  # windows the spec was actually evaluated on
    taken = 0
    for rec in recs:
        assert rec["warns"] == [], rec
        assert _counts(rec, "/points") is None, rec
        assert _counts(rec, "/objects") is None, rec
        assert {e["topic"] for e in rec["endpoints"]} <= {"/scan"}, rec["endpoints"]
        scan = _counts(rec, "/scan")
        if scan is not None and "recv_agnocast_hz" in scan:
            taken += round(scan["recv_agnocast_hz"] * rec["window_s"])
    assert taken == N, recs


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
