# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# Serialized takes, end to end. On Humble, rclcpp's GenericSubscription (rosbag2 recording,
# create_generic_subscription) fires no rclcpp init tracepoint and no callback_start, and the rmw
# fires no rmw_take inside a serialized take, so before the rcl_take_serialized_message wrapper a
# `ros2 bag record` process had no RECV line at all. On Jazzy+ both hooks already counted it, and
# the wrapper must not count it again. Every case here asserts the receive rate is the talker's
# rate (50 Hz): missing reads as no line, a double count as ~100 Hz.
#  - generic_listener: create_generic_subscription in a C++ node.
#  - serialized_listener: a typed rclcpp subscription with a SerializedMessage callback
#    (callback_start fires on every distro, so this pins "not doubled").
#  - rclpy raw=True subscription: RECV total equals the listener's own callback count.
#  - ros2 bag record: the real recorder, skipped when rosbag2 is not installed.

import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import probe_harness as ph  # noqa: E402  # pyright: ignore[reportMissingImports]

TOPIC = "/chatter"

PY_RAW_LISTENER = r"""
import sys, time
import rclpy
from std_msgs.msg import String
topic, dur, count_file = sys.argv[1], float(sys.argv[2]), sys.argv[3]
rclpy.init()
node = rclpy.create_node("py_raw_listener")
got = [0]
def cb(_msg):
    got[0] += 1
node.create_subscription(String, topic, cb, 10, raw=True)
end = time.time() + dur
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)
with open(count_file, "w") as f:
    f.write(str(got[0]))
node.destroy_node()
rclpy.shutdown()
"""


def _recv_total(text, topic):
    """Sum of hz * window_s over every window's RECV inter for topic (the exact count)."""
    total = 0.0
    for w in ph.parse_windows(text):
        pair = w["recv"].get(topic)
        if pair is not None:
            total += pair[0] * w["window_s"]
    return total


def _assert_once(text, note):
    # rel_tol 0.3 around 50 Hz: [35, 65]. A missing count fails on "never reported", a doubled
    # one (take + callback, ~100 Hz) on the upper bound.
    ph.assert_rate_within(text, TOPIC, ph.KNOWN_RATE_HZ, field="inter", rel_tol=0.30, note=note)


def _pair(listener_mode, domain):
    with tempfile.TemporaryDirectory() as d:
        _, listener = ph.run_pair(os.path.join(d, "t.log"), os.path.join(d, "l.log"),
                                  run_s=6.0, period="1.0",
                                  extra_env={"ROS_DOMAIN_ID": str(domain)},
                                  listener_mode=listener_mode)
    return listener


def test_generic_subscription_counted_once():
    _assert_once(_pair("generic_listener", 74), "(create_generic_subscription)")


def test_typed_serialized_subscription_counted_once():
    _assert_once(_pair("serialized_listener", 75), "(typed subscription, serialized callback)")


def test_rclpy_raw_subscription_counted_exactly():
    so, node = ph.probe_paths()
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "py.log")
        count_file = os.path.join(d, "count.txt")
        script = os.path.join(d, "py_raw_listener.py")
        with open(script, "w") as f:
            f.write(PY_RAW_LISTENER)
        extra = {"ROS_DOMAIN_ID": "76"}
        talker = subprocess.Popen([node, "talker"],
                                  env=ph.make_env(so, os.path.join(d, "t.log"), "1.0", extra))
        try:
            subprocess.run([sys.executable, script, TOPIC, "5.0", count_file],
                           env=ph.make_env(so, out, "1.0", extra), timeout=60, check=True)
        finally:
            talker.terminate()
            talker.wait(timeout=5)
        text = open(out).read() if os.path.exists(out) else ""
        got = int(open(count_file).read())
    assert got > 50, f"raw listener received too little to judge ({got}); log:\n{text}"
    total = _recv_total(text, TOPIC)
    # Every window is flushed (the last one at exit), so the probe total is the callback count;
    # Hz is printed with 6 decimals, allow rounding of 1.
    assert abs(total - got) <= 1.0, f"probe {total:.1f} vs callbacks {got}; log:\n{text}"


def _have_rosbag2():
    if shutil.which("ros2") is None:
        return False
    try:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix("rosbag2_py")
        get_package_prefix("ros2bag")
        return True
    except Exception:
        return False


def _record_topic_args():
    # Humble takes topics positionally only, Rolling only through --topics, Jazzy both.
    r = subprocess.run(["ros2", "bag", "record", "--help"], capture_output=True, text=True,
                       timeout=60)
    return ["--topics", TOPIC] if "--topics" in r.stdout else [TOPIC]


@pytest.mark.skipif(not _have_rosbag2(), reason="ros2 bag (rosbag2) not installed")
def test_ros2_bag_record_counted_once():
    so, node = ph.probe_paths()
    topic_args = _record_topic_args()
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "recorder.log")
        extra = {"ROS_DOMAIN_ID": "77"}
        talker = subprocess.Popen([node, "talker"],
                                  env=ph.make_env(so, os.path.join(d, "t.log"), "1.0", extra))
        rec = subprocess.Popen(["ros2", "bag", "record", "-o", os.path.join(d, "bag"),
                                *topic_args],
                               env=ph.make_env(so, out, "1.0", extra),
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            time.sleep(10.0)
        finally:
            rec.send_signal(signal.SIGINT)
            try:
                rec_out, _ = rec.communicate(timeout=20)
            except subprocess.TimeoutExpired:
                rec.kill()
                rec_out, _ = rec.communicate()
            talker.terminate()
            talker.wait(timeout=5)
        text = open(out).read() if os.path.exists(out) else ""
    _assert_once(text, f"(ros2 bag record)\n--- recorder output ---\n{rec_out}")


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
