# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# Symbol-surface test (KNOWN_ISSUES #14): the LD_PRELOAD library's dynamic-symbol contract is
# exactly the ros_trace_* interposers plus the named rcl loaned-message, serialized-take and fini
# wrappers, nothing else may leak into every process on the robot.

import os
import re
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import probe_harness as ph  # noqa: E402  # pyright: ignore[reportMissingImports]

# The interposer contract, plus the standard linker-script symbols every .so carries. The rcl
# wrappers are listed BY NAME: a wildcard would let any future rcl_* hook in unreviewed.
RCL_WRAPPERS = ("rcl_publish_loaned_message", "rcl_take_loaned_message",
                "rcl_take_serialized_message",
                "rcl_publisher_fini", "rcl_subscription_fini", "rcl_node_fini")
ALLOWED = re.compile(r"^(ros_trace_\w+|" + "|".join(RCL_WRAPPERS)
                     + r"|_init|_fini|_edata|_end|__bss_start)$")


def test_only_interposers_exported():
    so, _ = ph.probe_paths()
    out = subprocess.check_output(["nm", "-D", "--defined-only", so], text=True)
    exported = [line.split()[-1] for line in out.splitlines() if line.strip()]
    assert exported, "nm returned nothing, wrong path?"
    leaked = [s for s in exported if not ALLOWED.match(s)]
    assert not leaked, (
        f"{len(leaked)} non-contract symbols leak from the preload library "
        f"(KNOWN_ISSUES #14), e.g.:\n  " + "\n  ".join(leaked[:10]))


def test_rcl_wrappers_exported():
    """Loan counting (rclcpp#3153 follow-up), serialized-take counting and endpoint teardown
    (PR #72) need every rcl wrapper in the dynamic table, or preload interposition silently
    never reaches them."""
    so, _ = ph.probe_paths()
    out = subprocess.check_output(["nm", "-D", "--defined-only", so], text=True)
    exported = {line.split()[-1] for line in out.splitlines() if line.strip()}
    missing = [s for s in RCL_WRAPPERS if s not in exported]
    assert not missing, f"rcl wrappers not exported: {missing}"


AGNOCAST_HOOKS = ("ros_trace_agnocast_node_init", "ros_trace_agnocast_publisher_init",
                  "ros_trace_agnocast_subscription_init", "ros_trace_agnocast_publish",
                  "ros_trace_agnocast_create_callable", "ros_trace_agnocast_take")


def test_agnocast_hooks_exported():
    """agnocast counting needs libagnocast's own tracepoint functions interposed: they are
    matched by name, so a missing export means agnocast traffic is silently uncounted."""
    so, _ = ph.probe_paths()
    out = subprocess.check_output(["nm", "-D", "--defined-only", so], text=True)
    exported = {line.split()[-1] for line in out.splitlines() if line.strip()}
    missing = [s for s in AGNOCAST_HOOKS if s not in exported]
    assert not missing, f"agnocast hooks not exported: {missing}"


if __name__ == "__main__":
    raise SystemExit(pytest.main([__file__, "-v"]))
