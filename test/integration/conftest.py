# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
"""Show why a test was skipped in the CI log (pytest -rs), so an environment skip on one
distro lane is visible instead of a bare "s"."""


def pytest_configure(config):
    chars = config.option.reportchars or ""
    if "s" not in chars:
        config.option.reportchars = chars + "s"
