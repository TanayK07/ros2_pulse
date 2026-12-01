#!/usr/bin/env bash
# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# Can the agnocast kernel module load on this host? agnocast cannot move a message without it,
# so an end-to-end probe test needs it. Installs the newest agnocast-kmod-v* DKMS package from
# agnocast's PPA (their documented route), then modprobes it. Informational: the workflow runs
# this with continue-on-error and records the outcome in the job summary.
set -euo pipefail

sudo add-apt-repository -y ppa:t4-system-software/agnocast
sudo apt-get update -qq
pkg="$(apt-cache search --names-only '^agnocast-kmod-v' | awk '{print $1}' | sort -V | tail -n1)"
[ -n "$pkg" ] || { echo "no agnocast-kmod-v* package in the PPA"; exit 1; }
echo "kernel: $(uname -r)"
echo "package: $pkg"
sudo apt-get install -y -qq "linux-headers-$(uname -r)" "$pkg"
sudo modprobe agnocast
lsmod | grep -E '^agnocast' || { echo "agnocast not in lsmod after modprobe"; exit 1; }
sudo dmesg | grep -i agnocast | tail -n5 || true
ls -l /dev/agnocast* 2>/dev/null || true
echo "OK: agnocast kmod loaded"
