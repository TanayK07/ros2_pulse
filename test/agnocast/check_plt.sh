#!/usr/bin/env bash
# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# Is libagnocast.so's own tracepoint traffic interposable by the LD_PRELOAD probe?
#
# The probe counts agnocast through libagnocast's ros_trace_agnocast_* functions. Init and take
# are called from the user's binary (agnocast header templates), which always goes through that
# binary's PLT. publish (publish_core) and create_callable (the callback receive loop) are called
# from INSIDE libagnocast.so. Those calls reach a preloaded definition only when the library
# calls its own exported functions through a PLT / GOT relocation; a library linked with
# -Bsymbolic or -Bsymbolic-functions binds them internally at link time and the probe never sees
# an agnocast publish or callback delivery.
#
# Checks the installed ros-<distro>-agnocastlib deb (the build farm's binary, what users run):
#   1. the hooks are exported (defined, dynamic)
#   2. no DT_SYMBOLIC / DF_SYMBOLIC
#   3. publish and create_callable each have a JUMP_SLOT (PLT) or GLOB_DAT (-fno-plt GOT)
#      relocation, i.e. every in-library call to them is resolved by the dynamic linker
#
# Usage: check_plt.sh [path/to/libagnocast.so]   (default: found through dpkg)
set -euo pipefail

fail() {
    echo "FAIL: $*" >&2
    exit 1
}

lib="${1:-}"
if [ -z "$lib" ]; then
    pkg="ros-${ROS_DISTRO:?ROS_DISTRO not set}-agnocastlib"
    lib="$(dpkg -L "$pkg" | grep -E '/libagnocast\.so$' | head -n1 || true)"
    [ -n "$lib" ] || fail "no libagnocast.so in $pkg"
    echo "package: $pkg $(dpkg-query -W -f='${Version}' "$pkg")"
fi
[ -f "$lib" ] || fail "$lib does not exist"
lib="$(readlink -f "$lib")"
echo "library: $lib"

dyn="$(readelf -dW "$lib")"
if echo "$dyn" | grep -E '\(SYMBOLIC\)|FLAGS.*SYMBOLIC' >/dev/null; then
    echo "$dyn" | grep -E 'SYMBOLIC' >&2
    fail "$lib is linked -Bsymbolic: its internal calls bind locally"
fi

exported="$(nm -D --defined-only "$lib" | awk '{print $NF}')"
relocs="$(readelf -rW "$lib")"

hooks="ros_trace_agnocast_node_init ros_trace_agnocast_publisher_init
ros_trace_agnocast_subscription_init ros_trace_agnocast_publish
ros_trace_agnocast_create_callable ros_trace_agnocast_take"
for sym in $hooks; do
    echo "$exported" | grep -qx "$sym" || fail "$sym is not exported by $lib"
done
echo "exported: all six hooks"

for sym in ros_trace_agnocast_publish ros_trace_agnocast_create_callable; do
    # readelf -rW columns: offset info type sym-value sym-name + addend. Exact name match:
    # ros_trace_agnocast_publish is a prefix of ros_trace_agnocast_publisher_init.
    line="$(echo "$relocs" | awk -v s="$sym" '$3 ~ /(JUMP_SLOT|GLOB_DAT)$/ && $5 == s')"
    if [ -z "$line" ]; then
        echo "relocations mentioning $sym:" >&2
        echo "$relocs" | grep -F "$sym" >&2 || echo "  (none)" >&2
        fail "$sym has no PLT/GOT relocation in $lib: its in-library calls bind locally and \
LD_PRELOAD cannot interpose them"
    fi
    echo "interposable: $line"
done
echo "OK: agnocast publish and callback delivery reach a preloaded ros_trace_agnocast_*"
