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
if grep -E '\(SYMBOLIC\)|FLAGS.*SYMBOLIC' <<<"$dyn" >/dev/null; then
    echo "$dyn" | grep -E 'SYMBOLIC' >&2
    fail "$lib is linked -Bsymbolic: its internal calls bind locally"
fi

exported="$(nm -D --defined-only "$lib" | awk '{print $NF}')"
relocs="$(readelf -rW "$lib")"

hooks="ros_trace_agnocast_node_init ros_trace_agnocast_publisher_init
ros_trace_agnocast_subscription_init ros_trace_agnocast_publish
ros_trace_agnocast_create_callable ros_trace_agnocast_take"
for sym in $hooks; do
    grep -qx "$sym" <<<"$exported" || fail "$sym is not exported by $lib"
done
echo "exported: all six hooks"

# Evidence for a failure: how the library reaches the two hooks (call through @plt, or a direct
# call into its own definition), and whether it binds ANY of its own exported functions through
# its PLT (none at all points at a library-wide -Bsymbolic-functions link).
evidence() {
    echo "--- evidence ---"
    readelf -p .comment "$lib" 2>/dev/null | sed -n '1,6p' || true
    local defined self
    defined="$(nm -D --defined-only "$lib" | awk '$2 ~ /[TtWw]/ {print $NF}' | sort -u)"
    self="$(echo "$relocs" | awk '$3 ~ /JUMP_SLOT$/ {print $5}' | sort -u | comm -12 - <(echo "$defined") | wc -l)"
    echo "own exported functions called through the PLT: $self"
    echo "calls into any ros_trace_* / lttng symbol, by target:"
    objdump -d --no-show-raw-insn "$lib" 2>/dev/null \
        | grep -oE '(call|jmp)[^<]*<[^>]*(ros_trace|lttng|tracepoint)[^>]*>' \
        | sed -E 's/^(call|jmp)[^<]*/\1 /' | sort | uniq -c | sed -n '1,40p' || true
    # The calls publish_core makes (stripped library: bounds from the dynamic symbol table).
    local row start size
    row="$(readelf -sW --dyn-syms "$lib" | awk '$8 ~ /^_ZN8agnocast12publish_core/ && $2 !~ /^0+$/ && !n++ {print $2, $3}')"
    if [ -n "$row" ]; then
        start="0x${row%% *}"
        size="${row##* }"
        echo "publish_core at $start, $size bytes, calls:"
        objdump -d --no-show-raw-insn --start-address="$start" \
            --stop-address="$((start + size))" "$lib" 2>/dev/null \
            | grep -E '\scall' | sed -E 's/^ *[0-9a-f]+:\s*//' | sed -n '1,40p' || true
    fi
    readelf -sW --dyn-syms "$lib" | grep -E 'ros_trace_agnocast_(publish|create_callable)( |$)|localalias' \
        | sed -n '1,6p' || true
    local h="/opt/ros/${ROS_DISTRO:-}/include/tracetools/tracetools/tracetools.h"
    [ -f "$h" ] || h="/opt/ros/${ROS_DISTRO:-}/include/tracetools/tracetools.h"
    if [ -f "$h" ]; then
        # The TRACEPOINT macro agnocast's sources use, with its surrounding conditionals.
        local first
        first="$(grep -nE '^\s*#\s*(if|ifdef|ifndef)' "$h" | sed -n '1p' | cut -d: -f1)"
        sed -n "${first:-1},\$p" "$h" | grep -nE '^\s*#|TRACEPOINT|ros_trace_' | sed -n '1,80p' || true
    fi
    echo "--- end evidence ---"
}

bad=0
for sym in ros_trace_agnocast_publish ros_trace_agnocast_create_callable; do
    # readelf -rW columns: offset info type sym-value sym-name + addend. Exact name match:
    # ros_trace_agnocast_publish is a prefix of ros_trace_agnocast_publisher_init.
    line="$(echo "$relocs" | awk -v s="$sym" '$3 ~ /(JUMP_SLOT|GLOB_DAT)$/ && $5 == s')"
    if [ -z "$line" ]; then
        echo "NOT interposable: $sym has no PLT/GOT relocation, its in-library calls bind locally"
        bad=1
    else
        echo "interposable: $line"
    fi
done
evidence  # printed on success too, so the two distros' builds can be compared
if [ "$bad" -ne 0 ]; then
    fail "$lib calls its own agnocast tracepoints directly: LD_PRELOAD cannot see agnocast \
publishes / callback deliveries from this build"
fi
echo "OK: agnocast publish and callback delivery reach a preloaded ros_trace_agnocast_*"
