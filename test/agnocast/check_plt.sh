#!/usr/bin/env bash
# Copyright 2026 ros2_pulse contributors
#
# Licensed under the Apache License, Version 2.0 (the "License").
#
# Does libagnocast.so reach its own publish / callback-delivery tracepoints in a way the
# LD_PRELOAD probe can interpose?
#
# The probe counts agnocast through libagnocast's ros_trace_agnocast_* functions. Init and take
# are called from the user's binary (agnocast header templates), which always goes through that
# binary's PLT. publish (publish_core) and create_callable (the callback receive loop) are called
# from INSIDE libagnocast.so, so the probe sees them only if the compiled library calls them
# through a PLT / GOT relocation. Two ways that fails: the library binds the calls internally
# (-Bsymbolic / -Bsymbolic-functions: a direct call, no relocation), or the compiler removed the
# call altogether (the wrappers are empty when agnocast is built without LTTng, and an
# optimizer that treats them as non-interposable inlines them away).
#
# Per hook this prints "direct" (at least one call or tail jump binds to the library's own
# definition, so that traffic never reaches the probe, even when a relocation also exists: e.g.
# one TU built -fno-semantic-interposition next to a plain one, or the address taken through a
# GLOB_DAT while the calls stay local), "plt" (no direct call, and a JUMP_SLOT or GLOB_DAT
# relocation: interposable; -fno-plt calls go through the GOT and print as <sym+0x..>, which
# never counts as direct) or "absent" (neither). The library is "interposable" only when both
# hooks are "plt".
#
# EXPECT (env) is the verdict this run must find: "interposable" (default) or "not-interposable".
# A distro whose build farm deb is known not to be interposable is pinned to that, so CI turns
# red when it changes either way.
#
# Usage: check_plt.sh [path/to/libagnocast.so]   (default: found through dpkg, needs ROS_DISTRO)
set -euo pipefail

expect="${EXPECT:-interposable}"

fail() {
    echo "FAIL: $*" >&2
    exit 1
}

lib="${1:-}"
if [ -z "$lib" ]; then
    pkg="ros-${ROS_DISTRO:?ROS_DISTRO not set}-agnocastlib"
    lib="$(dpkg -L "$pkg" | grep -E '/libagnocast\.so$' || true)"
    lib="${lib%%$'\n'*}"
    [ -n "$lib" ] || fail "no libagnocast.so in $pkg"
    echo "package: $pkg $(dpkg-query -W -f='${Version}' "$pkg")"
fi
[ -f "$lib" ] || fail "$lib does not exist"
lib="$(readlink -f "$lib")"
echo "library: $lib"

exported="$(nm -D --defined-only "$lib" | awk '{print $NF}')"
for sym in ros_trace_agnocast_node_init ros_trace_agnocast_publisher_init \
    ros_trace_agnocast_subscription_init ros_trace_agnocast_publish \
    ros_trace_agnocast_create_callable ros_trace_agnocast_take; do
    grep -qx "$sym" <<<"$exported" || fail "$sym is not exported by $lib"
done
echo "exported: all six hooks"

if grep -E 'SYMBOLIC' <<<"$(readelf -dW "$lib")" >/dev/null; then
    echo "dynamic section: SYMBOLIC (every internal reference binds locally)"
fi

relocs="$(readelf -rW "$lib")"
# Every call / jump whose target objdump names, as "<target>"; the hooks' entries are matched by
# exact name below (ros_trace_agnocast_publish is a prefix of ..._publisher_init).
calls="$(objdump -d --no-show-raw-insn "$lib" | grep -oE '(call|jmp)[^<]*<[^>]+>' \
    | sed -E 's/^(call|jmp)[^<]*<([^>@+]+)(@plt|@@Base|@Base)?(\+0x[0-9a-f]+)?>$/\1 \2\3\4/')"

verdict=interposable
for sym in ros_trace_agnocast_publish ros_trace_agnocast_create_callable; do
    reloc="$(awk -v s="$sym" '$3 ~ /(JUMP_SLOT|GLOB_DAT)$/ && $5 == s' <<<"$relocs")"
    n_plt="$(grep -cE "^(call|jmp) ${sym}@plt$" <<<"$calls" || true)"
    n_direct="$(grep -cE "^(call|jmp) ${sym}(@@Base|@Base)?$" <<<"$calls" || true)"
    if [ "$n_direct" -gt 0 ]; then
        how=direct
        verdict=not-interposable
    elif [ -n "$reloc" ]; then
        how=plt
    else
        how=absent
        verdict=not-interposable
    fi
    echo "$sym: $how (calls through the PLT: $n_plt, direct calls: $n_direct)"
    [ -n "$reloc" ] && echo "  $reloc"
done

echo "agnocast hooks the library itself calls (target: count):"
grep -E '^(call|jmp) ros_trace_agnocast_' <<<"$calls" | sort | uniq -c | sed 's/^/  /' || echo "  (none)"

echo "verdict: $verdict (expected: $expect)"
[ "$verdict" = "$expect" ] || fail "libagnocast.so is $verdict, expected $expect"
echo "OK"
