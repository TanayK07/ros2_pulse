// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#ifndef ROS2_PULSE__CORE__SERIALIZED_TAKE_HPP_
#define ROS2_PULSE__CORE__SERIALIZED_TAKE_HPP_

// Serialized-take counting helpers, pure and ROS-free so the decisions the probe's
// rcl_take_serialized_message wrapper makes are unit-testable.
//
// Why the probe wraps rcl_take_serialized_message: a serialized take is a receive that, on some
// distros, no hook the probe already has sees.
//  - rclcpp GenericSubscription (rosbag2 recording, create_generic_subscription) on Humble: its
//    constructor fires neither rclcpp_subscription_init nor rclcpp_subscription_callback_added,
//    and handle_serialized_message() calls the user callback directly, so callback_start never
//    fires. Jazzy+ fires both init tracepoints and dispatches through AnySubscriptionCallback,
//    so there callback_start counts it.
//  - The rmw_take tracepoint, which counts every non-rclcpp take: rmw_fastrtps and
//    rmw_cyclonedds emit it inside rmw_take_serialized_message only from Jazzy on. On Humble a
//    serialized take by rclpy (raw=True) or any other non-rclcpp client was invisible too.
//
// The wrapper therefore counts a successful serialized take only when nothing else will:
//  - the subscription is not rclcpp-owned (no rclcpp_subscription_init seen for it; an owned
//    one is counted at callback_start, a typed Subscription<T> with a SerializedMessage
//    callback included, on every distro), decided per subscription by the registry, AND
//  - the rmw did not fire rmw_take inside the call (if it did, onTake already counted a
//    non-owned subscription). That is a property of the process's one rmw, so it is LEARNED
//    from the first successful serialized take and cached process-wide, the same latch scheme
//    as the loaned publish (core/loan.hpp): no distro sniffing, one binary correct everywhere.
//
// Steady-state cost: every rmw_take pays one relaxed load of a global that is only written by
// the first serialized take(s) of a process. Once the mode is learned, a serialized take on
// Jazzy+ is a forwarded call and one relaxed load; on Humble it is that plus the registry's
// thread-local-cached increment.

#include <atomic>
#include <cstdint>

#include "ros2_pulse/core/loan.hpp"  // kRclRetOk

namespace ros2_pulse::core {

/// A serialized take is a delivery only when rcl_take_serialized_message returned RCL_RET_OK.
/// RCL_RET_SUBSCRIPTION_TAKE_FAILED (nothing available) is normal and is not a receive.
constexpr auto countSerializedTake(int rcl_ret) -> bool { return rcl_ret == kRclRetOk; }

enum class eSerializedTakeTracepoint : int { kUnknown = -1, kSilent = 0, kFires = 1 };

namespace detail {
inline std::atomic<int> g_ser_take_tracepoint{static_cast<int>(eSerializedTakeTracepoint::kUnknown)};
// Serialized takes currently in their LEARNING phase (only the first few per process). Gates
// the TLS read in noteRmwTakeTracepoint, so neither a process that never takes serialized
// messages nor one that already learned pays it.
inline std::atomic<int> g_ser_learning{0};
inline thread_local bool t_in_serialized_take = false;
inline thread_local bool t_ser_take_tracepoint_fired = false;
}  // namespace detail

/// Called from the ros_trace_rmw_take interposer on every take attempt. Only a TAKEN message
/// teaches anything: rmw_take also fires for empty attempts.
inline void noteRmwTakeTracepoint(bool taken) {
    if (taken && detail::g_ser_learning.load(std::memory_order_relaxed) != 0 &&
        detail::t_in_serialized_take) {
        detail::t_ser_take_tracepoint_fired = true;
    }
}

/// The cached mode (kUnknown until the first successful serialized take).
inline auto serializedTakeTracepointMode() -> eSerializedTakeTracepoint {
    return static_cast<eSerializedTakeTracepoint>(
        detail::g_ser_take_tracepoint.load(std::memory_order_relaxed));
}

/// Test-only: forget the learned mode (each unit test simulates a different rmw).
inline void resetSerializedTakeModeForTest() {
    detail::g_ser_take_tracepoint.store(static_cast<int>(eSerializedTakeTracepoint::kUnknown));
}

/// RAII latch around one forwarded rcl_take_serialized_message call (learning phase only).
/// rcl_take_serialized_message does not re-enter itself on one thread, so one flag pair
/// suffices.
class SerializedTakeScope {
public:
    SerializedTakeScope() {
        detail::t_ser_take_tracepoint_fired = false;
        detail::t_in_serialized_take = true;
        detail::g_ser_learning.fetch_add(1, std::memory_order_relaxed);
    }
    ~SerializedTakeScope() {
        detail::g_ser_learning.fetch_sub(1, std::memory_order_relaxed);
        detail::t_in_serialized_take = false;
    }
    SerializedTakeScope(SerializedTakeScope const&) = delete;
    auto operator=(SerializedTakeScope const&) -> SerializedTakeScope& = delete;

    /// True when a taken rmw_take tracepoint fired since this scope opened.
    auto tracepointFired() const -> bool { return detail::t_ser_take_tracepoint_fired; }
};

/// Forward one rcl_take_serialized_message call (@p call returns its rcl_ret_t) and report in
/// @p counted_by_tracepoint whether the rmw's rmw_take tracepoint fired inside it, i.e. whether
/// the receive already reached the take-layer count. Learns and caches the mode on the first
/// RCL_RET_OK; a failed or empty take teaches nothing.
template <typename Call>
auto forwardSerializedTake(Call&& call, bool& counted_by_tracepoint) -> int32_t {
    const auto mode = serializedTakeTracepointMode();
    if (mode != eSerializedTakeTracepoint::kUnknown) {
        counted_by_tracepoint = mode == eSerializedTakeTracepoint::kFires;
        return call();
    }
    int32_t ret = 0;
    bool fired = false;
    {
        SerializedTakeScope scope;
        ret = call();
        fired = scope.tracepointFired();
    }
    // Several threads can be learning at once; only the first learner publishes the mode (CAS
    // from kUnknown) and every later observer defers to it, so the mode never flaps.
    int learned = static_cast<int>(eSerializedTakeTracepoint::kUnknown);
    if (ret == kRclRetOk) {
        const int seen = static_cast<int>(fired ? eSerializedTakeTracepoint::kFires
                                                : eSerializedTakeTracepoint::kSilent);
        if (detail::g_ser_take_tracepoint.compare_exchange_strong(learned, seen,
                                                                  std::memory_order_relaxed)) {
            learned = seen;
        }
    } else {
        learned = detail::g_ser_take_tracepoint.load(std::memory_order_relaxed);
    }
    if (learned != static_cast<int>(eSerializedTakeTracepoint::kUnknown)) {
        fired = learned == static_cast<int>(eSerializedTakeTracepoint::kFires);
    }
    counted_by_tracepoint = fired;
    return ret;
}

}  // namespace ros2_pulse::core

#endif  // ROS2_PULSE__CORE__SERIALIZED_TAKE_HPP_
