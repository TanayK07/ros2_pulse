// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#ifndef ROS2_PULSE__CORE__DOMAIN_ID_HPP_
#define ROS2_PULSE__CORE__DOMAIN_ID_HPP_

// The DDS domain id a probed process reports with every window (`domain_id=` in the text
// header, `"domain_id"` in jsonl), so a consumer can keep two stacks on one host apart: a
// /scan in domain 0 and a /scan in domain 7 are different topics. Pure and ROS-free.
//
// Where the value comes from (src/probe/interposers.cpp):
//  1. The rcl_init tracepoint hands the probe each new rcl_context_t, and
//     rcl_context_get_domain_id() returns the domain rmw actually joined
//     (rmw_context.actual_domain_id). That is the value after every override: ROS_DOMAIN_ID,
//     rclcpp::InitOptions::set_domain_id(), rclpy's init(domain_id=...).
//  2. Only when that call cannot be made (no rcl_init seen, or rcl's symbol unresolvable) does the
//     probe fall back to ROS_DOMAIN_ID as parsed by parseRosDomainIdEnv() below, which cannot
//     see an init-options override.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace ros2_pulse::core {

/// @brief ROS_DOMAIN_ID as rcl reads it when nothing overrides it, for the probe's fallback.
///
/// `noexcept` like every env parser here (KNOWN_ISSUES #5). Unset or empty means the ROS default,
/// domain 0. Otherwise only a plain decimal integer (surrounding whitespace tolerated) is
/// accepted. Everything else yields std::nullopt, so the window carries no domain_id rather than a
/// guessed one: rcl's strtoul(..., 0) would read "010" as octal 8 and "0x10" as 16, and rejects
/// whitespace-only, so a strict reader that returns nothing is never wrong where rcl differs.
auto parseRosDomainIdEnv(const char* raw) noexcept -> std::optional<std::size_t>;

/// @brief The domain of a process's rcl contexts, folded into one per-process value.
///
/// Lock-free: observe() runs on whichever host thread calls rcl_init, value() on the flush
/// thread. A process normally has one context, or several in one domain. A process whose contexts
/// span domains (a domain bridge) has no single domain, and value() returns std::nullopt for it
/// from then on, so its series are never labelled with a domain that half of them are not in.
class ProcessDomain {
public:
    /// Record the domain of one rcl context.
    void observe(std::size_t domain_id) noexcept;

    /// True once any context was observed (agreeing or not).
    auto observed() const noexcept -> bool;

    /// The one domain every observed context is in; std::nullopt when none was observed or
    /// they disagree.
    auto value() const noexcept -> std::optional<std::size_t>;

    /// What a window reports: value() once a context was observed, @p fallback before that.
    auto report(std::optional<std::size_t> fallback) const noexcept -> std::optional<std::size_t>;

private:
    static constexpr std::uint64_t kNone = UINT64_MAX;
    static constexpr std::uint64_t kMixed = UINT64_MAX - 1;
    std::atomic<std::uint64_t> m_state{kNone};
};

}  // namespace ros2_pulse::core

#endif  // ROS2_PULSE__CORE__DOMAIN_ID_HPP_
