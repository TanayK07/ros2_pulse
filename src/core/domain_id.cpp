// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#include "ros2_pulse/core/domain_id.hpp"

#include <charconv>
#include <system_error>

namespace ros2_pulse::core {

namespace {
auto isAsciiSpace(char c) -> bool {
    return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\f' || c == '\v';
}
}  // namespace

auto parseRosDomainIdEnv(const char* raw) noexcept -> std::optional<std::size_t> {
    // rcl_get_default_domain_id leaves the default in place for an unset or empty variable, and
    // every rmw maps that default to domain 0.
    if (raw == nullptr || *raw == '\0') {
        return std::size_t{0};
    }
    const char* first = raw;
    const char* last = raw;
    while (*last != '\0') {
        ++last;
    }
    while (first != last && isAsciiSpace(*first)) {
        ++first;
    }
    while (last != first && isAsciiSpace(*(last - 1))) {
        --last;
    }
    if (first == last) {
        return std::nullopt;  // whitespace only: rcl_init rejects it
    }
    // A leading zero followed by more digits is octal to rcl's strtoul(..., 0): "010" is domain 8
    // there, so reading it as 10 would be a wrong label, not a missing one.
    if (*first == '0' && last - first > 1) {
        return std::nullopt;
    }
    std::size_t value = 0;
    const std::from_chars_result res = std::from_chars(first, last, value);
    if (res.ec != std::errc{} || res.ptr != last) {
        return std::nullopt;  // sign, hex, trailing junk, out of range
    }
    return value;
}

void ProcessDomain::observe(std::size_t domain_id) noexcept {
    // An id the state word cannot hold apart from its two markers is no real DDS domain (rmw
    // caps them far lower); report nothing for it rather than something wrong.
    const std::uint64_t id = static_cast<std::uint64_t>(domain_id) >= kMixed
                                 ? kMixed
                                 : static_cast<std::uint64_t>(domain_id);
    std::uint64_t cur = m_state.load(std::memory_order_relaxed);
    while (true) {
        std::uint64_t next = cur;
        if (cur == kNone) {
            next = id;
        } else if (cur != id) {
            next = kMixed;  // a second domain (or already mixed): sticky
        }
        if (next == cur) {
            return;
        }
        if (m_state.compare_exchange_weak(cur, next, std::memory_order_relaxed)) {
            return;
        }
    }
}

auto ProcessDomain::observed() const noexcept -> bool {
    return m_state.load(std::memory_order_relaxed) != kNone;
}

auto ProcessDomain::value() const noexcept -> std::optional<std::size_t> {
    const std::uint64_t s = m_state.load(std::memory_order_relaxed);
    if (s == kNone || s == kMixed) {
        return std::nullopt;
    }
    return static_cast<std::size_t>(s);
}

auto ProcessDomain::report(std::optional<std::size_t> fallback) const noexcept
    -> std::optional<std::size_t> {
    return observed() ? value() : fallback;
}

}  // namespace ros2_pulse::core
