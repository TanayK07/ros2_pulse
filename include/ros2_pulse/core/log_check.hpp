// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License").

#ifndef ROS2_PULSE__CORE__LOG_CHECK_HPP_
#define ROS2_PULSE__CORE__LOG_CHECK_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "ros2_pulse/core/log_reader.hpp"
#include "ros2_pulse/core/rate_spec.hpp"
#include "ros2_pulse/core/topic_registry.hpp"

namespace ros2_pulse::core {

/// What the pulse-check verdict does with one log (one probed process).
enum class eLogPick {
    kJudged,            ///< sLogPick::window is the process's current state and is judged
    kNoCompleteWindow,  ///< nothing to judge: every window partial, or too few for --skip-last
    kStale,             ///< has a judgeable window, but it ended long before the newest one
};

/// The per-log decision of pickJudgedWindows.
struct sLogPick {
    eLogPick pick{eLogPick::kNoCompleteWindow};
    /// Index into the log's windows of the window that would be judged (kJudged, kStale).
    std::size_t window{0};
    /// The log carries jsonl `"partial":true` markers, so windows were chosen by the flag, not by
    /// position (--skip-last then adds nothing: the exit window is already identified).
    bool partial_marked{false};
    /// kStale: seconds between this log's window and the newest judged window.
    double behind_s{0.0};
};

/// Teardown allowance in the staleness bound, on top of two windows: ros2 launch escalates
/// SIGINT to SIGTERM after 5 s by default, so a slow but healthy process can exit that much
/// later than the others.
constexpr double kStaleSlackS = 5.0;

/// @brief Choose the window pulse-check judges in each log.
///
///  - A log with any `"partial":true` window (jsonl since 0.7.0: the attach and exit windows) is
///    judged on its LAST NON-PARTIAL window, in both modes. No such window (a process that lived
///    under about two windows) is kNoCompleteWindow.
///  - A log without the marker (text, an older probe, a rotated file that lost its attach window
///    and was not cleanly exited) keeps the positional rule: the last window, or with
///    @p skip_last the second-to-last; under two windows with @p skip_last is kNoCompleteWindow.
///  - Staleness: a judgeable log whose window ended more than 2 x period + kStaleSlackS before
///    the newest judged window (period = the longest judged window_s) is kStale. That is a
///    process that exited or crashed early; its old rates are not the system's current state.
///    The newest judged log is never stale, so some log is kJudged whenever any is judgeable.
///    ts_ns is wall clock, so logs from several hosts need synchronized clocks.
/// An empty log is kNoCompleteWindow (pulse-check refuses empty logs before this). Pure.
auto pickJudgedWindows(const std::vector<std::vector<sLogWindow>>& logs, bool skip_last)
    -> std::vector<sLogPick>;

/// @brief Add @p add into the per-topic entry of @p stats (appending one if new). Rates sum:
/// each log is one process and a topic's system-wide rate is what all its endpoints saw
/// together (on the recv side a DELIVERY rate that scales with subscriber count). Gap maxima take
/// the max: "some endpoint saw a gap this big" is the alertable statement.
void mergeTopicStat(std::vector<sTopicStat>& stats, const sTopicStat& add);

/// The offline verdict over a set of logs.
struct sCheckResult {
    std::vector<sLogPick> picks;  ///< one per input log, same order
    std::size_t judged{0};        ///< logs whose window was judged; 0 means nothing to judge
    std::vector<std::string> warnings;         ///< WARN lines (empty when judged == 0)
    std::vector<std::string> unmeasured_gaps;  ///< max_gap_ms topics with no gap data
};

/// @brief pulse-check's verdict: pick each log's window (pickJudgedWindows), sum the judged
/// windows' stats, and evaluate @p spec offline (missing_as_zero). Node knowledge is the union
/// over every window of every log, so a node of a skipped or stale process counts as known but
/// not active: a spec node that died is reported missing, not forgotten.
auto checkLogs(const sRateSpec& spec, const std::vector<std::vector<sLogWindow>>& logs,
               bool skip_last) -> sCheckResult;

}  // namespace ros2_pulse::core

#endif  // ROS2_PULSE__CORE__LOG_CHECK_HPP_
