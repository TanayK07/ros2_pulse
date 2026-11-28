// Copyright 2026 ros2_pulse contributors
//
// Unit tests for pulse-check's window choice and verdict (log_check): partial windows are
// skipped by flag, a process with no complete window is skipped instead of failing the run, and
// a process that exited long before the others is not judged as current. Registers into the
// shared test binary.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "ros2_pulse/core/log_check.hpp"
#include "ros2_pulse/core/log_reader.hpp"
#include "ros2_pulse/core/rate_spec.hpp"
#include "ros2_pulse/core/window_format.hpp"

using ros2_pulse::core::checkLogs;
using ros2_pulse::core::eLogPick;
using ros2_pulse::core::formatWindow;
using ros2_pulse::core::formatWindowJsonl;
using ros2_pulse::core::kStaleSlackS;
using ros2_pulse::core::parseLog;
using ros2_pulse::core::parseRateSpec;
using ros2_pulse::core::pickJudgedWindows;
using ros2_pulse::core::sLogWindow;
using ros2_pulse::core::sRateSpec;
using ros2_pulse::core::sTopicStat;

namespace {

constexpr long long kSec = 1000000000LL;
constexpr long long kT0 = 1782887150LL * kSec;

auto pubStat(const std::string& topic, double hz) -> sTopicStat {
    sTopicStat s;
    s.topic = topic;
    s.pub_inter_hz = hz;
    s.pub_inter_count = static_cast<unsigned long long>(hz * 5.0);
    return s;
}

// One window ending at kT0 + t_s, publishing @p topic at @p hz from node @p node.
auto win(double t_s, double hz, bool partial = false, const std::string& topic = "/chatter",
         const std::string& node = "/talker", double window_s = 5.0) -> sLogWindow {
    sLogWindow w;
    w.ts_ns = kT0 + static_cast<long long>(t_s * 1e9);
    w.window_s = window_s;
    w.stats.push_back(pubStat(topic, hz));
    w.nodes.push_back(node);
    w.partial = partial;
    return w;
}

auto spec(const std::string& text) -> sRateSpec {
    std::string err;
    auto s = parseRateSpec(text, err);
    EXPECT_TRUE(s.has_value()) << err;
    return *s;
}

const char* const kChatterSpec = "topics:\n  /chatter: {min_hz: 40, side: pub}\n";

}  // namespace

// A jsonl log that marks partial windows is judged on its last COMPLETE window, with or without
// --skip-last: the exit window is identified by the flag, so --skip-last must not also drop the
// complete window before it.
TEST(LogCheck, MarkedLogJudgesLastCompleteWindowInBothModes) {
    const std::vector<std::vector<sLogWindow>> logs = {
        {win(2, 30, true), win(7, 50), win(12, 50), win(13, 4, true)}};
    for (bool skip_last : {false, true}) {
        const auto picks = pickJudgedWindows(logs, skip_last);
        ASSERT_EQ(picks.size(), 1u);
        EXPECT_EQ(picks[0].pick, eLogPick::kJudged);
        EXPECT_TRUE(picks[0].partial_marked);
        EXPECT_EQ(picks[0].window, 2u) << "skip_last=" << skip_last;
    }
}

// A process killed without its exit window: the last window is complete and current. Positional
// --skip-last judged the one before it and hid the drop in the last one.
TEST(LogCheck, MarkedLogWithoutExitWindowJudgesTheDrop) {
    const std::vector<std::vector<sLogWindow>> logs = {
        {win(2, 30, true), win(7, 50), win(12, 50), win(17, 3)}};
    const auto r = checkLogs(spec(kChatterSpec), logs, /*skip_last=*/true);
    EXPECT_EQ(r.picks[0].window, 3u);
    ASSERT_EQ(r.warnings.size(), 1u);
    EXPECT_EQ(r.warnings[0].rfind("WARN TOPIC /chatter hz=3.000000", 0), 0u) << r.warnings[0];
}

// A short-lived helper (attach + exit window only, both partial) is skipped, not judged on a
// sliver and not a reason to fail the whole run.
TEST(LogCheck, ProcessWithNoCompleteWindowIsSkipped) {
    const std::vector<std::vector<sLogWindow>> logs = {
        {win(2, 30, true), win(7, 50), win(12, 50), win(13, 4, true)},
        {win(5, 1, true, "/helper_out", "/helper"), win(8, 1, true, "/helper_out", "/helper")},
    };
    const auto r = checkLogs(spec(kChatterSpec), logs, /*skip_last=*/true);
    EXPECT_EQ(r.picks[0].pick, eLogPick::kJudged);
    EXPECT_EQ(r.picks[1].pick, eLogPick::kNoCompleteWindow);
    EXPECT_TRUE(r.picks[1].partial_marked);
    EXPECT_EQ(r.judged, 1u);
    EXPECT_TRUE(r.warnings.empty());
    EXPECT_TRUE(r.unmeasured_gaps.empty());
}

// Nothing judgeable at all stays the caller's exit 2: no warnings are produced from no data,
// not even the missing-as-zero ones.
TEST(LogCheck, NothingJudgeableYieldsNoVerdict) {
    const std::vector<std::vector<sLogWindow>> logs = {{win(2, 30, true), win(4, 30, true)},
                                                       {win(3, 50, true)}};
    const auto r = checkLogs(spec(kChatterSpec), logs, /*skip_last=*/false);
    EXPECT_EQ(r.judged, 0u);
    EXPECT_TRUE(r.warnings.empty());
}

// A spec node that lives only in a skipped process is known but not active: reported missing.
TEST(LogCheck, SkippedProcessNodeIsReportedMissing) {
    const std::vector<std::vector<sLogWindow>> logs = {
        {win(2, 30, true), win(7, 50), win(12, 50)},
        {win(5, 1, true, "/helper_out", "/helper")},
    };
    const auto r = checkLogs(spec("topics:\n  /chatter: {min_hz: 40, side: pub}\n"
                                  "nodes: [/talker, /helper]\n"),
                             logs, /*skip_last=*/false);
    ASSERT_EQ(r.warnings.size(), 1u);
    EXPECT_EQ(r.warnings[0], "WARN NODE /helper missing");
}

// Logs without the marker (text, an older probe) keep the positional rule: last window, or the
// second-to-last with --skip-last. One window under --skip-last is now a skip, not a hard error.
TEST(LogCheck, UnmarkedLogKeepsPositionalRule) {
    const std::vector<std::vector<sLogWindow>> logs = {{win(2, 30), win(7, 50), win(8, 4)},
                                                       {win(7, 50, false, "/b", "/b")}};
    auto picks = pickJudgedWindows(logs, /*skip_last=*/false);
    EXPECT_FALSE(picks[0].partial_marked);
    EXPECT_EQ(picks[0].pick, eLogPick::kJudged);
    EXPECT_EQ(picks[0].window, 2u);
    EXPECT_EQ(picks[1].pick, eLogPick::kJudged);
    EXPECT_EQ(picks[1].window, 0u);

    picks = pickJudgedWindows(logs, /*skip_last=*/true);
    EXPECT_EQ(picks[0].pick, eLogPick::kJudged);
    EXPECT_EQ(picks[0].window, 1u);
    EXPECT_EQ(picks[1].pick, eLogPick::kNoCompleteWindow);
    EXPECT_FALSE(picks[1].partial_marked);
}

// A process that exited long before the others: its last window is not current state, so its
// old rates must not satisfy a min_hz rule, and its node counts as not active.
TEST(LogCheck, EarlyExitedProcessIsStaleAndNotJudged) {
    const std::vector<std::vector<sLogWindow>> logs = {
        // publisher of /chatter, crashed at ~8 s
        {win(2, 30, true), win(7, 50)},
        // the rest of the stack, ran to 60 s
        {win(2, 10, true, "/scan", "/lidar"), win(55, 10, false, "/scan", "/lidar"),
         win(56, 10, true, "/scan", "/lidar")},
    };
    const auto r = checkLogs(spec("topics:\n  /chatter: {min_hz: 40, side: pub}\n"
                                  "nodes: [/talker]\n"),
                             logs, /*skip_last=*/true);
    EXPECT_EQ(r.picks[0].pick, eLogPick::kStale);
    EXPECT_NEAR(r.picks[0].behind_s, 48.0, 1e-9);
    EXPECT_EQ(r.picks[1].pick, eLogPick::kJudged);
    EXPECT_EQ(r.judged, 1u);
    ASSERT_EQ(r.warnings.size(), 2u);
    EXPECT_EQ(r.warnings[0], "WARN TOPIC /chatter hz=0.000000 expected=[40,inf]");
    EXPECT_EQ(r.warnings[1], "WARN NODE /talker missing");
}

// Healthy teardown skew is not staleness: up to 2 x period + kStaleSlackS apart is still
// current, just past it is stale.
TEST(LogCheck, StaleBoundIsTwoWindowsPlusSlack) {
    const double bound = 2.0 * 5.0 + kStaleSlackS;
    std::vector<std::vector<sLogWindow>> logs = {{win(30, 50)},
                                                 {win(30 + bound - 0.01, 10, false, "/b", "/b")}};
    auto picks = pickJudgedWindows(logs, /*skip_last=*/false);
    EXPECT_EQ(picks[0].pick, eLogPick::kJudged);
    EXPECT_EQ(picks[1].pick, eLogPick::kJudged);

    logs[1][0] = win(30 + bound + 0.01, 10, false, "/b", "/b");
    picks = pickJudgedWindows(logs, /*skip_last=*/false);
    EXPECT_EQ(picks[0].pick, eLogPick::kStale);
    EXPECT_EQ(picks[1].pick, eLogPick::kJudged);
}

// Rates still sum across judged logs and gaps take the max, as before the extraction.
TEST(LogCheck, JudgedLogsSumRates) {
    const std::vector<std::vector<sLogWindow>> logs = {{win(7, 25)}, {win(8, 25)}};
    auto r = checkLogs(spec(kChatterSpec), logs, /*skip_last=*/false);
    EXPECT_EQ(r.judged, 2u);
    EXPECT_TRUE(r.warnings.empty());
    r = checkLogs(spec("topics:\n  /chatter: {max_hz: 45, side: pub}\n"), logs, false);
    ASSERT_EQ(r.warnings.size(), 1u);
    EXPECT_EQ(r.warnings[0], "WARN TOPIC /chatter hz=50.000000 expected=[0,45]");
}

// End to end through both real emitters and parseLog: the jsonl partial flag survives the
// round trip and drives the choice; a text log of the same windows stays positional.
TEST(LogCheck, RealEmittersJsonlByFlagTextByPosition) {
    const std::vector<std::string> nodes = {"/talker"};
    const auto s50 = std::vector<sTopicStat>{pubStat("/chatter", 50)};
    const auto s3 = std::vector<sTopicStat>{pubStat("/chatter", 3)};
    const std::string jsonl =
        formatWindowJsonl(s50, nodes, kT0, 5.0, false, {}, nullptr, /*partial=*/true) +
        formatWindowJsonl(s50, nodes, kT0 + 5 * kSec, 5.0, false) +
        formatWindowJsonl(s3, nodes, kT0 + 10 * kSec, 5.0, false);
    const std::string text = formatWindow(s50, nodes, kT0, 5.0, false) +
                             formatWindow(s50, nodes, kT0 + 5 * kSec, 5.0, false) +
                             formatWindow(s3, nodes, kT0 + 10 * kSec, 5.0, false);
    const auto sp = spec(kChatterSpec);

    auto r = checkLogs(sp, {parseLog(jsonl)}, /*skip_last=*/true);
    EXPECT_TRUE(r.picks[0].partial_marked);
    EXPECT_EQ(r.picks[0].window, 2u);
    EXPECT_EQ(r.warnings.size(), 1u);

    r = checkLogs(sp, {parseLog(text)}, /*skip_last=*/true);
    EXPECT_FALSE(r.picks[0].partial_marked);
    EXPECT_EQ(r.picks[0].window, 1u);
    EXPECT_TRUE(r.warnings.empty());
}
