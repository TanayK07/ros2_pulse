// Copyright 2026 ros2_pulse contributors
//
// Unit tests for the per-process DDS domain id (domain_id.hpp): the ROS_DOMAIN_ID fallback
// parser, the per-process fold over rcl contexts, and the field both window formats carry.
// No ROS / tracetools dependency.

#include <gtest/gtest.h>

#include <string>
#include <thread>
#include <vector>

#include "ros2_pulse/core/domain_id.hpp"
#include "ros2_pulse/core/log_reader.hpp"
#include "ros2_pulse/core/topic_registry.hpp"
#include "ros2_pulse/core/window_format.hpp"

using ros2_pulse::core::formatWindow;
using ros2_pulse::core::formatWindowJsonl;
using ros2_pulse::core::parseLog;
using ros2_pulse::core::parseRosDomainIdEnv;
using ros2_pulse::core::ProcessDomain;
using ros2_pulse::core::sTopicStat;

static_assert(noexcept(parseRosDomainIdEnv("")), "parseRosDomainIdEnv must be noexcept");

TEST(ParseRosDomainIdEnv, UnsetOrEmptyIsTheRosDefault) {
    EXPECT_EQ(parseRosDomainIdEnv(nullptr), std::optional<std::size_t>(0));
    EXPECT_EQ(parseRosDomainIdEnv(""), std::optional<std::size_t>(0));
}

TEST(ParseRosDomainIdEnv, AcceptsPlainDecimal) {
    EXPECT_EQ(parseRosDomainIdEnv("0"), std::optional<std::size_t>(0));
    EXPECT_EQ(parseRosDomainIdEnv("7"), std::optional<std::size_t>(7));
    EXPECT_EQ(parseRosDomainIdEnv("101"), std::optional<std::size_t>(101));
    EXPECT_EQ(parseRosDomainIdEnv(" 42\n"), std::optional<std::size_t>(42));
}

TEST(ParseRosDomainIdEnv, RejectsWhatRclReadsDifferentlyOrRejects) {
    EXPECT_EQ(parseRosDomainIdEnv("   "), std::nullopt);   // rcl_init fails on it
    EXPECT_EQ(parseRosDomainIdEnv("010"), std::nullopt);   // octal 8 to rcl's strtoul(.., 0)
    EXPECT_EQ(parseRosDomainIdEnv("0x10"), std::nullopt);  // hex 16 to rcl
    EXPECT_EQ(parseRosDomainIdEnv("-1"), std::nullopt);
    EXPECT_EQ(parseRosDomainIdEnv("+3"), std::nullopt);
    EXPECT_EQ(parseRosDomainIdEnv("3abc"), std::nullopt);
    EXPECT_EQ(parseRosDomainIdEnv("abc"), std::nullopt);
    EXPECT_EQ(parseRosDomainIdEnv("1.5"), std::nullopt);
    EXPECT_EQ(parseRosDomainIdEnv("99999999999999999999999999"), std::nullopt);
}

TEST(ProcessDomain, NothingObservedFallsBack) {
    ProcessDomain d;
    EXPECT_FALSE(d.observed());
    EXPECT_EQ(d.value(), std::nullopt);
    EXPECT_EQ(d.report(std::optional<std::size_t>(5)), std::optional<std::size_t>(5));
    EXPECT_EQ(d.report(std::nullopt), std::nullopt);
}

TEST(ProcessDomain, ObservedContextWinsOverTheEnvFallback) {
    // rclcpp::InitOptions::set_domain_id(9) under ROS_DOMAIN_ID=3: rcl reports 9.
    ProcessDomain d;
    d.observe(9);
    EXPECT_TRUE(d.observed());
    EXPECT_EQ(d.report(std::optional<std::size_t>(3)), std::optional<std::size_t>(9));
}

TEST(ProcessDomain, SeveralContextsInOneDomainKeepIt) {
    ProcessDomain d;
    d.observe(0);
    d.observe(0);
    EXPECT_EQ(d.value(), std::optional<std::size_t>(0));
}

TEST(ProcessDomain, ContextsInTwoDomainsReportNoneForGood) {
    // A domain bridge: no single label is true for the whole process, and a fallback must not
    // reappear either.
    ProcessDomain d;
    d.observe(1);
    d.observe(2);
    EXPECT_TRUE(d.observed());
    EXPECT_EQ(d.value(), std::nullopt);
    EXPECT_EQ(d.report(std::optional<std::size_t>(1)), std::nullopt);
    d.observe(1);
    EXPECT_EQ(d.value(), std::nullopt);
}

TEST(ProcessDomain, ConcurrentObserversAgree) {
    ProcessDomain same;
    ProcessDomain split;
    std::vector<std::thread> ts;
    for (int t = 0; t < 4; ++t) {
        ts.emplace_back([&, t] {
            for (int i = 0; i < 1000; ++i) {
                same.observe(4);
                split.observe(static_cast<std::size_t>(t % 2));
            }
        });
    }
    for (auto& t : ts) {
        t.join();
    }
    EXPECT_EQ(same.value(), std::optional<std::size_t>(4));
    EXPECT_TRUE(split.observed());
    EXPECT_EQ(split.value(), std::nullopt);
}

namespace {
auto pubStat() -> sTopicStat {
    sTopicStat s;
    s.topic = "/scan";
    s.pub_inter_count = 100;
    s.pub_inter_hz = 20.0;
    return s;
}
}  // namespace

TEST(DomainIdField, TextHeaderCarriesItAfterWindowS) {
    const std::string got = formatWindow({pubStat()}, {"/lidar"}, 1782887153899445923LL, 5.0,
                                         /*emit_idle=*/false, {}, nullptr,
                                         std::optional<std::size_t>(7));
    EXPECT_EQ(got,
              "# ts_ns=1782887153899445923 window_s=5.000 domain_id=7\n"
              "TOPIC /scan 20.000000\n"
              "NODE /lidar\n"
              "\n");
}

TEST(DomainIdField, UnknownLeavesTheTextHeaderUnchanged) {
    const std::string got = formatWindow({pubStat()}, {}, 1LL, 5.0, false, {}, nullptr,
                                         std::nullopt);
    EXPECT_EQ(got.substr(0, got.find('\n')), "# ts_ns=1 window_s=5.000");
}

TEST(DomainIdField, JsonlCarriesItAsANumberBeforePartial) {
    const std::string got = formatWindowJsonl({pubStat()}, {}, 42LL, 5.0, false, {}, nullptr,
                                              /*partial=*/true, std::optional<std::size_t>(0));
    EXPECT_EQ(got,
              "{\"ts_ns\":\"42\",\"window_s\":5.000,\"domain_id\":0,\"partial\":true,"
              "\"topics\":[{\"topic\":\"/scan\",\"pub_inter_hz\":20.000000,"
              "\"pub_intra_hz\":0.000000}],\"nodes\":[],\"warns\":[]}\n");
}

TEST(DomainIdField, UnknownLeavesJsonlUnchanged) {
    const std::string with = formatWindowJsonl({pubStat()}, {}, 42LL, 5.0, false, {}, nullptr,
                                               false, std::nullopt);
    const std::string without = formatWindowJsonl({pubStat()}, {}, 42LL, 5.0, false);
    EXPECT_EQ(with, without);
    EXPECT_EQ(with.find("domain_id"), std::string::npos);
}

// The C++ reader (pulse-check, pulse_bridge) predates the field and must keep reading windows
// that carry it, in both formats: sscanf ignores the header's trailing field, and the jsonl
// parser skips an unknown top-level key.
TEST(DomainIdField, LogReaderReadsWindowsThatCarryIt) {
    const std::string text = formatWindow({pubStat()}, {"/lidar"}, 11LL, 2.0, false, {}, nullptr,
                                          std::optional<std::size_t>(3));
    const std::string jsonl = formatWindowJsonl({pubStat()}, {"/lidar"}, 12LL, 2.0, false, {},
                                                nullptr, false, std::optional<std::size_t>(3));
    const auto windows = parseLog(text + jsonl);
    ASSERT_EQ(windows.size(), 2u);
    for (const auto& w : windows) {
        EXPECT_DOUBLE_EQ(w.window_s, 2.0);
        ASSERT_EQ(w.stats.size(), 1u);
        EXPECT_EQ(w.stats[0].topic, "/scan");
        EXPECT_DOUBLE_EQ(w.stats[0].pub_inter_hz, 20.0);
        ASSERT_EQ(w.nodes.size(), 1u);
    }
    EXPECT_EQ(windows[0].ts_ns, 11LL);
    EXPECT_EQ(windows[1].ts_ns, 12LL);
}
