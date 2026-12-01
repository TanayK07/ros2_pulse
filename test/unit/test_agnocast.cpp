// Copyright 2026 ros2_pulse contributors
//
// Unit tests for agnocast counting. agnocast (autowarefoundation/agnocast) moves messages
// through shared memory and never reaches the rcl / rmw / rclcpp tracepoints; libagnocast.so
// fires its own ros_trace_agnocast_* hooks instead, which the probe interposes and feeds to the
// registry entry points tested here. No kernel module, no agnocast install: the hooks carry
// plain handles and ids, so the registry is driven with synthetic ones. Registers into the
// shared test binary (no main()).
//
// Contract pinned here:
//  - An agnocast publish / delivery counts into the inter total AND its agnocast subset.
//  - Callback subscriptions are named by pid_callback_info_id (agnocast_create_callable);
//    take subscriptions by their object (agnocast_take), with a re-take of the same entry
//    (take(allow_same_message=true)) not counted twice.
//  - Unknown handles / ids never invent a topic.
//  - The agnocast subset is ABSENT from the output when zero (text and jsonl), so every
//    agnocast-free log stays byte-identical.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include "ros2_pulse/core/log_reader.hpp"
#include "ros2_pulse/core/topic_registry.hpp"
#include "ros2_pulse/core/window_format.hpp"

using ros2_pulse::core::eEndpointSide;
using ros2_pulse::core::formatWindow;
using ros2_pulse::core::formatWindowJsonl;
using ros2_pulse::core::parseLog;
using ros2_pulse::core::sEndpointStat;
using ros2_pulse::core::sTopicStat;
using ros2_pulse::core::TopicRegistry;

namespace {

const void* H(uintptr_t v) { return reinterpret_cast<const void*>(v); }

auto findTopic(const std::vector<sTopicStat>& v, const std::string& t) -> const sTopicStat* {
    for (const auto& s : v) {
        if (s.topic == t) return &s;
    }
    return nullptr;
}

// agnocast's id shape: (pid << 32) | callback_info_id.
constexpr uint64_t CbId(uint32_t pid, uint32_t n) {
    return (static_cast<uint64_t>(pid) << 32) | n;
}

}  // namespace

// ---- registry ----

TEST(AgnocastRegistry, PublishCountsTotalAndSubset) {
    TopicRegistry reg;
    reg.onPublisherInit(H(0x10), nullptr, "/cloud");
    for (int i = 0; i < 20; ++i) reg.onAgnocastPublish(H(0x10));
    auto snap = reg.snapshot(2.0);
    const auto* s = findTopic(snap, "/cloud");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->pub_inter_count, 20u);
    EXPECT_EQ(s->pub_agnocast_count, 20u);
    EXPECT_DOUBLE_EQ(s->pub_inter_hz, 10.0);
    EXPECT_DOUBLE_EQ(s->pub_agnocast_hz, 10.0);
    EXPECT_EQ(s->pub_intra_count, 0u);
    EXPECT_EQ(s->recv_agnocast_count, 0u);
    EXPECT_TRUE(TopicRegistry::shouldEmitTopic(*s, false));
}

TEST(AgnocastRegistry, CallbackDeliveryCountsById) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x20), nullptr, "/cloud", CbId(4242, 1));
    for (int i = 0; i < 15; ++i) reg.onAgnocastCallable(CbId(4242, 1));
    auto snap = reg.snapshot(5.0);
    const auto* s = findTopic(snap, "/cloud");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 15u);
    EXPECT_EQ(s->recv_agnocast_count, 15u);
    EXPECT_DOUBLE_EQ(s->recv_agnocast_hz, 3.0);
    EXPECT_TRUE(s->recv_endpoint_seen);
}

// A proven agnocast subscription whose upstream stops reads RECV 0.0, like any other
// (KNOWN_ISSUES #12).
TEST(AgnocastRegistry, StalledCallbackSubscriptionStaysVisible) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x20), nullptr, "/cloud", CbId(1, 7));
    reg.onAgnocastCallable(CbId(1, 7));
    (void)reg.snapshot(1.0);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/cloud");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 0u);
    EXPECT_TRUE(TopicRegistry::shouldEmitRecv(*s));
}

TEST(AgnocastRegistry, TwoCallbackSubscriptionsKeepTheirOwnCounts) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x20), nullptr, "/a", CbId(9, 1));
    reg.onAgnocastSubscriptionInit(H(0x30), nullptr, "/b", CbId(9, 2));
    for (int i = 0; i < 3; ++i) reg.onAgnocastCallable(CbId(9, 1));
    for (int i = 0; i < 5; ++i) reg.onAgnocastCallable(CbId(9, 2));
    auto snap = reg.snapshot(1.0);
    ASSERT_NE(findTopic(snap, "/a"), nullptr);
    ASSERT_NE(findTopic(snap, "/b"), nullptr);
    EXPECT_EQ(findTopic(snap, "/a")->recv_agnocast_count, 3u);
    EXPECT_EQ(findTopic(snap, "/b")->recv_agnocast_count, 5u);
}

// TakeSubscription: id 0 at init, counted per taken entry. take(allow_same_message=true) hands
// back the newest entry again while nothing newer arrived, which is not a new message.
TEST(AgnocastRegistry, TakeCountsDistinctEntriesOnly) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x40), nullptr, "/cloud", 0);
    reg.onAgnocastTake(H(0x40), 1);
    reg.onAgnocastTake(H(0x40), 1);  // same entry again
    reg.onAgnocastTake(H(0x40), 2);
    reg.onAgnocastTake(H(0x40), 2);
    reg.onAgnocastTake(H(0x40), 2);
    reg.onAgnocastTake(H(0x40), 3);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/cloud");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 3u);
    EXPECT_EQ(s->recv_agnocast_count, 3u);
    EXPECT_TRUE(s->recv_endpoint_seen);
}

// Entry 0 is a real first entry, not "nothing taken" (the probe layer filters null messages).
TEST(AgnocastRegistry, TakeOfFirstEntryCounts) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x40), nullptr, "/cloud", 0);
    reg.onAgnocastTake(H(0x40), 0);
    auto snap = reg.snapshot(1.0);
    ASSERT_NE(findTopic(snap, "/cloud"), nullptr);
    EXPECT_EQ(findTopic(snap, "/cloud")->recv_agnocast_count, 1u);
}

// A take subscription's id 0 is never a callback id, and a callback subscription's object is
// never a take target: each path only resolves its own kind.
TEST(AgnocastRegistry, CallbackAndTakePathsDoNotCrossResolve) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x40), nullptr, "/take", 0);
    reg.onAgnocastSubscriptionInit(H(0x50), nullptr, "/cb", CbId(3, 1));
    reg.onAgnocastCallable(0);
    reg.onAgnocastTake(H(0x50), 5);
    auto snap = reg.snapshot(1.0);
    for (const char* t : {"/take", "/cb"}) {
        const auto* s = findTopic(snap, t);
        ASSERT_NE(s, nullptr) << t;
        EXPECT_EQ(s->recv_inter_count, 0u) << t;
        EXPECT_EQ(s->recv_agnocast_count, 0u) << t;
        EXPECT_FALSE(s->recv_endpoint_seen) << t;
    }
}

TEST(AgnocastRegistry, UnknownAndNullIgnored) {
    TopicRegistry reg;
    reg.onAgnocastPublish(H(0x99));
    reg.onAgnocastPublish(nullptr);
    reg.onAgnocastCallable(CbId(1, 1));
    reg.onAgnocastCallable(0);
    reg.onAgnocastTake(H(0x98), 1);
    reg.onAgnocastTake(nullptr, 1);
    reg.onAgnocastSubscriptionInit(nullptr, nullptr, "/x", CbId(1, 2));
    reg.onAgnocastSubscriptionInit(H(0x97), nullptr, nullptr, CbId(1, 3));
    reg.onAgnocastCallable(CbId(1, 2));
    reg.onAgnocastCallable(CbId(1, 3));
    EXPECT_TRUE(reg.snapshot(1.0).empty());
}

TEST(AgnocastRegistry, SnapshotResetsAgnocastCounts) {
    TopicRegistry reg;
    reg.onPublisherInit(H(0x10), nullptr, "/cloud");
    reg.onAgnocastSubscriptionInit(H(0x20), nullptr, "/cloud", CbId(2, 1));
    reg.onAgnocastPublish(H(0x10));
    reg.onAgnocastCallable(CbId(2, 1));
    (void)reg.snapshot(1.0);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/cloud");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->pub_agnocast_count, 0u);
    EXPECT_EQ(s->recv_agnocast_count, 0u);
    EXPECT_EQ(s->pub_inter_count, 0u);
    EXPECT_EQ(s->recv_inter_count, 0u);
}

// agnocast endpoints are attributed to their node: an rclcpp::Node passes its rcl node handle
// (named by rcl_node_init), an agnocast::Node its own base address (agnocast_node_init, fed to
// the same onNodeInit). Agnocast-only traffic keeps the node alive.
TEST(AgnocastRegistry, EndpointsAttributedToNodes) {
    TopicRegistry reg(/*quiet_windows=*/1);
    reg.onNodeInit(H(0x1), "lidar", "/sensing");      // rcl node handle (rclcpp::Node)
    reg.onNodeInit(H(0x2), "filter", "/perception");  // agnocast::Node base
    reg.onPublisherInit(H(0x10), H(0x1), "/points");
    reg.onAgnocastSubscriptionInit(H(0x20), H(0x2), "/points", CbId(5, 1));
    reg.onAgnocastPublish(H(0x10));
    reg.onAgnocastCallable(CbId(5, 1));
    auto win = reg.snapshotWindow(1.0);
    ASSERT_EQ(win.endpoints.size(), 2u);
    for (const auto& e : win.endpoints) {
        EXPECT_EQ(e.agnocast_count, 1u);
        EXPECT_DOUBLE_EQ(e.agnocast_hz, 1.0);
        EXPECT_EQ(e.node, e.side == eEndpointSide::kPub ? "/sensing/lidar" : "/perception/filter");
    }
    EXPECT_EQ(reg.activeNodes().size(), 2u);
}

// The agnocast ROS 2 bridge in one process: the agnocast subscription and the rclcpp
// publisher it republishes through are two endpoints. Each counts its own message once; only
// the agnocast side carries the subset.
TEST(AgnocastRegistry, BridgeRepublishIsASeparateEndpoint) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x20), nullptr, "/points", CbId(6, 1));
    reg.onPublisherInit(H(0x30), nullptr, "/points");  // the bridge's rcl publisher
    for (int i = 0; i < 4; ++i) {
        reg.onAgnocastCallable(CbId(6, 1));
        reg.onPublish(H(0x30));
    }
    auto win = reg.snapshotWindow(1.0);
    const auto* s = findTopic(win.topics, "/points");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 4u);
    EXPECT_EQ(s->recv_agnocast_count, 4u);
    EXPECT_EQ(s->pub_inter_count, 4u);
    EXPECT_EQ(s->pub_agnocast_count, 0u);
    ASSERT_EQ(win.endpoints.size(), 2u);
}

// A recycled subscription object (destroyed, address reused for a new subscription on another
// topic) re-homes the endpoint; the same entry id on the new life counts again.
TEST(AgnocastRegistry, RecycledTakeSubscriptionRestartsEntryTracking) {
    TopicRegistry reg;
    reg.onAgnocastSubscriptionInit(H(0x40), nullptr, "/old", 0);
    reg.onAgnocastTake(H(0x40), 7);
    (void)reg.snapshot(1.0);
    reg.onAgnocastSubscriptionInit(H(0x40), nullptr, "/new", 0);
    reg.onAgnocastTake(H(0x40), 7);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/new");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_agnocast_count, 1u);
    EXPECT_TRUE(s->recv_endpoint_seen);
}

TEST(AgnocastRegistry, FeedsGapTracking) {
    TopicRegistry reg;
    reg.setGapTracking(true);
    reg.onAgnocastSubscriptionInit(H(0x20), nullptr, "/cloud", CbId(8, 1));
    reg.onAgnocastCallable(CbId(8, 1));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    reg.onAgnocastCallable(CbId(8, 1));
    auto snap = reg.snapshot(1.0, /*fold_open_gap=*/false);
    const auto* s = findTopic(snap, "/cloud");
    ASSERT_NE(s, nullptr);
    EXPECT_TRUE(s->has_recv_max_dt);
    EXPECT_GE(s->recv_max_dt_ms, 1.0);
}

TEST(AgnocastRegistry, ConcurrentDeliveriesExact) {
    TopicRegistry reg;
    reg.onPublisherInit(H(0x10), nullptr, "/cloud");
    reg.onAgnocastSubscriptionInit(H(0x20), nullptr, "/cloud", CbId(11, 1));
    constexpr int kThreads = 4;
    constexpr int kPer = 5000;
    std::vector<std::thread> ts;
    for (int t = 0; t < kThreads; ++t) {
        ts.emplace_back([&reg] {
            for (int i = 0; i < kPer; ++i) {
                reg.onAgnocastPublish(H(0x10));
                reg.onAgnocastCallable(CbId(11, 1));
            }
        });
    }
    for (auto& t : ts) t.join();
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/cloud");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->pub_agnocast_count, static_cast<uint64_t>(kThreads * kPer));
    EXPECT_EQ(s->recv_agnocast_count, static_cast<uint64_t>(kThreads * kPer));
}

// ---- output ----

namespace {

auto agnocastStat() -> sTopicStat {
    sTopicStat s;
    s.topic = "/points";
    s.pub_inter_count = 20;
    s.pub_inter_hz = 10.0;
    s.pub_agnocast_count = 20;
    s.pub_agnocast_hz = 10.0;
    s.recv_inter_count = 18;
    s.recv_inter_hz = 9.0;
    s.recv_endpoint_seen = true;
    s.recv_agnocast_count = 18;
    s.recv_agnocast_hz = 9.0;
    return s;
}

auto agnocastEndpoint() -> sEndpointStat {
    sEndpointStat e;
    e.topic = "/points";
    e.node = "/lidar";
    e.side = eEndpointSide::kPub;
    e.id = 3;
    e.inter_count = 20;
    e.inter_hz = 10.0;
    e.agnocast_count = 20;
    e.agnocast_hz = 10.0;
    return e;
}

}  // namespace

TEST(AgnocastFormat, TextLinesExactBytes) {
    const std::vector<sEndpointStat> eps{agnocastEndpoint()};
    const std::string out = formatWindow({agnocastStat()}, {"/lidar"}, 7LL, 2.0, false, {}, &eps);
    EXPECT_EQ(out,
              "# ts_ns=7 window_s=2.000\n"
              "TOPIC /points 10.000000\n"
              "AGNOCAST /points pub hz=10.000000\n"
              "RECV /points inter=9.000000 intra=0.000000\n"
              "AGNOCAST /points recv hz=9.000000\n"
              "NODE /lidar\n"
              "EP /points pub id=3 node=/lidar inter=10.000000 intra=0.000000 "
              "agnocast_hz=10.000000\n"
              "\n");
}

TEST(AgnocastFormat, TextNothingWhenZero) {
    sTopicStat s = agnocastStat();
    s.pub_agnocast_count = 0;
    s.recv_agnocast_count = 0;
    sEndpointStat e = agnocastEndpoint();
    e.agnocast_count = 0;
    const std::vector<sEndpointStat> eps{e};
    const std::string out = formatWindow({s}, {}, 7LL, 2.0, false, {}, &eps);
    EXPECT_EQ(out.find("AGNOCAST"), std::string::npos) << out;
    EXPECT_EQ(out.find("agnocast"), std::string::npos) << out;
}

TEST(AgnocastFormat, JsonlKeysExactBytes) {
    const std::string out = formatWindowJsonl({agnocastStat()}, {}, 7LL, 2.0, false);
    EXPECT_EQ(out,
              "{\"ts_ns\":\"7\",\"window_s\":2.000,\"topics\":[{\"topic\":\"/points\","
              "\"pub_inter_hz\":10.000000,\"pub_intra_hz\":0.000000,"
              "\"recv_inter_hz\":9.000000,\"recv_intra_hz\":0.000000,"
              "\"recv_endpoint_seen\":true,"
              "\"pub_agnocast_hz\":10.000000,\"recv_agnocast_hz\":9.000000}],"
              "\"nodes\":[],\"warns\":[]}\n");
}

TEST(AgnocastFormat, JsonlKeysAbsentWhenZero) {
    sTopicStat s = agnocastStat();
    s.recv_agnocast_count = 0;
    sEndpointStat e = agnocastEndpoint();
    e.agnocast_count = 0;
    const std::vector<sEndpointStat> eps{e};
    const std::string out = formatWindowJsonl({s}, {}, 7LL, 2.0, false, {}, &eps);
    EXPECT_NE(out.find("\"pub_agnocast_hz\":10.000000"), std::string::npos) << out;
    EXPECT_EQ(out.find("recv_agnocast_hz"), std::string::npos) << out;
    EXPECT_EQ(out.find("\"agnocast_hz\""), std::string::npos) << out;
}

TEST(AgnocastFormat, LogReaderRoundTripsBothFormats) {
    const std::vector<sEndpointStat> eps{agnocastEndpoint()};
    for (const std::string& text :
         {formatWindow({agnocastStat()}, {}, 7LL, 2.0, false, {}, &eps),
          formatWindowJsonl({agnocastStat()}, {}, 7LL, 2.0, false, {}, &eps)}) {
        auto windows = parseLog(text);
        ASSERT_EQ(windows.size(), 1u) << text;
        const auto* p = findTopic(windows[0].stats, "/points");
        ASSERT_NE(p, nullptr) << text;
        EXPECT_DOUBLE_EQ(p->pub_agnocast_hz, 10.0) << text;
        EXPECT_DOUBLE_EQ(p->recv_agnocast_hz, 9.0) << text;
        EXPECT_DOUBLE_EQ(p->pub_inter_hz, 10.0) << text;
        ASSERT_EQ(windows[0].endpoints.size(), 1u) << text;
        EXPECT_DOUBLE_EQ(windows[0].endpoints[0].agnocast_hz, 10.0) << text;
    }
}
