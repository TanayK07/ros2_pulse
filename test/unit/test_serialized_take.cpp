// Copyright 2026 ros2_pulse contributors
//
// Unit tests for serialized-take counting. The probe wraps rcl_take_serialized_message because
// on Humble a serialized take reaches no hook it counts: rclcpp's GenericSubscription (rosbag2
// recording, create_generic_subscription) fires no rclcpp init tracepoint and no
// callback_start, and the rmw fires no rmw_take inside a serialized take. On Jazzy+ both fire,
// so the wrapper must count nothing there. Registers into the shared test binary (no main()).
//
// Contract pinned here:
//  - The wrapper learns once per process whether the rmw fires rmw_take (taken) inside the
//    serialized take; a failed or empty take teaches nothing.
//  - The registry counts a serialized take into recv_inter only for a subscription that is not
//    rclcpp-owned (rclcpp-owned ones are counted at callback_start).
//  - Every distro shape (Humble and Jazzy+, GenericSubscription, typed serialized rclcpp
//    subscription, rclpy raw subscription) counts each delivery exactly once.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "ros2_pulse/core/loan.hpp"
#include "ros2_pulse/core/serialized_take.hpp"
#include "ros2_pulse/core/topic_registry.hpp"

using ros2_pulse::core::countSerializedTake;
using ros2_pulse::core::eLoanTracepoint;
using ros2_pulse::core::eSerializedTakeTracepoint;
using ros2_pulse::core::forwardSerializedTake;
using ros2_pulse::core::loanTracepointMode;
using ros2_pulse::core::noteRclPublishTracepoint;
using ros2_pulse::core::noteRmwTakeTracepoint;
using ros2_pulse::core::resetLoanTracepointModeForTest;
using ros2_pulse::core::resetSerializedTakeModeForTest;
using ros2_pulse::core::serializedTakeTracepointMode;
using ros2_pulse::core::SerializedTakeScope;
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

// rcl return codes the wrapper sees (rcl/types.h, identical on humble..rolling).
constexpr int32_t kRclRetOk = 0;
constexpr int32_t kRclRetError = 1;
constexpr int32_t kRclRetSubscriptionTakeFailed = 401;

// What the probe's rcl_take_serialized_message wrapper does around the real call, with the real
// call simulated: an rmw that fires rmw_take inside it (Jazzy+) reaches onTake and the latch
// first, exactly as ros_trace_rmw_take does in the probe.
void serializedTake(TopicRegistry& reg, uintptr_t rcl, uintptr_t rmw, bool rmw_fires_take) {
    bool counted_by_tracepoint = false;
    const int32_t ret = forwardSerializedTake(
        [&] {
            if (rmw_fires_take) {
                reg.onTake(H(rmw), /*taken=*/true);
                noteRmwTakeTracepoint(true);
            }
            return kRclRetOk;
        },
        counted_by_tracepoint);
    if (countSerializedTake(ret) && !counted_by_tracepoint) {
        reg.onSerializedTake(H(rcl));
    }
}

// rcl_subscription_init only: an rclpy subscription, or Humble's GenericSubscription.
void initUnownedSub(TopicRegistry& reg, uintptr_t rcl, uintptr_t rmw, const char* topic) {
    reg.onSubscriptionInit(H(rcl), nullptr, topic, H(rmw));
}

// rcl init, then rclcpp_subscription_init and callback_added: a typed rclcpp subscription on
// any distro, or Jazzy+'s GenericSubscription.
void initRclcppSub(TopicRegistry& reg, uintptr_t rcl, uintptr_t rmw, uintptr_t sub, uintptr_t cb,
                   const char* topic) {
    reg.onSubscriptionInit(H(rcl), nullptr, topic, H(rmw));
    reg.onRclcppSubscriptionInit(H(sub), H(rcl));
    reg.onCallbackAdded(H(cb), H(sub));
}

}  // namespace

// ---- when does a wrapper call count ----

TEST(SerializedTakePredicate, CountsOnlyOnOk) {
    EXPECT_TRUE(countSerializedTake(kRclRetOk));
    EXPECT_FALSE(countSerializedTake(kRclRetSubscriptionTakeFailed));
    EXPECT_FALSE(countSerializedTake(kRclRetError));
}

// ---- latch: did the rmw fire rmw_take inside the serialized take ----

TEST(SerializedTakeLatch, HumbleRmwSilentLearnsSilent) {
    resetSerializedTakeModeForTest();
    bool counted = true;
    EXPECT_EQ(forwardSerializedTake([] { return kRclRetOk; }, counted), kRclRetOk);
    EXPECT_FALSE(counted);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kSilent);
    counted = true;
    forwardSerializedTake([] { return kRclRetOk; }, counted);  // cached path
    EXPECT_FALSE(counted);
}

TEST(SerializedTakeLatch, JazzyRmwFiresLearnsFires) {
    resetSerializedTakeModeForTest();
    bool counted = false;
    forwardSerializedTake([] { noteRmwTakeTracepoint(true); return kRclRetOk; }, counted);
    EXPECT_TRUE(counted);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kFires);
    counted = false;
    forwardSerializedTake([] { return kRclRetOk; }, counted);  // cached: no latch needed
    EXPECT_TRUE(counted);
}

// rmw_take fires for empty attempts too, with taken=false; only a taken message is evidence.
TEST(SerializedTakeLatch, UntakenRmwTakeIsNotEvidence) {
    resetSerializedTakeModeForTest();
    bool counted = true;
    forwardSerializedTake([] { noteRmwTakeTracepoint(false); return kRclRetOk; }, counted);
    EXPECT_FALSE(counted);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kSilent);
}

// An empty take (nothing available) or an error teaches nothing; the next success does.
TEST(SerializedTakeLatch, FailedTakeTeachesNothing) {
    resetSerializedTakeModeForTest();
    bool counted = true;
    EXPECT_EQ(forwardSerializedTake([] { return kRclRetSubscriptionTakeFailed; }, counted),
              kRclRetSubscriptionTakeFailed);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kUnknown);
    forwardSerializedTake([] { return kRclRetError; }, counted);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kUnknown);
    forwardSerializedTake([] { noteRmwTakeTracepoint(true); return kRclRetOk; }, counted);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kFires);
}

// A typed take on this thread (or any thread) outside a serialized take is not evidence.
TEST(SerializedTakeLatch, RmwTakeOutsideScopeIgnored) {
    resetSerializedTakeModeForTest();
    noteRmwTakeTracepoint(true);
    {
        SerializedTakeScope scope;
        EXPECT_FALSE(scope.tracepointFired());
    }
    noteRmwTakeTracepoint(true);
    bool counted = true;
    forwardSerializedTake([] { return kRclRetOk; }, counted);
    EXPECT_FALSE(counted);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kSilent);
}

// The serialized-take latch and the loaned-publish latch never feed each other.
TEST(SerializedTakeLatch, IndependentOfLoanLatch) {
    resetSerializedTakeModeForTest();
    resetLoanTracepointModeForTest();
    bool counted = true;
    forwardSerializedTake([] { noteRclPublishTracepoint(); return kRclRetOk; }, counted);
    EXPECT_FALSE(counted);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kSilent);
    EXPECT_EQ(loanTracepointMode(), eLoanTracepoint::kUnknown);
}

// Two threads learning at once: the first CAS wins and the loser defers to it.
TEST(SerializedTakeLatch, ConcurrentLearnersAgree) {
    resetSerializedTakeModeForTest();
    bool counted_outer = false;
    forwardSerializedTake(
        [] {
            std::thread([] {
                bool other = true;
                forwardSerializedTake([] { return kRclRetOk; }, other);  // learns "silent"
                EXPECT_FALSE(other);
            }).join();
            noteRmwTakeTracepoint(true);
            return kRclRetOk;
        },
        counted_outer);
    // The outer observation (fired) lost the CAS to the inner (silent) one and defers to it.
    EXPECT_FALSE(counted_outer);
    EXPECT_EQ(serializedTakeTracepointMode(), eSerializedTakeTracepoint::kSilent);
}

TEST(SerializedTakeLatch, LearningGateReturnsToZero) {
    resetSerializedTakeModeForTest();
    bool counted = false;
    forwardSerializedTake([] { return kRclRetOk; }, counted);
    EXPECT_EQ(ros2_pulse::core::detail::g_ser_learning.load(), 0);
    forwardSerializedTake([] { return kRclRetOk; }, counted);
    EXPECT_EQ(ros2_pulse::core::detail::g_ser_learning.load(), 0);
}

// ---- registry ----

// Humble's GenericSubscription: rcl_subscription_init only, so the serialized take is its one
// receive signal.
TEST(SerializedTakeRegistry, UnownedSubscriptionCounted) {
    TopicRegistry reg;
    initUnownedSub(reg, 0x20, 0x21, "/chatter");
    for (int i = 0; i < 50; ++i) reg.onSerializedTake(H(0x20));
    auto snap = reg.snapshot(5.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 50u);
    EXPECT_DOUBLE_EQ(s->recv_inter_hz, 10.0);
    EXPECT_EQ(s->recv_intra_count, 0u);
    EXPECT_EQ(s->pub_inter_count, 0u);
}

// An rclcpp-owned serialized subscription is counted at callback_start; the take adds nothing.
TEST(SerializedTakeRegistry, RclcppOwnedSubscriptionNotCountedTwice) {
    TopicRegistry reg;
    initRclcppSub(reg, 0x20, 0x21, 0x22, 0x23, "/chatter");
    for (int i = 0; i < 40; ++i) {
        reg.onSerializedTake(H(0x20));
        reg.onCallbackStart(H(0x23), false);
    }
    auto snap = reg.snapshot(4.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 40u);
}

// The verdict is cached per thread, keyed by the subscription epoch: ownership marked after a
// cached "count it" verdict is honoured on the very next take.
TEST(SerializedTakeRegistry, OwnershipMarkedLaterInvalidatesCachedVerdict) {
    TopicRegistry reg;
    initUnownedSub(reg, 0x20, 0x21, "/chatter");
    reg.onSerializedTake(H(0x20));
    reg.onSerializedTake(H(0x20));  // served from the thread-local cache
    reg.onRclcppSubscriptionInit(H(0x22), H(0x20));
    reg.onSerializedTake(H(0x20));
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 2u);
}

TEST(SerializedTakeRegistry, UnknownAndNullHandlesIgnored) {
    TopicRegistry reg;
    reg.onSerializedTake(H(0x99));
    reg.onSerializedTake(H(0x99));  // cached miss
    reg.onSerializedTake(nullptr);
    EXPECT_TRUE(reg.snapshot(1.0).empty());
}

// A handle first seen unknown (cached miss) that is later initialized is counted from then on.
TEST(SerializedTakeRegistry, LateInitAfterCachedMissCounts) {
    TopicRegistry reg;
    reg.onSerializedTake(H(0x20));
    initUnownedSub(reg, 0x20, 0x21, "/chatter");
    reg.onSerializedTake(H(0x20));
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 1u);
}

// The first serialized take proves the endpoint, so a stalled recorder reads RECV 0.0 instead
// of vanishing (KNOWN_ISSUES #12).
TEST(SerializedTakeRegistry, ProvesEndpointForStallVisibility) {
    TopicRegistry reg;
    initUnownedSub(reg, 0x20, 0x21, "/chatter");
    reg.onSerializedTake(H(0x20));
    (void)reg.snapshot(1.0);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 0u);
    EXPECT_TRUE(TopicRegistry::shouldEmitRecv(*s));
}

// A destroyed subscription whose rcl handle address is reused for another topic counts there.
TEST(SerializedTakeRegistry, RecycledHandleCountsUnderNewTopic) {
    TopicRegistry reg;
    initUnownedSub(reg, 0x20, 0x21, "/old");
    reg.onSerializedTake(H(0x20));
    reg.onSubscriptionFini(H(0x20));
    (void)reg.snapshot(1.0);
    initUnownedSub(reg, 0x20, 0x31, "/new");
    for (int i = 0; i < 3; ++i) reg.onSerializedTake(H(0x20));
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/new");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 3u);
}

// With gap tracking on, a counted serialized take is a receive arrival like any other.
TEST(SerializedTakeRegistry, FeedsGapTracking) {
    TopicRegistry reg;
    reg.setGapTracking(true);
    initUnownedSub(reg, 0x20, 0x21, "/chatter");
    reg.onSerializedTake(H(0x20));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    reg.onSerializedTake(H(0x20));
    auto snap = reg.snapshot(1.0, /*fold_open_gap=*/false);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_TRUE(s->has_recv_max_dt);
    EXPECT_GE(s->recv_max_dt_ms, 1.0);
}

// ---- every distro shape counts each delivery exactly once ----

// Humble: no rmw_take inside the serialized take.
TEST(SerializedTakeDistro, HumbleGenericSubscriptionCountedOnce) {
    resetSerializedTakeModeForTest();
    TopicRegistry reg;
    initUnownedSub(reg, 0x20, 0x21, "/chatter");  // no rclcpp init tracepoint on Humble
    for (int i = 0; i < 25; ++i) serializedTake(reg, 0x20, 0x21, /*rmw_fires_take=*/false);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 25u);
}

TEST(SerializedTakeDistro, HumbleTypedSerializedRclcppCountedOnce) {
    resetSerializedTakeModeForTest();
    TopicRegistry reg;
    initRclcppSub(reg, 0x20, 0x21, 0x22, 0x23, "/chatter");
    for (int i = 0; i < 25; ++i) {
        serializedTake(reg, 0x20, 0x21, false);
        reg.onCallbackStart(H(0x23), false);  // AnySubscriptionCallback::dispatch
    }
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 25u);
}

TEST(SerializedTakeDistro, HumbleRclpyRawCountedOnce) {
    resetSerializedTakeModeForTest();
    TopicRegistry reg;
    initUnownedSub(reg, 0x20, 0x21, "/chatter");
    for (int i = 0; i < 25; ++i) serializedTake(reg, 0x20, 0x21, false);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 25u);
}

// Jazzy+: GenericSubscription is rclcpp-owned and fires callback_start; the rmw fires rmw_take.
TEST(SerializedTakeDistro, JazzyGenericSubscriptionCountedOnce) {
    resetSerializedTakeModeForTest();
    TopicRegistry reg;
    initRclcppSub(reg, 0x20, 0x21, 0x22, 0x23, "/chatter");
    for (int i = 0; i < 25; ++i) {
        serializedTake(reg, 0x20, 0x21, /*rmw_fires_take=*/true);
        reg.onCallbackStart(H(0x23), false);
    }
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 25u);
}

// Jazzy+ rclpy raw: onTake counts it, so the wrapper must stand down.
TEST(SerializedTakeDistro, JazzyRclpyRawCountedOnce) {
    resetSerializedTakeModeForTest();
    TopicRegistry reg;
    initUnownedSub(reg, 0x20, 0x21, "/chatter");
    for (int i = 0; i < 25; ++i) serializedTake(reg, 0x20, 0x21, true);
    auto snap = reg.snapshot(1.0);
    const auto* s = findTopic(snap, "/chatter");
    ASSERT_NE(s, nullptr);
    EXPECT_EQ(s->recv_inter_count, 25u);
}
