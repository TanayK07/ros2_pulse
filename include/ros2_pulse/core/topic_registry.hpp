// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#ifndef ROS2_PULSE__CORE__TOPIC_REGISTRY_HPP_
#define ROS2_PULSE__CORE__TOPIC_REGISTRY_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ros2_pulse::core {

struct sNode;
struct sTopicCounter;

/// Which side of a topic an endpoint sits on: a publisher handle or a subscription handle.
enum class eEndpointSide : uint8_t { kPub, kRecv };

/// @brief Lock-free running moments of one per-message duration stream (the inter-arrival
/// period; the message age has its own signed sAgeAcc), drained once per window. Only fed while
/// gap tracking is on.
///
/// Sums are in whole MICROSECONDS so the sum of squares fits a uint64 for any realistic window
/// (each sample is clamped to kMaxSampleUs, ~36 min); both sums use the same quantized value, so
/// the variance they give is the variance of the samples plus at most 1/12 us^2. The minimum is
/// kept in nanoseconds, exact. UINT64_MAX in min_ns means "no sample yet".
struct sDurationAcc {
    static constexpr uint64_t kMaxSampleUs = 1ULL << 31;
    std::atomic<uint64_t> n{0};
    std::atomic<uint64_t> sum_us{0};
    std::atomic<uint64_t> sumsq_us2{0};
    std::atomic<uint64_t> min_ns{UINT64_MAX};
};

/// @brief Lock-free running moments of the message age, which is SIGNED (a remote publisher's
/// clock can run ahead of ours) and can sit far from zero (minutes of skew between two hosts).
///
/// The sums are of (x - shift_us), shift_us being the endpoint's first age sample, set once by
/// CAS and never moved, so a large constant skew costs nothing: the squares only see the spread
/// around it. Whole microseconds, as in sDurationAcc. A square that wraps the uint64 (a sample
/// more than ~71 min from the shift, or a sum past 2^64 us^2) sets sumsq_overflow, which drops
/// the window's STDDEV instead of reporting a wrapped one; the mean, min and max stay exact.
struct sAgeAcc {
    static constexpr int64_t kNoShift = INT64_MIN;
    std::atomic<int64_t> shift_us{kNoShift};
    std::atomic<uint64_t> n{0};
    std::atomic<int64_t> sum_us{0};
    std::atomic<uint64_t> sumsq_us2{0};
    std::atomic<bool> sumsq_overflow{false};
    std::atomic<int64_t> min_ns{INT64_MAX};
    std::atomic<int64_t> max_ns{INT64_MIN};
};

/// @brief One publisher or subscription handle's running message counts (the hot-path target).
///
/// Every rcl publisher handle and every rcl subscription handle gets its own counter, so two
/// subscriptions on one topic in one process (a component container, or one node subscribing
/// twice) never share an increment or an inter-arrival stream (PR #68 / #70 reviews). The
/// per-topic numbers the TOPIC / RECV lines carry are summed from these at flush time, never on
/// the hot path, which stays one relaxed fetch_add on the handle's own counter.
///
/// Separate publish and receive endpoints also keep a same-process publisher and subscriber of
/// one topic from ever fetch_add'ing the same field (KNOWN_ISSUES.md #1).
struct sEndpointCounter {
    // Owning topic. Atomic only because a recycled handle re-homes its endpoint (under the
    // registry's write lock) while a hot-path gap update may be reading it; topics are never
    // freed, so a racing reader at worst updates the previous topic's merged gap once.
    std::atomic<sTopicCounter*> topic{nullptr};
    eEndpointSide side{eEndpointSide::kPub};  // fixed at creation
    // The fields below up to the atomics are written and read only under the registry's lock.
    uint32_t id{0};                    // process-unique, a fresh one on every (re)init
    const void* node_handle{nullptr};  // rcl node handle the init tracepoint carried
    sNode* node{nullptr};              // resolved owner; nullptr until its rcl_node_init is seen
    // Receive side: a message has been delivered here at least once, the per-endpoint twin of
    // sTopicCounter::recv_endpoint_seen (KNOWN_ISSUES #12).
    bool seen{false};
    // Destroyed: its rcl_publisher_fini / rcl_subscription_fini (or its node's rcl_node_fini)
    // was seen. Drained once more so its last counts reach the topic sum, then dropped from its
    // topic and node. The map entry stays: a recycled address re-homes it and clears this.
    bool retired{false};
    bool active_this_window{false};  // scratch for snapshot()'s node-liveness pass

    // pub:  rcl_publish | rclcpp_intra_publish (iron+) | loaned subset of inter (rcl wrapper).
    // recv: callback_start(intra=false) for rclcpp subscriptions, a successful rmw_take for
    //       every other rcl client (rclpy, rclc, ...), never both for one subscription, or a
    //       successful rcl_take_serialized_message where neither fires (Humble's rclcpp
    //       GenericSubscription, a Humble rclpy raw subscription) |
    //       callback_start(intra=true) | loaned subset of the total (rcl_take_loaned_message).
    std::atomic<uint64_t> inter{0};
    std::atomic<uint64_t> intra{0};
    std::atomic<uint64_t> loaned{0};
    // agnocast (zero-copy shared-memory IPC, autowarefoundation/agnocast) subset of inter: an
    // agnocast publish or delivery counts into inter AND here. Only agnocast endpoints (bound by
    // the ros_trace_agnocast_*_init hooks) ever see it.
    std::atomic<uint64_t> agnocast{0};
    // Receive side, agnocast TakeSubscription: the entry id of the last message taken, so a
    // take(allow_same_message=true) that hands back the same message again is not a new receive.
    // INT64_MIN means "nothing taken yet".
    std::atomic<int64_t> agnocast_last_entry{INT64_MIN};

    // This handle's own gap accumulator (ROADMAP R5), same contract as sTopicCounter's pairs.
    std::atomic<uint64_t> last_ns{0};
    std::atomic<uint64_t> max_dt_ns{0};  // reset per window by snapshot()

    // --- receive-side distributions for the /statistics bridge (gap tracking on only) ---
    // rclcpp's removed topic statistics published MINIMUM / STDDEV of the received message
    // period and the message age, per subscription. Kept per handle for the same reason as the
    // gap above: two subscriptions on one topic interleave their arrivals, and intervals taken
    // across the merged stream would read as a period of roughly T/2 with a large deviation
    // (PR #70 review). snapshot() pools them per topic (counts and sums add, min of the mins).
    sDurationAcc recv_dt;  // every interval that also feeds this handle's max_dt_ns
    // Message age at rmw_take: local CLOCK_REALTIME minus the DDS source timestamp, i.e. the
    // publish-to-take latency. DDS takes only: an intra-process delivery never reaches rmw_take,
    // though with a remote subscriber present the DDS copy rclcpp takes and then discards as
    // already delivered intra-process still does, and is sampled.
    sAgeAcc recv_age;
};

/// @brief One topic's process-wide record: its endpoints plus the merged-stream gap accumulators.
struct sTopicCounter {
    std::string topic;
    // Every endpoint (either side, any node) currently bound to this topic. Write-lock only.
    std::vector<sEndpointCounter*> endpoints;
    // True once a subscription for this topic has delivered at least once. Sticky, written only
    // under the registry's write lock; lets a later zero-traffic window emit an explicit RECV 0.0
    // line instead of dropping the topic (KNOWN_ISSUES #12).
    bool recv_endpoint_seen{false};

    // --- gap tracking (ROADMAP R5), only written when the registry has it enabled ---
    // Transport-merged, one accumulator per SIDE over every endpoint of the topic in this
    // process, so the topic-level JITTER line keeps measuring the gap between ANY two messages
    // on the topic exactly as it did before the per-endpoint split (a second, slower publisher
    // on a topic must not read as a stall). The per-handle view lives on sEndpointCounter.
    // A windowed mean cannot see a stall (a 400 ms freeze on a 50 Hz topic still averages
    // 46 Hz over 5 s), so the max inter-arrival gap is the window-length-independent detector.
    // Nanoseconds, integer: lock-free everywhere and exact.
    //
    // last_* is the timestamp of the previous arrival and is deliberately NOT reset by snapshot():
    // the first message of window N+1 must measure its gap back into window N, or a stall that
    // straddles a flush would be silently discarded, precisely the case this exists to catch.
    // 0 means "no arrival ever", which is how a never-active endpoint stays unreported.
    std::atomic<uint64_t> pub_last_ns{0};
    std::atomic<uint64_t> recv_last_ns{0};
    std::atomic<uint64_t> pub_max_dt_ns{0};   // reset per window by snapshot()
    std::atomic<uint64_t> recv_max_dt_ns{0};  // reset per window by snapshot()
};

/// @brief Snapshot of one sDurationAcc / sAgeAcc window, in milliseconds.
struct sDurationStats {
    uint64_t count{0};
    double mean_ms{0.0};
    double min_ms{0.0};
    double max_ms{0.0};
    double stddev_ms{0.0};  // population standard deviation, like libstatistics_collector
    // False when the window's sum of squares overflowed (sAgeAcc): the deviation is unknown,
    // which must not be reported as 0. The other fields stay valid.
    bool has_stddev{true};
};

/// @brief Aggregated, windowed view of one topic (returned by snapshot()).
struct sTopicStat {
    std::string topic;
    uint64_t pub_inter_count{0};
    uint64_t pub_intra_count{0};
    uint64_t recv_inter_count{0};
    uint64_t recv_intra_count{0};
    double pub_inter_hz{0.0};
    double pub_intra_hz{0.0};
    double recv_inter_hz{0.0};
    double recv_intra_hz{0.0};
    // Loaned subsets of the publish / receive totals (zero when no loan happened, and then
    // absent from both output formats).
    uint64_t pub_loaned_count{0};
    uint64_t recv_loaned_count{0};
    double pub_loaned_hz{0.0};
    double recv_loaned_hz{0.0};
    // agnocast subsets of the publish / receive inter totals (zero when no agnocast endpoint
    // carried traffic, and then absent from both output formats).
    uint64_t pub_agnocast_count{0};
    uint64_t recv_agnocast_count{0};
    double pub_agnocast_hz{0.0};
    double recv_agnocast_hz{0.0};
    // A subscription for this topic has delivered at least once, emit RECV even at zero so a
    // dead upstream reads 0.0 instead of vanishing (KNOWN_ISSUES #12).
    bool recv_endpoint_seen{false};
    // Largest inter-arrival gap seen this window, per side (ROADMAP R5). Valid only when the
    // matching has_* flag is set: gap tracking is opt-in, and an endpoint that has never seen a
    // message has no gap to report (which is NOT the same as a gap of zero).
    double pub_max_dt_ms{0.0};
    double recv_max_dt_ms{0.0};
    bool has_pub_max_dt{false};
    bool has_recv_max_dt{false};
    // Receive-side inter-arrival distribution: the observed intervals this window, each one
    // between two arrivals on the SAME subscription, pooled over the topic's subscriptions (the
    // open gap folded into recv_max_dt_ms is not one). recv_dt.max_ms is unused, recv_max_dt_ms
    // is the maximum. Valid only when has_recv_dt is set (gap tracking on and at least one
    // interval).
    sDurationStats recv_dt;
    bool has_recv_dt{false};
    // Receive-side message age (publish-to-take latency), valid only when has_recv_age is set:
    // gap tracking on, at least one inter-process take whose rmw reported a source timestamp.
    sDurationStats recv_age;
    bool has_recv_age{false};
};

/// @brief Windowed view of ONE publisher or subscription handle (returned by snapshotWindow()).
///
/// The per-node, per-endpoint breakdown behind the sTopicStat sums: a topic's counts are exactly
/// the sum of these over its endpoints. @c node is the owning node's fully qualified name
/// ("/ns/name"), empty when that node's rcl_node_init was never seen.
struct sEndpointStat {
    std::string topic;
    std::string node;
    eEndpointSide side{eEndpointSide::kPub};
    uint32_t id{0};
    uint64_t inter_count{0};
    uint64_t intra_count{0};
    uint64_t loaned_count{0};
    uint64_t agnocast_count{0};
    double inter_hz{0.0};
    double intra_hz{0.0};
    double loaned_hz{0.0};
    double agnocast_hz{0.0};
    // Receive side: delivered at least once, so a stalled proven endpoint keeps reporting 0.0.
    bool endpoint_seen{false};
    // This handle's own largest inter-arrival gap this window (R5), valid only when has_max_dt.
    double max_dt_ms{0.0};
    bool has_max_dt{false};
    // Receive side, gap tracking on: this subscription's own inter-arrival distribution and
    // message age, the per-handle views sTopicStat::recv_dt / recv_age pool. Same validity rules
    // as there (recv_dt.max_ms unused, max_dt_ms is the maximum). Lets a consumer that matches
    // one subscription (graph-monitor) read its period and age without the topic's other
    // subscriptions mixed in.
    sDurationStats recv_dt;
    bool has_recv_dt{false};
    sDurationStats recv_age;
    bool has_recv_age{false};
};

/// @brief Everything one flush window measured: per-topic sums plus the per-endpoint split.
struct sWindowSnapshot {
    std::vector<sTopicStat> topics;
    std::vector<sEndpointStat> endpoints;
};

/// @brief One initialized node plus its recent-activity bookkeeping.
///
/// Liveness is inferred from topic traffic (there is no node-teardown tracepoint on Humble, see
/// KNOWN_ISSUES.md #2). @c endpoints are the publisher / subscription handles this node owns;
/// @c idle_windows counts consecutive windows in which none of them saw traffic. A node is
/// reported active while @c idle_windows is below the registry's K. Only the node's OWN handles
/// count: another node's /rosout publish in the same process says nothing about this one.
struct sNode {
    std::string name;
    uint32_t idle_windows{0};
    std::vector<sEndpointCounter*> endpoints;
};

/// @brief Pure C++ core of the probe. Holds the ROS-graph handle→endpoint maps and per-endpoint
/// atomic counters, resolves callback→endpoint lazily, attributes every endpoint to its owning
/// node, and aggregates windowed frequencies per endpoint and per topic.
///
/// NO ROS / tracetools dependency, testable in isolation. The probe layer feeds it raw handles
/// captured from the interposed tracetools functions.
///
/// Thread-safety: graph-init methods (rare) take a write lock; hot-path methods (onPublish,
/// onCallbackStart) take a read lock and increment a relaxed atomic, with a thread-local cache
/// that elides the lock for the common repeated-endpoint case.
class TopicRegistry {
public:
    /// Consecutive quiet (zero-traffic) windows after which a node is dropped from activeNodes().
    static constexpr uint32_t kDefaultQuietWindows = 3;

    explicit TopicRegistry(uint32_t quiet_windows = kDefaultQuietWindows);
    TopicRegistry(TopicRegistry const&) = delete;
    auto operator=(TopicRegistry const&) -> TopicRegistry& = delete;

    // --- graph init (low frequency) ---
    void onPublisherInit(const void* pub_handle, const void* node_handle, const char* topic);
    /// @p rmw_sub_handle links the rcl subscription to the rmw handle rmw_take reports, which is
    /// how a take-layer receive is attributed to a topic. nullptr keeps the subscription
    /// invisible to onTake (the callback path is unaffected).
    void onSubscriptionInit(const void* sub_handle, const void* node_handle, const char* topic,
                            const void* rmw_sub_handle = nullptr);
    /// Also marks @p sub_handle as rclcpp-owned: its receives are counted at callback_start
    /// (which sees intra-process, serialized and loaned deliveries too), so onTake skips it.
    void onRclcppSubscriptionInit(const void* subscription, const void* sub_handle);
    void onCallbackAdded(const void* callback, const void* subscription);
    /// Also claims every live, still-unowned endpoint initialized with @p node_handle: rcl
    /// creates the node's /rosout publisher inside rcl_node_init, before this tracepoint fires.
    /// Endpoints of a previous node at a recycled address are never claimed (onNodeFini).
    void onNodeInit(const void* node_handle, const char* node_name, const char* node_namespace);

    // --- graph teardown (rcl_*_fini wrappers; there is no destroy tracepoint) ---
    /// The publisher / rcl subscription at @p handle is being destroyed: its endpoint is drained
    /// once more and then stops being reported (no ghost endpoint of a live node). Unknown
    /// handles are ignored.
    void onPublisherFini(const void* pub_handle);
    void onSubscriptionFini(const void* sub_handle);
    /// The node at @p node_handle is being destroyed: the handle stops naming it (so a recycled
    /// node address never inherits it) and every endpoint still bound to the handle retires too
    /// (rcl finalizes /rosout inside rcl_node_fini, possibly without going through the PLT).
    void onNodeFini(const void* node_handle);

    // --- hot path ---
    void onPublish(const void* pub_handle);       // inter-process publish (rcl_publish)
    void onIntraPublish(const void* pub_handle);  // intra-process publish (iron+ tracepoint)
    void onCallbackStart(const void* callback, bool is_intra_process);  // rclcpp receive
    /// Take-layer receive (rmw_take tracepoint): counts a successful take (@p taken) into
    /// recv_inter for every subscription NOT owned by rclcpp. This is what makes rclpy and any
    /// other rcl-based client visible; rclcpp subscriptions stay on callback_start so a message
    /// is never counted twice. Failed takes (taken=false) return before any lookup.
    ///
    /// With gap tracking on, a positive @p source_timestamp_ns (the DDS source timestamp the
    /// tracepoint carries, ns since the epoch) also feeds the topic's message-age accumulator,
    /// for rclcpp subscriptions too: the take is the only place the probe sees that timestamp.
    void onTake(const void* rmw_sub_handle, bool taken, int64_t source_timestamp_ns = 0);

    /// A successful rcl_publish_loaned_message (RCL_RET_OK) on @p pub_handle, the rcl publisher
    /// handle rcl_publisher_init carried. Counts the loaned subset, and ALSO the publish total
    /// unless @p counted_by_tracepoint: on Jazzy+ the plain rcl_publish tracepoint fires inside
    /// the loaned call and onPublish already counted it, on Humble nothing did.
    void onLoanedPublish(const void* pub_handle, bool counted_by_tracepoint);
    /// A successful rcl_take_serialized_message (RCL_RET_OK) on the rcl subscription handle
    /// rcl_subscription_init carried, for which the rmw fired no rmw_take tracepoint (the probe
    /// layer decides that, see core/serialized_take.hpp). Counts into recv_inter unless the
    /// subscription is rclcpp-owned, whose receives callback_start counts (a typed
    /// Subscription<T> with a SerializedMessage callback, or Jazzy+'s GenericSubscription).
    /// Humble's GenericSubscription fires no rclcpp_subscription_init, so it stays unowned and
    /// this is its only receive signal. Unknown handles are ignored.
    void onSerializedTake(const void* sub_handle);
    /// A successful rcl_take_loaned_message (RCL_RET_OK, non-null message) on the rcl
    /// subscription handle rcl_subscription_init carried. Counts the loaned subset only; the
    /// receive total stays the callback_start count, which the loaned callback also fires.
    void onLoanedTake(const void* sub_handle);

    // --- agnocast (zero-copy IPC that bypasses rcl; its own ros_trace_agnocast_* hooks) ---
    // agnocast node init carries the same shape as rcl's, so the probe feeds it to onNodeInit.
    // A publisher's node handle is the rcl node handle for an rclcpp::Node, or the
    // agnocast::Node's own base address (named by agnocast_node_init).
    //
    // agnocast_publish and agnocast_create_callable are called from inside libagnocast.so, so
    // they reach the probe only when that library calls them through its PLT (true for
    // ros-humble-agnocastlib 2.3.4, false for ros-jazzy-agnocastlib 2.3.4). Reachability is a
    // property of the library build, so it is decided once per hook, per process: until the
    // hook has fired once, publishers and callback subscriptions are held PENDING (no topic,
    // no endpoint, their node excluded from knownNodes()), because a bound endpoint that can
    // never count reads as a live topic at 0 Hz and trips every rate rule on it. The first
    // call of the hook binds everything pending; later inits bind at once, so a publisher that
    // stops (or never starts) still reads 0 Hz once the hook is proven.

    /// An agnocast publisher object at @p pub_handle on @p topic (agnocast_publisher_init).
    void onAgnocastPublisherInit(const void* pub_handle, const void* node_handle,
                                 const char* topic);
    /// An agnocast subscription object at @p sub_handle on @p topic. @p pid_callback_info_id is
    /// the id agnocast_create_callable carries for each delivery to this subscription's
    /// callback; 0 for a TakeSubscription (counted at onAgnocastTake, and bound at once: take
    /// is called from the user's binary, so it is always reachable).
    void onAgnocastSubscriptionInit(const void* sub_handle, const void* node_handle,
                                    const char* topic, uint64_t pid_callback_info_id);
    /// One agnocast publish on the publisher object @p pub_handle (agnocast_publish). Counts
    /// into the publish inter total and its agnocast subset. Unknown handles are ignored.
    void onAgnocastPublish(const void* pub_handle);
    /// One message handed to an agnocast callback subscription (agnocast_create_callable fires
    /// once per message, before the callback runs). Unknown ids are ignored.
    void onAgnocastCallable(uint64_t pid_callback_info_id);
    /// A successful agnocast TakeSubscription::take (non-null message) of entry @p entry_id. A
    /// take that returns the entry the previous take returned (allow_same_message) is not
    /// counted again.
    void onAgnocastTake(const void* sub_handle, int64_t entry_id);

    /// Enable per-endpoint inter-arrival gap tracking (ROADMAP R5). Off by default: it costs one
    /// clock read per message (~21 ns, vs ~0.3 ns for the counting path alone), so it is opt-in
    /// via ROS_TOPIC_STATS_JITTER=1 or implied by a max_gap_ms spec rule. Set once at startup,
    /// before any tracepoint can fire; atomic so the read in the hot path stays race-free.
    void setGapTracking(bool on);
    auto gapTracking() const -> bool;

    // --- aggregation ---
    /// Compute Hz over the given window and RESET all counts. Filtered topics excluded. Returns
    /// the per-topic sums only; snapshotWindow() also returns the per-endpoint split.
    ///
    /// @p fold_open_gap closes the currently-open interval into each side's reported gap, i.e.
    /// reports max(observed gaps, now - last arrival). Without it an endpoint that has gone
    /// completely silent produces no inter-arrival pair at all and would vanish from the gap
    /// report, missing the TOTAL stall, the worst case R5 exists to catch. Pass false for the
    /// atexit window: rclcpp teardown stops traffic before the process exits, so the open gap
    /// there measures the shutdown sequence and would fire every gap rule on a healthy stop.
    auto snapshot(double window_s, bool fold_open_gap = true) -> std::vector<sTopicStat>;
    /// snapshot() plus one sEndpointStat per publisher / subscription handle of every reported
    /// topic, in topic order then creation order. One drain: the topic numbers are summed from
    /// exactly the endpoint numbers returned alongside them.
    auto snapshotWindow(double window_s, bool fold_open_gap = true) -> sWindowSnapshot;
    auto activeNodes() const -> std::vector<std::string>;
    /// Every node ever initialized in this process, active or quiet. Lets the expected-rate
    /// evaluator (ROADMAP R1) tell "aged out, warn" from "never ours, skip". A node that owns an
    /// agnocast endpoint still waiting for its count hook to prove reachable is left out: its
    /// traffic cannot be seen yet, so "quiet" would be a guess, not a measurement.
    auto knownNodes() const -> std::vector<std::string>;

    /// System/util topics excluded from output.
    static auto shouldFilter(const std::string& topic) -> bool;

    /// Decide whether the publish-side `TOPIC` line should be written for this window's stat.
    /// A fully-idle topic (no publish AND no receive traffic in any bucket) is emitted only when
    /// @p emit_idle is true (operator opt-in via ROS_PULSE_EMIT_IDLE=1). Otherwise TOPIC is the
    /// publish-side line: emitted only when this process published (pub_inter_count > 0); a
    /// receive-only topic's signal is carried on the additive RECV line instead.
    static auto shouldEmitTopic(const sTopicStat& stat, bool emit_idle) -> bool;

    /// Decide whether the receive-side `RECV` line should be written for this window's stat:
    /// when the window saw receive traffic, or when the topic is a proven receive endpoint
    /// (delivered at least once), so a stalled upstream reads an explicit 0.0 every window
    /// instead of vanishing (KNOWN_ISSUES #12). Never-active subscriptions stay suppressed
    /// (issue #7 rationale: declared-but-silent is noise, active-then-stopped is signal).
    static auto shouldEmitRecv(const sTopicStat& stat) -> bool;

    /// Decide whether one endpoint's record (jsonl "endpoints", text EP) is written: traffic this
    /// window, a proven receive endpoint (explicit 0.0 when stalled, like RECV), a reported gap
    /// (a stalled publisher stays visible, like JITTER), or the @p emit_idle opt-in.
    static auto shouldEmitEndpoint(const sEndpointStat& stat, bool emit_idle) -> bool;

    /// Observability hook: number of times onCallbackStart has escalated to the EXCLUSIVE
    /// (write) lock to run the full resolution chain. In steady state this must stay flat,
    /// resolved callbacks and proven non-subscriptions are served from the shared-lock and
    /// thread-local fast paths. Used by the KNOWN_ISSUES #3 write-lock-storm regression tests.
    auto writeLockResolutions() const -> uint64_t;

    /// Observability hook: number of times a hot-path call missed the thread-local cache and
    /// took the SHARED lock. Steady state for a warm per-thread working set must stay flat,
    /// the KNOWN_ISSUES #13 regression asserts alternating endpoints don't thrash the cache.
    /// Incremented only on the miss path (cold after warm-up), so the counter itself costs
    /// nothing where it matters.
    auto sharedLockLookups() const -> uint64_t;

    // pthread_atfork support (used by the probe layer, KNOWN_ISSUES #10): quiesce the registry
    // across fork() so the child never inherits m_mu locked by a thread it doesn't have.
    void forkPrepare();     ///< before fork: take the write lock
    void forkRelease();     ///< after fork, PARENT only: release it
    void forkChildReset();  ///< after fork, CHILD only: re-init the lock (unlock is a no-op
                            ///< there, the rwlock's stored writer TID no longer matches)

private:
    // Caller must hold the EXCLUSIVE lock: this may insert into m_cb_to_counter. Resolves
    // callback→endpoint through the chain (callback → rclcpp-sub → rcl-handle → endpoint) and
    // caches the result. Returns nullptr while the chain of a real subscription is not yet
    // populated (kept uncached, so lazy resolution retries), or the kNotASubscription sentinel,
    // cached, for a callback with no m_cb_to_sub entry at all (a timer/service callback that can
    // never resolve).
    auto resolveCallback(const void* callback) -> sEndpointCounter*;
    auto counterForTopic(const std::string& topic) -> sTopicCounter*;

    // Caller must hold the write lock. Binds @p handle (a publisher handle for kPub, an rcl
    // subscription handle for kRecv) to an endpoint on @p topic owned by @p node_handle. A handle
    // seen for the first time gets a new endpoint; a RECYCLED handle (destroyed, address reused)
    // re-homes its existing endpoint in place under a fresh id and un-retires it, so every
    // thread-local cache entry and resolved callback pointing at it follows the new identity. An
    // endpoint of the OTHER side still mapped at this address is dead (the address now belongs
    // to a different kind of object) and is retired.
    auto bindEndpoint(const void* handle, const char* topic, const void* node_handle,
                      eEndpointSide side) -> sEndpointCounter*;
    auto mapFor(eEndpointSide side) -> std::unordered_map<const void*, sEndpointCounter*>&;
    // Caller must hold the write lock. Detach @p ep from its owning node (if resolved) and from
    // the by-node-handle index.
    void unlinkEndpointNode(sEndpointCounter* ep);
    // Caller must hold the write lock. Drop @p ep from the by-node-handle index only.
    void unindexNodeHandle(sEndpointCounter* ep);
    // Caller must hold the write lock. Mark @p ep destroyed (see sEndpointCounter::retired) and
    // drop it from the by-node-handle index at once, so a recycled node address never claims it.
    // Its node and topic links are dropped after its final drain in snapshotWindow().
    void retireEndpoint(sEndpointCounter* ep);
    void onEndpointFini(const void* handle, eEndpointSide side);
    // Caller must hold the write lock. Mark a receive endpoint (and its topic) proven.
    static void markSeen(sEndpointCounter* ep);

    // Caller must hold the lock (shared suffices). rmw handle -> endpoint for the take path:
    // nullptr when the handle is unknown, kTakeOwnedByRclcpp's sentinel for an rclcpp-owned
    // subscription, otherwise the subscription's endpoint.
    auto resolveTake(const void* rmw_sub_handle) const -> sEndpointCounter*;
    // Caller must hold the lock (shared suffices). rcl subscription handle -> endpoint for the
    // serialized-take path, with the same sentinels as resolveTake (kTakeUnknownHandle for a
    // handle never initialized, kTakeOwnedByRclcpp for an rclcpp-owned subscription).
    auto resolveSerializedTake(const void* sub_handle) const -> sEndpointCounter*;
    // Thread-local cache tag: registry id, the KIND of key (3 bits), and (for callbacks, rmw
    // handles and serialized-take verdicts) the subscription-graph epoch. The kind keeps one address recycled across kinds (a
    // destroyed publisher's handle reused as a subscription handle, or a callback object) from
    // ever being served the other kind's endpoint; the epoch makes any subscription (re)init or
    // callback_added invalidate every thread's cached callback and take verdicts.
    enum eTlsKind : uint64_t {
        kTlsPub = 0,
        kTlsSubHandle = 1,
        kTlsCallback = 2,
        kTlsRmw = 3,
        kTlsSerialized = 4,  // rcl subscription handle, serialized-take verdict (needs the epoch)
        kTlsAgnocastCb = 5,    // agnocast pid_callback_info_id (as a key), needs the epoch
        kTlsAgnocastTake = 6,  // agnocast take subscription object, needs the epoch
    };
    auto tlsTag(eTlsKind kind, uint32_t epoch) const -> uint64_t {
        return (m_id << 35) | (static_cast<uint64_t>(kind) << 32) | epoch;
    }
    auto epochTag(eTlsKind kind) const -> uint64_t {
        return tlsTag(kind, m_sub_epoch.load(std::memory_order_relaxed));
    }

    // Shared shape of the two agnocast receive paths: TLS hit, or a shared-lock lookup of
    // @p key in @p map (proving the endpoint on its first delivery), cached under @p kind.
    // nullptr when the key is unknown.
    // Caller holds the write lock. Bind an agnocast callback (@p cb_key != nullptr) or take
    // subscription, the shared body of onAgnocastSubscriptionInit and the pending flush.
    void bindAgnocastSubscription(const void* sub_handle, const void* node_handle,
                                  const char* topic, const void* cb_key);
    // Caller holds the write lock. An agnocast object was initialized at @p handle while its
    // hook is unproven: whatever is still bound there is a dead object whose fini we missed.
    void retireBoundAt(const void* handle);
    // Caller holds the write lock. A new object was initialized at @p handle: any pending
    // agnocast init at that address belonged to a dead object and must never be flushed over it.
    void dropPendingAt(const void* handle);
    // Cold, once per process per hook: prove the hook and bind everything pending for it.
    void proveAgnocastPublish();
    void proveAgnocastCallable();

    auto lookupAgnocastRecv(const void* key, eTlsKind kind,
                            const std::unordered_map<const void*, sEndpointCounter*>& map)
        -> sEndpointCounter*;

    // Shared hot path for both publish transports: TLS-cache hit or shared-lock lookup on
    // m_pub_to_counter, then bump the inter or intra publish bucket.
    void publishCount(const void* pub_handle, bool is_intra_process);

    // TLS-cache hit or shared-lock lookup of a handle on @p side's map (the loaned paths).
    // nullptr when the handle is unknown. The slot tag carries the side, so a publisher-handle
    // entry is never served to a subscription-handle lookup at a recycled address, or back.
    auto lookupHandle(const void* handle, eEndpointSide side) -> sEndpointCounter*;

    // Unique per-instance id (from a process-global atomic). Used to scope the thread-local
    // hot-path cache so a recycled stack/heap address never serves a destroyed instance's counter.
    uint64_t m_id;
    // tlsTag(kTlsPub, 0), precomputed: the publish hot path compares against it with no extra
    // load (publisher endpoints are re-homed in place, so they need no epoch).
    uint64_t m_pub_tag;

    // Consecutive quiet windows tolerated before a node drops out of activeNodes().
    uint32_t m_quiet_windows;

    mutable std::shared_mutex m_mu;

    // owns topic records, keyed by topic name (never erased: endpoints point at them)
    std::unordered_map<std::string, std::unique_ptr<sTopicCounter>> m_by_topic;
    // owns endpoint counters, one per distinct publisher / rcl subscription handle address
    // (never erased: a recycled handle re-homes its endpoint, so memory stays bounded by the
    // number of distinct addresses ever used, not by churn)
    std::vector<std::unique_ptr<sEndpointCounter>> m_endpoints;
    uint32_t m_next_endpoint_id{1};

    // publish side: publisher_handle → endpoint
    std::unordered_map<const void*, sEndpointCounter*> m_pub_to_counter;

    // receive side resolution chain
    std::unordered_map<const void*, sEndpointCounter*> m_subhandle_to_counter;  // rcl sub → ep
    std::unordered_map<const void*, const void*> m_sub_to_subhandle;  // rclcpp sub → rcl sub
    std::unordered_map<const void*, const void*> m_cb_to_sub;         // callback → rclcpp sub
    std::unordered_map<const void*, sEndpointCounter*> m_cb_to_counter;  // resolved cache

    // take-layer receive resolution (rmw_take carries only the rmw handle)
    std::unordered_map<const void*, const void*> m_rmwsub_to_subhandle;  // rmw sub -> rcl sub
    std::unordered_map<const void*, bool> m_subhandle_rclcpp;            // rcl sub -> rclcpp-owned
    // agnocast receive resolution: pid_callback_info_id (stored as a key) -> endpoint for
    // callback subscriptions, agnocast subscription object -> endpoint for take subscriptions.
    // Kept apart from m_subhandle_to_counter's rcl-only verdict paths on purpose.
    std::unordered_map<const void*, sEndpointCounter*> m_agnocast_cb_to_counter;
    std::unordered_map<const void*, sEndpointCounter*> m_agnocast_take_to_counter;
    // agnocast endpoints whose count hook has not fired yet in this process (see the agnocast
    // block above): publisher handle -> init, and callback key -> init. Bound and cleared by the
    // hook's first call. Guarded by m_mu.
    struct sPendingAgnocast {
        const void* handle;  // publisher / subscription object
        const void* node_handle;
        std::string topic;
    };
    std::unordered_map<const void*, sPendingAgnocast> m_agnocast_pending_pub;
    std::unordered_map<const void*, sPendingAgnocast> m_agnocast_pending_cb;
    // Set (under the write lock, never cleared) by the first agnocast_publish /
    // agnocast_create_callable this process sees; read relaxed on the hot path, re-checked
    // under the lock before the one-time bind.
    std::atomic<bool> m_agnocast_publish_live{false};
    std::atomic<bool> m_agnocast_callable_live{false};
    // Bumped (under the write lock) by every subscription init / ownership change and every
    // callback_added; part of the take-path and callback-path TLS tags, so a recycled rmw handle,
    // a late ownership mark or a re-registered callback is never served a stale cached verdict.
    // Read relaxed once per take / callback.
    std::atomic<uint32_t> m_sub_epoch{0};

    // Count of hot-path escalations to the exclusive lock (see writeLockResolutions()).
    std::atomic<uint64_t> m_write_lock_resolutions{0};
    std::atomic<uint64_t> m_shared_lock_lookups{0};
    // Gap tracking gate (R5). Relaxed-loaded once per message; the branch is perfectly predicted
    // and measured at under 0.02 ns/op when off, so there is no second code path.
    std::atomic<bool> m_gap_tracking{false};

    // Node liveness: owned records in insertion order, plus dedup-by-name and handle->node indexes.
    std::vector<std::unique_ptr<sNode>> m_nodes;
    std::unordered_map<std::string, sNode*> m_node_by_name;
    std::unordered_map<const void*, sNode*> m_nodehandle_to_node;
    // Every LIVE endpoint by the node handle its init carried, resolved or not. rcl creates a
    // node's /rosout publisher INSIDE rcl_node_init, before that function's tracepoint fires, so
    // that publisher's init always arrives first; onNodeInit claims such still-unowned endpoints.
    // Retired endpoints leave this index at fini time, and onNodeFini drops the handle from
    // m_nodehandle_to_node, so a recycled node address never inherits the destroyed node's
    // endpoints.
    std::unordered_map<const void*, std::vector<sEndpointCounter*>> m_eps_by_nodehandle;
};

}  // namespace ros2_pulse::core

#endif  // ROS2_PULSE__CORE__TOPIC_REGISTRY_HPP_
