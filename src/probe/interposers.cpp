// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License").
//
// LD_PRELOAD interposers for the ROS2 tracetools instrumentation layer.
//
// We export the same symbols as libtracetools.so's tracepoint API. The dynamic linker binds
// rclcpp's calls to ours first (preload interposition); each interposer records a statistic and
// forwards to the real function obtained once via dlsym(RTLD_NEXT, ...). Because rclcpp calls
// these functions unconditionally (the LTTng enable-check is *inside* them), the probe works
// with no LTTng session running and adds no DDS traffic.
//
// Hooking the tracetools layer (instead of rmw_*) is what lets us see INTRA-process traffic:
// callback_start() fires for every subscription callback regardless of transport, carrying an
// is_intra_process flag.
//
// callback_start is rclcpp-only. Every other rcl client (rclpy, rclc, ...) is counted one layer
// down, at rmw_take: rcl_take() calls rmw_take_with_info(), and the rmw implementation emits
// rmw_take(rmw_subscription_handle, message, source_timestamp, taken). rcl_take's own tracepoint
// carries only the message pointer and fires even when nothing was taken, so it can be neither
// attributed to a topic nor trusted as a receive. rcl_subscription_init links the rmw handle to
// the topic, rclcpp_subscription_init marks a subscription as rclcpp's (counted at
// callback_start instead), so one delivery is never counted twice.
//
// Serialized takes are the one receive both of those can miss: Humble's rclcpp
// GenericSubscription (rosbag2, create_generic_subscription) fires no rclcpp init tracepoint
// and no callback_start, and Humble's rmws fire no rmw_take inside a serialized take. The
// rcl_take_serialized_message wrapper below counts exactly those (core/serialized_take.hpp).

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <fcntl.h>     // open flags (O_NOFOLLOW hardening on the default output path)
#include <pthread.h>   // pthread_atfork
#include <sys/stat.h>  // stat (size rotation)
#include <unistd.h>    // getpid, close

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "ros2_pulse/core/domain_id.hpp"
#include "ros2_pulse/core/env_config.hpp"
#include "ros2_pulse/core/loan.hpp"
#include "ros2_pulse/core/rate_spec.hpp"
#include "ros2_pulse/core/serialized_take.hpp"
#include "ros2_pulse/core/timer.hpp"
#include "ros2_pulse/core/topic_registry.hpp"
#include "ros2_pulse/core/tracetools_version.hpp"
#include "ros2_pulse/core/window_format.hpp"

namespace {

using ros2_pulse::core::outputDirIgnored;
using ros2_pulse::core::outputPathFor;
using ros2_pulse::core::ProcessDomain;
using ros2_pulse::core::parseRosDomainIdEnv;
using ros2_pulse::core::eStatsFormat;
using ros2_pulse::core::isTestedTracetoolsMajor;
using ros2_pulse::core::evaluateRateSpecWarnings;
using ros2_pulse::core::formatWindow;
using ros2_pulse::core::formatWindowJsonl;
using ros2_pulse::core::parseMaxBytes;
using ros2_pulse::core::parsePackageVersion;
using ros2_pulse::core::parsePeriodSeconds;
using ros2_pulse::core::parseRateSpec;
using ros2_pulse::core::parseStatsFormat;
using ros2_pulse::core::readSpecFile;
using ros2_pulse::core::tracetoolsPackageXmlPath;
using ros2_pulse::core::versionMajor;
using ros2_pulse::core::renderWarnLine;
using ros2_pulse::core::sRateSpec;
using ros2_pulse::core::sRateWarning;
using ros2_pulse::core::sTopicStat;
using ros2_pulse::core::Timer;
using ros2_pulse::core::TopicRegistry;

// True iff the env var is set to exactly "1" (the documented opt-in form).
auto envFlag(const char* key) -> bool {
    const char* v = std::getenv(key);
    return v != nullptr && v[0] == '1' && v[1] == '\0';
}

// Resolve where this process writes. An explicit ROS_TOPIC_STATS_OUTPUT_FILE is honoured verbatim
// (operators can still deliberately share a path); otherwise default to a PER-PROCESS path with the
// pid embedded, so a normal multi-process ROS launch no longer has every LD_PRELOADed process
// appending to one shared file with no locking. The default respects TMPDIR and falls back to
// /tmp, a directory that exists everywhere, unlike the field-test mount it replaced.
// The two cases also differ in trust (see the open in flush()): the default lands in a
// world-writable sticky directory with a predictable name, so its open refuses symlinks; an
// explicit path is the operator's own and may legitimately be one (e.g. a link to another disk).
// A ROS_TOPIC_STATS_OUTPUT_DIR path counts as default here: its file name is just as
// predictable, and the directory may well be /tmp or another shared one.
auto outputPathIsDefault() -> bool {
    const char* v = std::getenv("ROS_TOPIC_STATS_OUTPUT_FILE");
    return v == nullptr || *v == '\0';
}

auto resolveOutputPath() -> std::string {
    const char* v = std::getenv("ROS_TOPIC_STATS_OUTPUT_FILE");
    if (v && *v) {
        return std::string(v);
    }
    // ROS_TOPIC_STATS_OUTPUT_DIR (since 0.9.3) moves only the probe's per-process file, where
    // TMPDIR would move every temporary file of the host too. A relative one is ignored like a
    // relative TMPDIR, but the operator set it on purpose, so say so once. The flag survives
    // fork(), so a forked child re-resolving its path here does not repeat the warning.
    const char* dir = std::getenv("ROS_TOPIC_STATS_OUTPUT_DIR");
    static bool warned_relative_dir = false;
    if (outputDirIgnored(dir) && !warned_relative_dir) {
        warned_relative_dir = true;
        std::fprintf(stderr,
                     "[ros2_pulse] ROS_TOPIC_STATS_OUTPUT_DIR '%s' is not an absolute path, "
                     "ignored (writing under TMPDIR)\n",
                     dir);
    }
    return outputPathFor(static_cast<long>(::getpid()), dir, std::getenv("TMPDIR"));
}

// Load the optional expected-rate spec (ROADMAP R1) named by ROS_TOPIC_STATS_EXPECTED. Runs in
// the tracepoint-reached singleton constructor, so it must never throw or take the host down: an
// unreadable or malformed spec warns ONCE on stderr and disables alerting, nothing more.
auto loadRateSpec() -> std::optional<sRateSpec> {
    const char* path = std::getenv("ROS_TOPIC_STATS_EXPECTED");
    if (path == nullptr || *path == '\0') {
        return std::nullopt;
    }
    // Bounded, regular-files-only read (core helper): an operator typo pointing at a rosbag, a
    // directory, a FIFO or /dev/urandom must not stall or balloon the host inside rcl_node_init.
    std::string text;
    std::string err;
    if (!readSpecFile(path, text, err)) {
        std::fprintf(stderr,
                     "[ros2_pulse] cannot read ROS_TOPIC_STATS_EXPECTED '%s' (%s), "
                     "expected-rate alerting disabled\n",
                     path, err.c_str());
        return std::nullopt;
    }
    auto spec = parseRateSpec(text, err);
    if (!spec.has_value()) {
        std::fprintf(stderr,
                     "[ros2_pulse] invalid ROS_TOPIC_STATS_EXPECTED '%s' (%s), "
                     "expected-rate alerting disabled\n",
                     path, err.c_str());
        return std::nullopt;
    }
    // An empty (or all-comment) spec parses cleanly into zero rules, which would arm alerting as
    // a permanent no-op, the silent absence of monitoring this feature exists to prevent. Say so.
    if (spec->topics.empty() && spec->nodes.empty()) {
        std::fprintf(stderr,
                     "[ros2_pulse] ROS_TOPIC_STATS_EXPECTED '%s' declares no topics and no "
                     "nodes, expected-rate alerting disabled\n",
                     path);
        return std::nullopt;
    }
    return spec;
}

// Version of the tracetools serving this process's hooks, from the package.xml next to the
// libtracetools.so that defines the real ros_trace_rcl_node_init ("unknown" if any step fails).
// Upstream keeps tracepoints stable within a distro and only deprecates across distros, so a
// major CI never ran warns once on stderr; counting still proceeds. Runs once, in ensureStarted.
auto detectTracetoolsVersion() -> std::string {
    void* sym = dlsym(RTLD_NEXT, "ros_trace_rcl_node_init");
    Dl_info info{};
    if (sym == nullptr || dladdr(sym, &info) == 0 || info.dli_fname == nullptr) {
        return "unknown";
    }
    const std::string xml_path = tracetoolsPackageXmlPath(info.dli_fname);
    std::string xml;
    std::string err;
    if (xml_path.empty() || !readSpecFile(xml_path.c_str(), xml, err)) {
        return "unknown";
    }
    auto version = parsePackageVersion(xml);
    if (!version.has_value()) {
        return "unknown";
    }
    const auto major = versionMajor(*version);
    if (major.has_value() && !isTestedTracetoolsMajor(*major)) {
        std::fprintf(stderr,
                     "[ros2_pulse] tracetools %s is not a version this probe is tested on "
                     "(4.x Humble, 8.x Jazzy to Lyrical, 9.x Rolling); counts may be wrong "
                     "if its tracepoints changed\n",
                     version->c_str());
    }
    return *version;
}

// Resolve a real rcl function. RTLD_NEXT searches only the GLOBAL scope after the probe, so
// it misses a librcl loaded RTLD_LOCAL: a plugin that links rcl, dlopen()ed by a host that does
// not. That plugin's PLT still binds to the preloaded wrapper (the global scope is searched
// first), so without this fallback the wrapper could not forward and would break a loaned
// publish that works without the probe. dlopen(RTLD_NOLOAD) finds the already-loaded librcl by
// soname wherever it was loaded; a handle lookup searches librcl's own scope, never the probe.
// Used by the rcl wrappers below and by the rcl_init hook (rcl_context_get_domain_id).
auto realRclSym(const char* name) -> void* {
    if (void* p = dlsym(RTLD_NEXT, name)) {
        return p;
    }
    void* h = dlopen("librcl.so", RTLD_LAZY | RTLD_NOLOAD);
    if (h == nullptr) {
        return nullptr;
    }
    void* p = dlsym(h, name);
    dlclose(h);  // drops only the reference NOLOAD took; the caller's own dependency keeps it
    return p;
}

/// Process-wide probe runtime: the registry, the flush timer and output config.
class ProbeRuntime {
public:
    static auto instance() -> ProbeRuntime& {
        // LEAKY singleton, intentionally never destroyed (KNOWN_ISSUES #9). DDS transport and
        // executor threads keep firing tracepoints while static destructors run in undefined
        // cross-library order; a Meyers singleton's destroyed registry/mutex made those
        // stragglers a use-after-free (reproducibly SIGSEGV under test/integration/
        // test_shutdown.py's exit_storm). Leaked, the runtime stays valid for any straggler at
        // any point of teardown, late events just count into buckets that are never flushed.
        // The flush thread is stopped (and the tail window written) by the atexit hook below;
        // the OS reclaims the rest at process exit.
        static auto* s_instance = new ProbeRuntime();
        return *s_instance;
    }

    auto registry() -> TopicRegistry& { return m_registry; }

    // The rcl_init tracepoint: one call per rcl context, after rmw_init, so the context is valid
    // and its domain is the one rmw joined, every override (ROS_DOMAIN_ID, init options) applied.
    // Graph-rate, never on the per-message path. rcl_context_get_domain_id(rcl_context_t*,
    // size_t*) is identical humble..rolling; only the opaque pointer and the int32_t rcl_ret_t
    // cross. It fails only for an invalid context, which rcl never traces; if it is unresolvable
    // or fails anyway, the context is counted in the ROS_DOMAIN_ID domain rcl_init would have used.
    void onContextInit(const void* context) {
        using Fn = int32_t (*)(const void*, std::size_t*);
        static auto fn = reinterpret_cast<Fn>(realRclSym("rcl_context_get_domain_id"));
        std::size_t id = 0;
        if (fn != nullptr && context != nullptr &&
            fn(context, &id) == ros2_pulse::core::kRclRetOk) {
            m_domain.observe(id);
        } else if (m_env_domain.has_value()) {
            m_domain.observe(*m_env_domain);
        }
    }

    void ensureStarted() {
        bool expected = false;
        if (m_started.compare_exchange_strong(expected, true)) {
            // Report whether a spec armed: "why am I getting no WARNs?" is otherwise invisible,
            // and every disabling path (unset, unreadable, malformed, zero-rule) lands on
            // spec=none. snprintf into a fixed buffer keeps the banner allocation-free.
            //
            // ROS_TOPIC_STATS_QUIET=1 (ROADMAP R6) suppresses THIS banner and nothing else,
            // it exists for deployments that parse the wrapped process's stderr and can't
            // tolerate a foreign line. Scope decided deliberately narrow: the one-shot error
            // diagnostics (unreadable/malformed/zero-rule spec in loadRateSpec, unwritable
            // output file in flush) are NOT gated on it, because each of those paths disables
            // a feature the operator explicitly configured, and silently disabled alerting is
            // a bug class 0.2.0 fixed (see CHANGELOG: a directory read as a spec parsed to a
            // zero-rule no-op, a UTF-8 BOM failed a valid spec invisibly). A QUIET that also
            // swallowed diagnostics would reintroduce that class as a supported flag.
            // Pinned by test/integration/test_quiet.py.
            const std::string tracetools = detectTracetoolsVersion();
            if (!m_quiet) {
                char spec_desc[64];
                if (m_spec.has_value()) {
                    std::snprintf(spec_desc, sizeof(spec_desc), "%zu topics, %zu nodes",
                                  m_spec->topics.size(), m_spec->nodes.size());
                } else {
                    std::snprintf(spec_desc, sizeof(spec_desc), "none");
                }
                std::fprintf(stderr, "[ros2_pulse] active, interposing tracetools layer "
                                     "(out=%s, format=%s, period=%.1fs, spec=%s, jitter=%s, tracetools=%s)\n",
                             m_out_path.c_str(),
                             m_format == eStatsFormat::kJsonl ? "jsonl" : "text", m_period_s,
                             spec_desc, m_registry.gapTracking() ? "on" : "off", tracetools.c_str());
            }
            // Counting effectively begins here (first tracepoint), stamp the window start
            // before the flush thread exists so the first window's denominator is measured
            // from the same origin the counts accumulate from (KNOWN_ISSUES #8b).
            m_window_start = std::chrono::steady_clock::now();
            // Heap-allocate the timer and LEAK any previous one (a fork()ed child re-arming
            // here still holds the parent's timer object, whose condition variable may carry
            // waiter refs from the dead flush thread, destroying such a cv can block forever
            // in pthread_cond_destroy). One small leak per fork generation, same philosophy as
            // the leaky runtime itself (KNOWN_ISSUES #9/#10).
            m_timer = new Timer([this]() { flush(); },
                                std::chrono::milliseconds(static_cast<long>(m_period_s * 1000.0)));
            m_timer->start();
            // Process-lifecycle hooks, registered exactly once per PROCESS IMAGE (guarded by a
            // flag the fork-child handler does NOT reset, atexit/atfork registrations are
            // inherited across fork(), so re-registering per generation would stack duplicates
            // in grandchildren):
            //  - atexit (KNOWN_ISSUES #9): with the runtime leaked, nothing stops the flush
            //    thread implicitly anymore, join it at exit and write the FINAL PARTIAL
            //    window. Runs on the exiting thread, touches only leaked objects + libc.
            //  - pthread_atfork (KNOWN_ISSUES #10): quiesce our locks across fork() and let
            //    the child re-arm its own flush timer.
            bool hooks_expected = false;
            if (m_hooks_registered.compare_exchange_strong(hooks_expected, true)) {
                std::atexit([] { ProbeRuntime::instance().shutdownAtExit(); });
                pthread_atfork([] { ProbeRuntime::instance().forkPrepare(); },
                               [] { ProbeRuntime::instance().forkParent(); },
                               [] { ProbeRuntime::instance().forkChild(); });
            }
        }
    }

private:
    // --- pthread_atfork handlers (KNOWN_ISSUES #10) ---
    // Lock order matches the flush thread (Timer::runThread holds the timer mutex while
    // flush() -> snapshot() takes the registry write lock), so prepare can never deadlock
    // against a concurrent flush; fork then only lands at a quiescent point and the child
    // inherits both locks HELD BY THE FORKING THREAD, which its handler may legally release.
    void forkPrepare() {
        if (m_timer) {
            m_timer->forkPrepare();
        }
        m_registry.forkPrepare();
    }
    void forkParent() {
        m_registry.forkRelease();
        if (m_timer) {
            m_timer->forkRelease();
        }
    }
    void forkChild() {
        // Registry: RE-INIT, not unlock, pthread rwlock unlock is a silent no-op in the child
        // (stored writer TID no longer matches), which left the registry locked forever.
        m_registry.forkChildReset();
        if (m_timer) {
            m_timer->forkChildReset();  // drop the stale (dead) flush-thread handle
            m_timer->forkRelease();     // plain mutex: no owner check, unlock works in child
        }
        // The child is a new process: give it its own default output path (an explicit
        // ROS_TOPIC_STATS_OUTPUT_FILE stays honoured verbatim inside resolveOutputPath), a
        // fresh window origin, and let the NEXT tracepoint lazily re-arm the flush timer via
        // ensureStarted(). Until then the inherited atexit hook still guarantees a final flush
        // of whatever the child counts. Inherited pre-fork counts may smear into the child's
        // first window (KNOWN_ISSUES #10).
        m_out_path = resolveOutputPath();
        m_window_start = std::chrono::steady_clock::now();
        m_started.store(false);
    }

    // Single-generation size rotation (KNOWN_ISSUES #11): at/over the cap, atomically rename
    // <path> -> <path>.1 (replacing any previous generation) and let the append below start a
    // fresh file. One stat() per window, on the flush thread, not the hot path. Reopen-per-
    // window is preserved, so external logrotate keeps working for operators who prefer it.
    void rotateIfNeeded() {
        if (m_max_bytes == 0) {
            return;  // rotation disabled
        }
        struct stat st {};
        if (::stat(m_out_path.c_str(), &st) != 0) {
            return;  // nothing written yet (or path inaccessible, the fopen below will warn)
        }
        if (static_cast<unsigned long long>(st.st_size) < m_max_bytes) {
            return;
        }
        const std::string rotated = m_out_path + ".1";
        ::rename(m_out_path.c_str(), rotated.c_str());
    }

    void shutdownAtExit() {
        if (m_timer) {
            m_timer->stop();  // join the flush thread; periodic flushing ends here
        }
        // Final partial window: still MEASURED and logged (window_s keeps its Hz correct,
        // issue #8), but not alert-judged, see the exiting guard in flush().
        flush(/*exiting=*/true);
    }

    ProbeRuntime()
        : m_out_path(resolveOutputPath()),
          // noexcept parse: a bad ROS_TOPIC_STATISTICS_PUBLISH_PERIOD must fall back to the default,
          // never throw out of this tracepoint-reached ctor into rclcpp (KNOWN_ISSUES.md #5).
          m_period_s(parsePeriodSeconds(std::getenv("ROS_TOPIC_STATISTICS_PUBLISH_PERIOD"), 5.0)),
          // Size-rotation cap (KNOWN_ISSUES #11): rotate <path> -> <path>.1 at this size;
          // 0 disables (pure append). Default 10 MiB bounds worst-case disk at 2x cap.
          m_max_bytes(parseMaxBytes(std::getenv("ROS_TOPIC_STATS_MAX_BYTES"),
                                    10ULL * 1024 * 1024)),
          // Declared-but-silent topics (no traffic in a window) are suppressed by default so large
          // graphs don't accrue a `TOPIC /x 0.000000` line every window. Set ROS_PULSE_EMIT_IDLE=1
          // to restore the legacy behaviour of printing them. See KNOWN_ISSUES.md #7.
          m_emit_idle(envFlag("ROS_PULSE_EMIT_IDLE")),
          // Banner suppression for stderr-parsing deployments (ROADMAP R6). Same exact-"1"
          // opt-in as every other flag: QUIET=true/yes/0 keep the banner, so a half-set flag
          // fails loud (banner still there) instead of half-silencing.
          m_quiet(envFlag("ROS_TOPIC_STATS_QUIET")),
          // Per-endpoint EP lines in the TEXT format. Opt-in: the default text output stays
          // byte-identical for every existing parser (jsonl carries the split unconditionally,
          // as an additive key).
          m_endpoints_text(envFlag("ROS_TOPIC_STATS_ENDPOINTS")),
          // Fallback domain, used only until an rcl_init is seen (see onContextInit).
          m_env_domain(parseRosDomainIdEnv(std::getenv("ROS_DOMAIN_ID"))),
          m_spec(loadRateSpec()) {
        // Output format (ROADMAP R6). Parsed in the ctor BODY so the unknown-value warning can
        // show the offending text. The ctor runs exactly once (tracepoint-reached singleton),
        // so this warning is once-per-process by construction, same shape as the spec-file
        // errors: say it out loud, fall back safely, never take the host down. Unset/empty is
        // the silent text default (no warning): byte-identical output for everyone who never
        // touches the variable.
        const char* fmt_raw = std::getenv("ROS_TOPIC_STATS_FORMAT");
        const auto fmt = parseStatsFormat(fmt_raw);
        if (!fmt.has_value()) {
            std::fprintf(stderr,
                         "[ros2_pulse] unknown ROS_TOPIC_STATS_FORMAT '%s' (expected 'text' or "
                         "'jsonl'), falling back to text\n",
                         fmt_raw);
        }
        m_format = fmt.value_or(eStatsFormat::kText);
        // Per-endpoint inter-arrival gap tracking (ROADMAP R5). Off by default: it costs one
        // clock read per message (~21 ns against ~0.3 ns for counting alone), which is 0.012% of
        // a core at 4900 msg/s but still 25x the counting path, so it stays opt-in. Set in the
        // ctor BODY, not an initializer: m_registry is declared before m_spec, and a later
        // revision will also enable this when the spec carries a max_gap_ms rule.
        // A declared max_gap_ms rule is a stronger statement of intent than the absence of an
        // env var, and silently not checking a declared rule is the failure mode this project
        // fights everywhere else (zero-rule spec, malformed spec -> warn and disable).
        bool spec_wants_gap = false;
        if (m_spec.has_value()) {
            for (const auto& [name, rule] : m_spec->topics) {
                (void)name;
                if (!std::isinf(rule.max_gap_ms)) {
                    spec_wants_gap = true;
                    break;
                }
            }
        }
        m_registry.setGapTracking(envFlag("ROS_TOPIC_STATS_JITTER") || spec_wants_gap);
    }

    void flush(bool exiting = false) {
        // Hz must divide by the MEASURED window, not the configured period: the first window is
        // longer than the period (probe attaches before the timer's first fire) and any window
        // can be stretched by flush latency or scheduler jitter (KNOWN_ISSUES #8b). steady_clock
        // for the length (monotonic); ts_ns below stays wall-clock for log correlation.
        const auto now_mono = std::chrono::steady_clock::now();
        const double window_s = std::chrono::duration<double>(now_mono - m_window_start).count();
        m_window_start = now_mono;
        // Gap tracking (R5): fold the still-open interval into each endpoint's reported
        // max, EXCEPT on the exit window, rclcpp teardown stops traffic before the
        // process exits, so the open gap there measures the shutdown sequence and would
        // fire every max_gap_ms rule on a perfectly healthy stop.
        // One drain yields both the per-topic sums and the per-endpoint split they were summed
        // from, so the two views of a window can never disagree.
        auto snap = m_registry.snapshotWindow(window_s, /*fold_open_gap=*/!exiting);
        const auto& stats = snap.topics;
        auto nodes = m_registry.activeNodes();
        if (stats.empty() && nodes.empty()) {
            return;
        }
        auto now = std::chrono::system_clock::now().time_since_epoch();
        auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
        // Build the whole window block up front, then emit it with ONE fwrite. A window under
        // BUFSIZ is a single write() at fclose, so its lines stay contiguous instead of
        // interleaving mid-block with another process's per-line writes (KNOWN_ISSUES #4). The block carries the MEASURED window_s (issue #8b),
        // and the TOPIC emit decision (incl. the idle-topic policy gated by ROS_PULSE_EMIT_IDLE)
        // lives in the pure core so it stays unit-testable (issue #7).
        // Expected-rate alerting (ROADMAP R1): evaluated here at flush time only, the hot path
        // never sees the spec. BOTH lifecycle transients are grace-skipped, because a window
        // shorter than the period makes count/window_s a 1-2 sample estimate (+-1/window_s Hz,
        // in either direction, and exactly 0 Hz when the sliver caught no message):
        //  - ATTACH: the FIRST non-empty window. The probe attaches mid-flight, so its rates are
        //    ramp-up partials that would cry wolf on start.
        //  - DETACH: the atexit window. rclcpp teardown ends traffic before the process does, and
        //    a run whose duration lands near a multiple of the period leaves a few-millisecond
        //    tail, reproducibly `WARN TOPIC ... hz=0.000000` on a perfectly healthy shutdown.
        // The rates themselves are still logged for both; only the alert judgement is suppressed.
        // (A `for: N consecutive windows` debounce would cover these generally, ROADMAP R1.1.)
        const uint64_t window_index = m_windows_flushed.fetch_add(1, std::memory_order_relaxed);
        // Evaluated STRUCTURED (R6): jsonl gets warnings as data; text renders the exact
        // pre-R6 lines from the same result, so the two formats can never judge differently.
        std::vector<sRateWarning> warnings;
        if (m_spec.has_value() && window_index > 0 && !exiting) {
            warnings = evaluateRateSpecWarnings(*m_spec, stats, nodes, m_registry.knownNodes());
        }
        // The process's DDS domain: what its rcl contexts joined, ROS_DOMAIN_ID before the first
        // rcl_init, nothing at all once two contexts disagree.
        const auto domain_id = m_domain.report(m_env_domain);
        std::string block;
        if (m_format == eStatsFormat::kJsonl) {
            // jsonl always carries the per-endpoint split: an additive key every reader skips.
            // The windows grace-skipped above are flagged partial for consumers (pulse_bridge's
            // graph-monitor output) that would otherwise read their rates as the real ones.
            const bool partial = window_index == 0 || exiting;
            block = formatWindowJsonl(stats, nodes, static_cast<long long>(ns), window_s,
                                      m_emit_idle, warnings, &snap.endpoints, partial, domain_id);
        } else {
            std::vector<std::string> warn_lines;
            warn_lines.reserve(warnings.size());
            for (const auto& w : warnings) {
                warn_lines.push_back(renderWarnLine(w));
            }
            block = formatWindow(stats, nodes, static_cast<long long>(ns), window_s,
                                 m_emit_idle, warn_lines,
                                 m_endpoints_text ? &snap.endpoints : nullptr, domain_id);
        }

        rotateIfNeeded();
        // The DEFAULT path lives in a world-writable sticky directory (/tmp) under a name
        // predictable from the pid, so a hostile local user could pre-create it as a symlink
        // and have a root-owned probed process append to the target (CWE-379). O_NOFOLLOW
        // turns that into ELOOP -> the warn-once path below. An EXPLICIT operator-set path
        // keeps full symlink freedom (linking the log onto another disk is legitimate).
        // O_CLOEXEC on both: a probed host that fork+execs must not leak the fd.
        const int flags = O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC |
                          (outputPathIsDefault() ? O_NOFOLLOW : 0);
        std::FILE* f = nullptr;
        const int fd = ::open(m_out_path.c_str(), flags, 0644);
        if (fd >= 0) {
            f = ::fdopen(fd, "a");
            if (!f) {
                ::close(fd);
            }
        }
        if (!f) {
            // Don't silently drop every window (e.g. the output directory doesn't exist). Warn
            // ONCE, this runs on the timer thread every window, so a per-window log would spam.
            bool expected = false;
            if (m_warned_open_fail.compare_exchange_strong(expected, true)) {
                std::fprintf(stderr,
                             "[ros2_pulse] cannot open output file '%s' (%s), dropping windows\n",
                             m_out_path.c_str(), std::strerror(errno));
            }
            return;
        }
        std::fwrite(block.data(), 1, block.size(), f);
        std::fclose(f);
    }

    TopicRegistry m_registry;
    Timer* m_timer{nullptr};  // heap-allocated, intentionally leaked (see ensureStarted)
    std::atomic<bool> m_started{false};
    // Once-per-process-image guard for atexit/pthread_atfork registration. Deliberately NOT
    // reset by forkChild(): the child inherits the parent's registrations.
    std::atomic<bool> m_hooks_registered{false};
    std::atomic<bool> m_warned_open_fail{false};
    std::string m_out_path;
    double m_period_s;
    unsigned long long m_max_bytes;
    bool m_emit_idle;
    // ROS_TOPIC_STATS_QUIET=1: suppress the informational banner (never diagnostics, see
    // the rationale block in ensureStarted()).
    bool m_quiet;
    // ROS_TOPIC_STATS_ENDPOINTS=1: append EP lines (per publisher / subscription) to text windows.
    bool m_endpoints_text;
    // ROS_DOMAIN_ID as rcl would read it with no override; nullopt when it is not a plain integer.
    std::optional<std::size_t> m_env_domain;
    // Domain of the process's rcl contexts (rcl_init hook). Read by flush() on the timer thread.
    ProcessDomain m_domain;
    // Output format (R6): text (default, byte-identical to pre-R6) or jsonl. Set once in the
    // ctor; an unrecognized value warned about there and fell back to text.
    eStatsFormat m_format{eStatsFormat::kText};
    // Expected-rate spec (ROADMAP R1); nullopt when unset/unreadable/invalid (warned once).
    std::optional<sRateSpec> m_spec;
    // Non-empty windows flushed so far (incremented past the empty-window early-out above), so
    // the first one is grace-skipped for alerting; the exit window is skipped via flush(exiting).
    std::atomic<uint64_t> m_windows_flushed{0};
    // Start of the current stats window. Written in ensureStarted() (before the flush thread is
    // created, the thread creation orders it) and thereafter only by flush() on the timer thread.
    std::chrono::steady_clock::time_point m_window_start{};
};

template <typename Fn>
auto realFn(const char* name) -> Fn {
    return reinterpret_cast<Fn>(dlsym(RTLD_NEXT, name));
}

}  // namespace

// The library is compiled with -fvisibility=hidden (KNOWN_ISSUES #14) so nothing leaks into
// the dynamic symbol table of every preloaded process; the ros_trace_* interposers, the two
// rcl loaned-message wrappers, the rcl serialized-take wrapper and the three rcl fini wrappers
// below are the ONLY contract and are re-exported explicitly.
// test/integration/test_symbols.py pins this.
#define ROS2_PULSE_EXPORT __attribute__((visibility("default")))

extern "C" {

// ---- graph init (low frequency) ----

// Once per rcl context, at the end of rcl_init. Records the context's DDS domain only: no
// ensureStarted(), so a process that inits rcl but never creates a node starts no flush thread.
// The signature (const void* context_handle) is the same humble..rolling; tracetools adds its
// version field inside the real function.
ROS2_PULSE_EXPORT void ros_trace_rcl_init(const void* context_handle) {
    ProbeRuntime::instance().onContextInit(context_handle);
    static auto fn = realFn<void (*)(const void*)>("ros_trace_rcl_init");
    if (fn) fn(context_handle);
}

ROS2_PULSE_EXPORT void ros_trace_rcl_node_init(const void* node_handle, const void* rmw_handle, const char* name,
                             const char* ns) {
    ProbeRuntime::instance().ensureStarted();
    ProbeRuntime::instance().registry().onNodeInit(node_handle, name, ns);
    static auto fn = realFn<void (*)(const void*, const void*, const char*, const char*)>(
        "ros_trace_rcl_node_init");
    if (fn) fn(node_handle, rmw_handle, name, ns);
}

ROS2_PULSE_EXPORT void ros_trace_rcl_publisher_init(const void* pub_handle, const void* node_handle,
                                  const void* rmw_pub, const char* topic, size_t depth) {
    ProbeRuntime::instance().ensureStarted();
    ProbeRuntime::instance().registry().onPublisherInit(pub_handle, node_handle, topic);
    static auto fn = realFn<void (*)(const void*, const void*, const void*, const char*, size_t)>(
        "ros_trace_rcl_publisher_init");
    if (fn) fn(pub_handle, node_handle, rmw_pub, topic, depth);
}

ROS2_PULSE_EXPORT void ros_trace_rcl_subscription_init(const void* sub_handle, const void* node_handle,
                                     const void* rmw_sub, const char* topic, size_t depth) {
    ProbeRuntime::instance().ensureStarted();
    ProbeRuntime::instance().registry().onSubscriptionInit(sub_handle, node_handle, topic,
                                                           rmw_sub);
    static auto fn = realFn<void (*)(const void*, const void*, const void*, const char*, size_t)>(
        "ros_trace_rcl_subscription_init");
    if (fn) fn(sub_handle, node_handle, rmw_sub, topic, depth);
}

ROS2_PULSE_EXPORT void ros_trace_rclcpp_subscription_init(const void* sub_handle, const void* subscription) {
    ProbeRuntime::instance().registry().onRclcppSubscriptionInit(subscription, sub_handle);
    static auto fn = realFn<void (*)(const void*, const void*)>("ros_trace_rclcpp_subscription_init");
    if (fn) fn(sub_handle, subscription);
}

ROS2_PULSE_EXPORT void ros_trace_rclcpp_subscription_callback_added(const void* subscription, const void* callback) {
    ProbeRuntime::instance().registry().onCallbackAdded(callback, subscription);
    auto fn =
        realFn<void (*)(const void*, const void*)>("ros_trace_rclcpp_subscription_callback_added");
    if (fn) fn(subscription, callback);
}

// ---- hot path ----

ROS2_PULSE_EXPORT void ros_trace_rcl_publish(const void* pub_handle, const void* message) {
    ProbeRuntime::instance().registry().onPublish(pub_handle);
    // Jazzy+ fires this tracepoint inside rcl_publish_loaned_message too: lets the loaned
    // wrapper below learn (once per process) that the total is already counted. After that
    // first loan, and in every process that never loans, this is one relaxed global load.
    ros2_pulse::core::noteRclPublishTracepoint();
    static auto fn = realFn<void (*)(const void*, const void*)>("ros_trace_rcl_publish");
    if (fn) fn(pub_handle, message);
}

// iron+ only: rclcpp publishes an intra-process message through the IntraProcessManager. On
// humble this symbol is exported but never called (the tracepoint doesn't exist there), the
// probe stays a single binary across distros.
ROS2_PULSE_EXPORT void ros_trace_rclcpp_intra_publish(const void* publisher_handle,
                                                      const void* message) {
    ProbeRuntime::instance().registry().onIntraPublish(publisher_handle);
    static auto fn =
        realFn<void (*)(const void*, const void*)>("ros_trace_rclcpp_intra_publish");
    if (fn) fn(publisher_handle, message);
}

// Take-layer receive for every rcl client. Emitted by rmw_cyclonedds_cpp and rmw_fastrtps_*_cpp
// on humble (typed takes; serialized and loaned takes emit nothing there), and by rmw_connextdds
// and rmw_zenoh_cpp on newer distros. Fires on every take ATTEMPT; the registry returns on
// taken=false before any lookup, and does not count rclcpp-owned subscriptions (see the file
// header). With gap tracking on, source_timestamp (the DDS source timestamp, epoch ns) feeds the
// topic's message age for every subscription, rclcpp's included.
ROS2_PULSE_EXPORT void ros_trace_rmw_take(const void* rmw_subscription_handle, const void* message,
                                          int64_t source_timestamp, const bool taken) {
    ProbeRuntime::instance().registry().onTake(rmw_subscription_handle, taken, source_timestamp);
    // Lets the serialized-take wrapper learn (once per process) whether this rmw fires rmw_take
    // inside rmw_take_serialized_message (Jazzy+) or not (Humble). After that first serialized
    // take, and in every process that never takes one, this is one relaxed global load.
    ros2_pulse::core::noteRmwTakeTracepoint(taken);
    static auto fn =
        realFn<void (*)(const void*, const void*, int64_t, bool)>("ros_trace_rmw_take");
    if (fn) fn(rmw_subscription_handle, message, source_timestamp, taken);
}

ROS2_PULSE_EXPORT void ros_trace_callback_start(const void* callback, bool is_intra_process) {
    ProbeRuntime::instance().registry().onCallbackStart(callback, is_intra_process);
    static auto fn = realFn<void (*)(const void*, bool)>("ros_trace_callback_start");
    if (fn) fn(callback, is_intra_process);
}

// ---- agnocast: zero-copy IPC that bypasses rcl, with tracepoints of its own ----
//
// agnocast (autowarefoundation/agnocast) moves messages through shared memory managed by its
// kernel module, so none of the rcl / rmw / rclcpp tracepoints above ever fire for its traffic.
// libagnocast.so defines its own ros_trace_agnocast_* functions (agnocast_tracepoint_wrapper.c,
// kept stable for CARET), same shape as tracetools': exported C functions every call site
// reaches by symbol. The init and take calls are compiled into the USER's binary (agnocast's
// header templates), so they bind through its PLT to us like any rclcpp tracepoint. publish and
// create_callable are called from inside libagnocast.so (publish_core, the callback receive
// loop), so they reach us only when the compiled library still calls its own exported functions
// through its PLT. ros-humble-agnocastlib 2.3.4 does; ros-jazzy-agnocastlib 2.3.4 has no call to
// either left (empty wrappers, calls gone), so on Jazzy only the user-binary hooks fire. CI pins
// both (.github/workflows/agnocast.yml, test/agnocast/check_plt.sh). The registry therefore holds
// agnocast publishers and callback subscriptions pending until their hook fires once in this
// process (TopicRegistry::onAgnocastPublisherInit), so an unreachable hook reads as "no agnocast
// endpoint here", never as a live topic at 0 Hz that every rate rule would flag.
//
// agnocast traffic is counted into the inter totals (it crossed a process boundary, through
// shared memory instead of DDS) plus an agnocast subset, reported like LOAN. The agnocast ROS 2
// bridge republishes onto plain ROS 2 through a separate rclcpp publisher, which the rcl hooks
// above count as its own endpoint: the two are never one handle, so nothing is counted twice.
//
// Signatures are agnocast's (2.x, identical humble and jazzy). When libagnocast.so is absent
// these are never called; the forward is skipped when the real symbol cannot be found.

ROS2_PULSE_EXPORT void ros_trace_agnocast_node_init(const void* node_handle,
                                                    const char* node_name,
                                                    const char* namespace_arg) {
    ProbeRuntime::instance().ensureStarted();
    ProbeRuntime::instance().registry().onNodeInit(node_handle, node_name, namespace_arg);
    static auto fn = realFn<void (*)(const void*, const char*, const char*)>(
        "ros_trace_agnocast_node_init");
    if (fn) fn(node_handle, node_name, namespace_arg);
}

ROS2_PULSE_EXPORT void ros_trace_agnocast_publisher_init(const void* publisher_handle,
                                                         const void* node_handle,
                                                         const char* topic_name,
                                                         const size_t queue_depth) {
    ProbeRuntime::instance().ensureStarted();
    ProbeRuntime::instance().registry().onAgnocastPublisherInit(publisher_handle, node_handle,
                                                                topic_name);
    static auto fn = realFn<void (*)(const void*, const void*, const char*, size_t)>(
        "ros_trace_agnocast_publisher_init");
    if (fn) fn(publisher_handle, node_handle, topic_name, queue_depth);
}

ROS2_PULSE_EXPORT void ros_trace_agnocast_subscription_init(
    const void* subscription_handle, const void* node_handle, const void* callback,
    const void* callback_group, const char* function_symbol, const char* topic_name,
    const size_t queue_depth, const uint64_t pid_callback_info_id) {
    ProbeRuntime::instance().ensureStarted();
    ProbeRuntime::instance().registry().onAgnocastSubscriptionInit(
        subscription_handle, node_handle, topic_name, pid_callback_info_id);
    static auto fn = realFn<void (*)(const void*, const void*, const void*, const void*,
                                     const char*, const char*, size_t, uint64_t)>(
        "ros_trace_agnocast_subscription_init");
    if (fn) {
        fn(subscription_handle, node_handle, callback, callback_group, function_symbol,
           topic_name, queue_depth, pid_callback_info_id);
    }
}

ROS2_PULSE_EXPORT void ros_trace_agnocast_publish(const void* publisher_handle,
                                                  const int64_t entry_id) {
    ProbeRuntime::instance().registry().onAgnocastPublish(publisher_handle);
    static auto fn = realFn<void (*)(const void*, int64_t)>("ros_trace_agnocast_publish");
    if (fn) fn(publisher_handle, entry_id);
}

// One call per message handed to a callback subscription, before the callback runs. callable is
// a per-message stack address; pid_callback_info_id is what names the subscription.
ROS2_PULSE_EXPORT void ros_trace_agnocast_create_callable(const void* callable,
                                                          const int64_t entry_id,
                                                          const uint64_t pid_callback_info_id) {
    ProbeRuntime::instance().registry().onAgnocastCallable(pid_callback_info_id);
    static auto fn = realFn<void (*)(const void*, int64_t, uint64_t)>(
        "ros_trace_agnocast_create_callable");
    if (fn) fn(callable, entry_id, pid_callback_info_id);
}

// TakeSubscription::take(): fires on every attempt, message == nullptr when nothing was taken.
ROS2_PULSE_EXPORT void ros_trace_agnocast_take(const void* subscription_handle,
                                               const void* message, const int64_t entry_id) {
    if (message != nullptr) {
        ProbeRuntime::instance().registry().onAgnocastTake(subscription_handle, entry_id);
    }
    static auto fn =
        realFn<void (*)(const void*, const void*, int64_t)>("ros_trace_agnocast_take");
    if (fn) fn(subscription_handle, message, entry_id);
}

// ---- loaned messages: rcl functions, NOT tracepoints (rclcpp#3153 follow-up) ----
//
// At the tracepoint level a loan is indistinguishable from a copy: Jazzy+ fires the plain
// rcl_publish tracepoint inside rcl_publish_loaned_message, the loaned take is traced (as plain
// rcl_take) only on Rolling, and Humble traces neither, so on Humble a loaned publisher was
// invisible to the probe altogether. rclcpp only calls these two functions when the publisher /
// subscription reports can_loan_messages(); when the rmw cannot loan, LoanedMessage allocates
// locally and publish() goes through plain rcl_publish instead. A successful call here is
// therefore a real middleware loan. Both are reached through the caller's PLT (the publish from
// rclcpp's header template inlined into the user binary, the take from librclcpp's executor),
// so preload interposition sees them exactly like the ros_trace_* hooks.
//
// ABI caveat: unlike ros_trace_*, these are not a tracing contract. Their signatures are stable
// within a distro and identical humble..rolling today, but are not promised across distros. The
// wrappers use only opaque pointers and the int32_t rcl_ret_t, forward every argument verbatim,
// and never dereference anything but the take's out-parameter after the real call succeeded.
// The real symbol is found through RTLD_NEXT, or through the already-loaded librcl when that
// was loaded RTLD_LOCAL (realRclSym). If neither finds it they warn once and return
// RCL_RET_ERROR rather than crash (a caller can only reach them if librcl is loaded, so this is
// defensive).

namespace {
constexpr int32_t kRclRetError = 1;  // RCL_RET_ERROR (rcl/types.h)

void warnUnresolved(const char* name) {
    static std::atomic<bool> warned{false};
    bool expected = false;
    if (warned.compare_exchange_strong(expected, true)) {
        std::fprintf(stderr, "[ros2_pulse] cannot resolve real %s, the wrapper returns "
                             "RCL_RET_ERROR for this call path\n", name);
    }
}
}  // namespace

ROS2_PULSE_EXPORT int32_t rcl_publish_loaned_message(const void* publisher, void* ros_message,
                                                     void* allocation) {
    using Fn = int32_t (*)(const void*, void*, void*);
    static auto fn = reinterpret_cast<Fn>(realRclSym("rcl_publish_loaned_message"));
    if (fn == nullptr) {
        warnUnresolved("rcl_publish_loaned_message");
        return kRclRetError;
    }
    // Learns once per process whether this librcl fires the plain rcl_publish tracepoint inside
    // the loaned call (Jazzy+) or not (Humble), see core/loan.hpp.
    bool counted_by_tracepoint = false;
    const int32_t ret = ros2_pulse::core::forwardLoanedPublish(
        [&] { return fn(publisher, ros_message, allocation); }, counted_by_tracepoint);
    if (ros2_pulse::core::countLoanedPublish(ret)) {
        ProbeRuntime::instance().registry().onLoanedPublish(publisher, counted_by_tracepoint);
    }
    return ret;
}

ROS2_PULSE_EXPORT int32_t rcl_take_loaned_message(const void* subscription, void** loaned_message,
                                                  void* message_info, void* allocation) {
    using Fn = int32_t (*)(const void*, void**, void*, void*);
    static auto fn = reinterpret_cast<Fn>(realRclSym("rcl_take_loaned_message"));
    if (fn == nullptr) {
        warnUnresolved("rcl_take_loaned_message");
        return kRclRetError;
    }
    const int32_t ret = fn(subscription, loaned_message, message_info, allocation);
    if (loaned_message != nullptr &&
        ros2_pulse::core::countLoanedTake(ret, *loaned_message)) {
        ProbeRuntime::instance().registry().onLoanedTake(subscription);
    }
    return ret;
}

// ---- serialized takes: an rcl function, NOT a tracepoint ----
//
// rclcpp reaches rcl_take_serialized_message from SubscriptionBase::take_serialized (librclcpp,
// through its PLT) for every subscription whose is_serialized() is true: GenericSubscription
// and a typed Subscription<T> with a SerializedMessage callback. rclpy calls it for a raw=True
// subscription. Per distro (rclcpp, rmw_fastrtps, rmw_cyclonedds sources):
//  - Humble: GenericSubscription fires no rclcpp_subscription_init / callback_added and calls
//    its callback without callback_start; the rmw fires no rmw_take for a serialized take. So
//    a GenericSubscription or an rclpy raw subscription was counted by nothing.
//  - Jazzy, Kilted, Rolling: GenericSubscription fires both init tracepoints and dispatches
//    through AnySubscriptionCallback (callback_start), and the rmw fires rmw_take inside the
//    serialized take. Both were already counted, and must not be counted again here.
// The wrapper counts a successful take only when the rmw did not fire rmw_take inside it
// (learned once per process, core/serialized_take.hpp) and the registry does not know the
// subscription as rclcpp-owned (counted at callback_start). Same ABI rules as the loaned
// wrappers: rcl_take_serialized_message(const rcl_subscription_t*, rcl_serialized_message_t*,
// rmw_message_info_t*, rmw_subscription_allocation_t*) is identical humble..rolling, only
// opaque pointers and the int32_t rcl_ret_t cross, nothing is dereferenced, and an unresolvable
// real symbol warns once and returns RCL_RET_ERROR rather than crash.

ROS2_PULSE_EXPORT int32_t rcl_take_serialized_message(const void* subscription,
                                                      void* serialized_message,
                                                      void* message_info, void* allocation) {
    using Fn = int32_t (*)(const void*, void*, void*, void*);
    static auto fn = reinterpret_cast<Fn>(realRclSym("rcl_take_serialized_message"));
    if (fn == nullptr) {
        warnUnresolved("rcl_take_serialized_message");
        return kRclRetError;
    }
    bool counted_by_tracepoint = false;
    const int32_t ret = ros2_pulse::core::forwardSerializedTake(
        [&] { return fn(subscription, serialized_message, message_info, allocation); },
        counted_by_tracepoint);
    if (ros2_pulse::core::countSerializedTake(ret) && !counted_by_tracepoint) {
        ProbeRuntime::instance().registry().onSerializedTake(subscription);
    }
    return ret;
}

// ---- graph teardown: rcl fini functions, NOT tracepoints (PR #72 review) ----
//
// ros2_tracing has init tracepoints for nodes, publishers and subscriptions but no fini or
// destroy ones, so without these a destroyed endpoint stayed reported for the life of the
// process (a once-proven subscription as a stalled inter=0.0 endpoint of a live node) and a
// recycled node address handed the destroyed node's endpoints to the next node. rclcpp's handle
// deleters (librclcpp) and rclpy (its pybind module) call these through their PLT, like the
// loaned wrappers above; a call from inside librcl itself (rcl_node_fini finalizing the node's
// /rosout publisher) may bind directly, which is why the registry retires everything still
// bound to a node handle at its rcl_node_fini.
//
// Graph-rate, never on the per-message path. Same ABI rules as the loaned wrappers: opaque
// pointers, the int32_t rcl_ret_t, every argument forwarded verbatim, nothing dereferenced.
// The signatures (rcl_publisher_fini(rcl_publisher_t*, rcl_node_t*), rcl_subscription_fini
// (rcl_subscription_t*, rcl_node_t*), rcl_node_fini(rcl_node_t*)) are identical humble..rolling.
// The registry is told AFTER the real call: the handle address cannot be reused before the
// caller frees it, which is after we return, and the outcome is irrelevant, the caller is
// tearing the object down either way. No ensureStarted(): a teardown must never start the probe.
// The real call is made through a pointer resolved once (realRclSym), so rcl_node_fini calling
// rcl_publisher_fini through librcl's own PLT re-enters the publisher wrapper, never itself.

ROS2_PULSE_EXPORT int32_t rcl_publisher_fini(void* publisher, void* node) {
    using Fn = int32_t (*)(void*, void*);
    static auto fn = reinterpret_cast<Fn>(realRclSym("rcl_publisher_fini"));
    if (fn == nullptr) {
        warnUnresolved("rcl_publisher_fini");
        return kRclRetError;
    }
    const int32_t ret = fn(publisher, node);
    ProbeRuntime::instance().registry().onPublisherFini(publisher);
    return ret;
}

ROS2_PULSE_EXPORT int32_t rcl_subscription_fini(void* subscription, void* node) {
    using Fn = int32_t (*)(void*, void*);
    static auto fn = reinterpret_cast<Fn>(realRclSym("rcl_subscription_fini"));
    if (fn == nullptr) {
        warnUnresolved("rcl_subscription_fini");
        return kRclRetError;
    }
    const int32_t ret = fn(subscription, node);
    ProbeRuntime::instance().registry().onSubscriptionFini(subscription);
    return ret;
}

ROS2_PULSE_EXPORT int32_t rcl_node_fini(void* node) {
    using Fn = int32_t (*)(void*);
    static auto fn = reinterpret_cast<Fn>(realRclSym("rcl_node_fini"));
    if (fn == nullptr) {
        warnUnresolved("rcl_node_fini");
        return kRclRetError;
    }
    const int32_t ret = fn(node);
    ProbeRuntime::instance().registry().onNodeFini(node);
    return ret;
}

}  // extern "C"
