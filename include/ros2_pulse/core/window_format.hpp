// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.

#ifndef ROS2_PULSE__CORE__WINDOW_FORMAT_HPP_
#define ROS2_PULSE__CORE__WINDOW_FORMAT_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "ros2_pulse/core/rate_spec.hpp"
#include "ros2_pulse/core/topic_registry.hpp"

namespace ros2_pulse::core {

/// @brief Render one flush window as a single text block, byte-compatible with the on-disk format.
///
/// Layout (one trailing blank line closes the block):
/// @code
/// # ts_ns=<ts_ns> window_s=<window_s to 3dp> [domain_id=<n>]
/// TOPIC <topic> <pub_inter_hz to 6dp>          // when TopicRegistry::shouldEmitTopic(stat, emit_idle)
/// LOAN <topic> pub hz=<pub_loaned_hz to 6dp>  // when pub_loaned_count>0 (subset of TOPIC)
/// AGNOCAST <topic> pub hz=<hz to 6dp>          // when pub_agnocast_count>0 (subset of TOPIC)
/// RECV <topic> inter=<recv_inter_hz to 6dp> intra=<recv_intra_hz to 6dp>  // when any recv count>0
/// LOAN <topic> recv hz=<recv_loaned_hz to 6dp> // when recv_loaned_count>0 (subset of RECV)
/// AGNOCAST <topic> recv hz=<hz to 6dp>         // when recv_agnocast_count>0 (subset of RECV inter)
/// NODE <node>
/// WARN ...                                     // one line per entry of @p warnings, verbatim
/// EP <topic> <pub|recv> id=<n> node=<node> inter=<hz> intra=<hz> [max_dt_ms=<ms>] [loaned_hz=<hz>]
///    [agnocast_hz=<hz>]                        // only when @p endpoints is non-null
/// <blank line>
/// @endcode
///
/// @p emit_idle is the ROS_PULSE_EMIT_IDLE opt-in: fully-idle topics are suppressed unless true
/// (see KNOWN_ISSUES.md #7).
///
/// @p warnings are pre-rendered alert lines (see evaluateRateSpec in rate_spec.hpp, ROADMAP R1);
/// they are emitted verbatim after the NODE lines so existing TOPIC/PUB/RECV/NODE parsers are
/// unaffected. Empty by default, the output is then byte-identical to the pre-R1 format.
///
/// @p endpoints (the per-publisher / per-subscription split, opt-in in text via
/// ROS_TOPIC_STATS_ENDPOINTS=1) adds one EP line per endpoint that passes
/// TopicRegistry::shouldEmitEndpoint, LAST in the block so every older line kind keeps its
/// position. `node=` is omitted when the owning node is unknown; `max_dt_ms=` / `loaned_hz=` /
/// `agnocast_hz=` only when measured. nullptr (the default) keeps the output byte-identical to the pre-EP format.
///
/// @p domain_id (the process's DDS domain, see domain_id.hpp) is appended to the header as one
/// more key=value field, after window_s, so `sscanf("# ts_ns=%lld window_s=%lf")` and every
/// prefix regex keep matching. std::nullopt (the default, and a process whose contexts span
/// domains) leaves the header byte-identical to the pre-domain format.
///
/// Pure (no ROS / tracetools / I/O dependency) so the probe can build the whole window once and
/// write it with a single call, and so the exact format is unit-testable.
auto formatWindow(const std::vector<sTopicStat>& stats, const std::vector<std::string>& nodes,
                  long long ts_ns, double window_s, bool emit_idle,
                  const std::vector<std::string>& warnings = {},
                  const std::vector<sEndpointStat>* endpoints = nullptr,
                  std::optional<std::size_t> domain_id = std::nullopt) -> std::string;

/// @brief Render one flush window as ONE JSON Lines record (ROS_TOPIC_STATS_FORMAT=jsonl,
/// ROADMAP R6): a single JSON object on a single line, '\n'-terminated, UTF-8, per
/// jsonlines.org, so `tail -f | jq` and every log shipper's jsonl input work unmodified.
///
/// Shape (exact bytes pinned by test_window_format_jsonl.cpp golden tests):
/// @code
/// {"ts_ns":"<int64>","window_s":W.WWW,"domain_id":N,"partial":true,
///  "topics":[{"topic":"/x","pub_inter_hz":N,"pub_intra_hz":N,
///             "recv_inter_hz":N,"recv_intra_hz":N,"recv_endpoint_seen":true,
///             "pub_max_dt_ms":N,"recv_max_dt_ms":N,"recv_min_dt_ms":N,"recv_stddev_dt_ms":N,
///             "recv_age_avg_ms":N,"recv_age_min_ms":N,"recv_age_max_ms":N,
///             "recv_age_stddev_ms":N,"recv_age_count":N,
///             "pub_loaned_hz":N,"recv_loaned_hz":N,
///             "pub_agnocast_hz":N,"recv_agnocast_hz":N}, ...],
///  "nodes":["/a", ...],
///  "warns":[{"kind":"topic_rate","topic":"/x","hz":N,"min_hz":N,"max_hz":N},
///           {"kind":"topic_gap","topic":"/x","max_dt_ms":N,"max_gap_ms":N},
///           {"kind":"node_missing","node":"/a"}, ...],
///  "endpoints":[{"topic":"/x","side":"pub","id":3,"node":"/a","inter_hz":N,"intra_hz":N,
///                "max_dt_ms":N,"avg_dt_ms":N,"min_dt_ms":N,"stddev_dt_ms":N,"dt_count":N,
///                "age_avg_ms":N,"age_min_ms":N,"age_max_ms":N,"age_stddev_ms":N,
///                "age_count":N,"loaned_hz":N,"agnocast_hz":N}, ...]}
/// @endcode
///
/// `endpoints` is the per-publisher / per-subscription split of the `topics` sums, one element
/// per endpoint passing TopicRegistry::shouldEmitEndpoint: `side` is "pub" or "recv", `id` is the
/// probe's process-unique endpoint id, `node` the owning node (absent when unknown), and
/// `max_dt_ms` / `loaned_hz` / `agnocast_hz` follow the same absence-means-unmeasured rule as the topic keys, as
/// do a subscription's own receive distributions (`*_dt_*` / `age_*`, gap tracking on only).
/// The key is written only when @p endpoints is non-null (the probe always passes it, so the
/// probe's records always carry it, empty or not); a reader must treat its absence as "older
/// probe", never as "no endpoints".
///
/// `"partial":true` (only when @p partial) marks a lifecycle window the probe does not judge
/// alerts on: the first one after attach, whose rates are diluted by the time before traffic
/// started, and the one written at exit. Absent means a full window (or an older probe). jsonl
/// only: the text header is sscanf'd by more readers than this repo's.
///
/// `"domain_id"` (a JSON number, only when @p domain_id has a value) is the process's DDS domain,
/// the same value as the text header's `domain_id=`. Absent means unknown: an older probe, or a
/// process whose rcl contexts are in different domains.
///
/// Design decisions, each mirrored from the text format or from exporter prior art:
///  - `ts_ns` is a decimal STRING, not a JSON number: epoch nanoseconds (~1.8e18) exceed
///    2^53-1, so a number would silently lose the low digits in every IEEE-754-double consumer
///    (JavaScript, jq). OTLP/JSON encodes its (u)int64 fields, timeUnixNano included, as
///    decimal strings for exactly this reason (RFC 8259 §6 interop note); we follow it.
///  - Same emit gates as the text format (shouldEmitTopic / pub_intra_count / shouldEmitRecv /
///    has_*_max_dt): jsonl is a re-encoding of the same measurement, never a different one. A
///    topic none of the gates would print is omitted here too.
///  - ABSENCE means "not measured", never 0: pub_* / recv_* / *_max_dt_ms keys appear only when
///    the matching text line would, a Humble probe never claims `pub_intra_hz` it cannot see
///    stalls behind, and a gap that was not tracked is not a gap of zero.
///  - `topics` / `nodes` / `warns` are ALWAYS present (empty arrays when empty): a sidecar's
///    `.warns[]` must not need null guards, and "checked, none" is a different statement from
///    "not carried by this record". Absence is reserved for optional per-topic measurements.
///  - Rates keep the text precisions (%.6f Hz, %.3f ms/s): golden-byte testable, and a
///    text↔jsonl diff of one window differs only in structure, never in value.
///  - `warns` carries STRUCTURED warnings (numbers as JSON numbers); the text WARN line is
///    reconstructible via renderWarnLine, and an unbounded max_hz is expressed by omitting the
///    key (JSON has no Infinity literal, RFC 8259 forbids it).
///  - Topic/node names come from USER code: escaped per RFC 8259 (quote, backslash, control
///    chars) so a hostile name can never break the one-object-per-line framing.
///
/// Pure and I/O-free, exactly like formatWindow: the probe builds the record once and writes it
/// with a single call, and the exact bytes stay unit-testable.
auto formatWindowJsonl(const std::vector<sTopicStat>& stats, const std::vector<std::string>& nodes,
                       long long ts_ns, double window_s, bool emit_idle,
                       const std::vector<sRateWarning>& warnings = {},
                       const std::vector<sEndpointStat>* endpoints = nullptr,
                       bool partial = false,
                       std::optional<std::size_t> domain_id = std::nullopt) -> std::string;

/// "pub" / "recv": the side token both formats use for an endpoint (and JITTER / LOAN lines).
auto endpointSideName(eEndpointSide side) -> const char*;

/// @brief Per-process default output path: `$TMPDIR/topic_freq.<pid>.log`, `/tmp` fallback.
///
/// Embedding the pid stops every LD_PRELOADed process from appending to one shared file. Kept as
/// a pure function of its arguments so the derivation is testable without spawning a process,
/// the probe passes `getenv("TMPDIR")` as @p tmpdir. Only an absolute @p tmpdir is honoured
/// (trailing slashes normalized); anything else falls back to `/tmp`, because the probe runs
/// inside arbitrary processes whose cwd is unknown.
auto defaultOutputPath(long pid, const char* tmpdir = nullptr) -> std::string;

/// @brief Per-process output path when `ROS_TOPIC_STATS_OUTPUT_FILE` is unset (since 0.9.3).
///
/// An absolute @p output_dir (`ROS_TOPIC_STATS_OUTPUT_DIR`) gives `<output_dir>/topic_freq.<pid>.log`,
/// so a launcher can put each stack's probe logs in a directory of its own without moving every
/// other temporary file of the stack (which pointing `TMPDIR` there does). Unset, empty or
/// relative, it falls back to defaultOutputPath(@p pid, @p tmpdir); the probe warns once about a
/// relative one. The directory is not created.
auto outputPathFor(long pid, const char* output_dir, const char* tmpdir) -> std::string;

/// True when @p output_dir is set but cannot be used (relative), so the caller can warn.
auto outputDirIgnored(const char* output_dir) -> bool;

}  // namespace ros2_pulse::core

#endif  // ROS2_PULSE__CORE__WINDOW_FORMAT_HPP_
