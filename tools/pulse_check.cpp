// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License").
//
// pulse-check: offline expected-rate verdict for probe logs (ROADMAP R1). No ROS dependency,
// links only the pure ros2_pulse core, so watchdogs, CI jobs and systemd units can gate on it
// anywhere the log files land.
//
//   pulse-check --spec <spec.yaml> [--skip-last] <log> [<log> ...]
//
// Reads BOTH on-disk formats, text and jsonl (ROS_TOPIC_STATS_FORMAT, ROADMAP R6), via the
// shared parseLog, which sniffs the kind per line. Choosing the exporter-friendly format must
// not cost an operator their CI/watchdog gating.
//
// Each log is one probed process (the per-PID default output). The verdict is computed from
// one window per log, "the system's current state", with per-topic rates summed across logs (a
// publisher's process and a subscriber's process both report the same topic). Node knowledge
// is the union over all windows, so a node that died mid-log is reported missing rather than
// forgotten. Unlike the in-probe alerting, a spec topic that appears in NO log is a violation
// here (0 Hz): the log set is the whole picture.
//
// Which window: a jsonl log that marks windows "partial" (the attach and the exit window, 0.7.0+)
// is judged on its last complete window. A log without the marker (text, older probe) takes the
// last window, or with --skip-last the second-to-last: the probe's final window is the atexit
// flush, a sub-period sliver whose rate is a one-sample estimate, so a post-run CI gate on it can
// go red on a healthy shutdown. A live watchdog tailing a running stack wants the default.
//
// A log with nothing to judge (a process that lived under about two windows) and a log whose
// window ended long before the newest one (a process that exited early, its old rates are not
// current) are reported on stderr and left out; see pickJudgedWindows in log_check.hpp.
//
// Summing across logs is the publish-side truth (two publisher processes at 10 Hz do produce
// 20 Hz) and, on the receive side, the DELIVERY rate, issue #1's per-topic semantic, so K
// subscriber processes on one topic report K x the publish rate. Bound `side: recv` with
// min_hz for liveness; use `side: pub` when you mean the topic's message rate under a max_hz cap.
//
// Exit codes: 0 = all checks pass, 1 = violations (printed to stdout, one per line),
//             2 = usage / unreadable file / invalid spec / a log with no windows / no log with
//                 a judgeable window / a max_gap_ms rule with no gap data.

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ros2_pulse/core/log_check.hpp"
#include "ros2_pulse/core/log_reader.hpp"
#include "ros2_pulse/core/rate_spec.hpp"

namespace {

using ros2_pulse::core::checkLogs;
using ros2_pulse::core::eLogPick;
using ros2_pulse::core::parseLog;
using ros2_pulse::core::parseRateSpec;
using ros2_pulse::core::readSpecFile;
using ros2_pulse::core::sLogWindow;

// Logs are written by the probe itself and can legitimately be large (rotation caps them at
// ROS_TOPIC_STATS_MAX_BYTES, default 10 MiB), so they keep the plain slurp, unlike the spec
// path, which is operator-supplied and goes through the bounded core helper.
auto readFile(const char* path, std::string& out) -> bool {
    std::FILE* f = std::fopen(path, "r");
    if (f == nullptr) {
        return false;
    }
    char buf[4096];
    size_t n = 0;
    while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) {
        out.append(buf, n);
    }
    std::fclose(f);
    return true;
}

void usage(std::FILE* to) {
    std::fprintf(to,
                 "usage: pulse-check --spec <spec.yaml> [--skip-last] <log> [<log> ...]\n"
                 "  Checks the current window of each ros2_pulse log (one log per process)\n"
                 "  against an expected-rate spec. Prints one WARN line per violation.\n"
                 "  jsonl logs that mark windows \"partial\" are judged on their last complete\n"
                 "  window; other logs on their last window.\n"
                 "  --skip-last  for logs without the partial marker (text), judge the\n"
                 "               second-to-last window instead. For logs from an EXITED\n"
                 "               stack: the final window is the atexit flush, a sub-period\n"
                 "               sliver whose rate is a one-sample estimate.\n"
                 "  A log with no complete window, or whose window ended long before the\n"
                 "  newest one (exited early), is noted on stderr and not judged.\n"
                 "  exit 0: all checks pass   1: violations   2: bad input or nothing to judge\n");
}

}  // namespace

int main(int argc, char** argv) {
    const char* spec_path = nullptr;
    bool skip_last = false;
    std::vector<const char*> log_paths;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--spec") == 0 && i + 1 < argc) {
            spec_path = argv[++i];
        } else if (std::strcmp(argv[i], "--skip-last") == 0) {
            skip_last = true;
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            usage(stdout);
            return 0;
        } else {
            log_paths.push_back(argv[i]);
        }
    }
    if (spec_path == nullptr || log_paths.empty()) {
        usage(stderr);
        return 2;
    }

    std::string spec_text;
    std::string err;
    // Bounded, regular-files-only (shared with the probe): --spec /dev/zero must fail fast, not
    // hang the CI runner it was meant to gate.
    if (!readSpecFile(spec_path, spec_text, err)) {
        std::fprintf(stderr, "pulse-check: cannot read spec '%s': %s\n", spec_path, err.c_str());
        return 2;
    }
    auto spec = parseRateSpec(spec_text, err);
    if (!spec.has_value()) {
        std::fprintf(stderr, "pulse-check: invalid spec '%s': %s\n", spec_path, err.c_str());
        return 2;
    }

    std::vector<std::vector<sLogWindow>> logs;
    logs.reserve(log_paths.size());
    for (const char* path : log_paths) {
        std::string text;
        if (!readFile(path, text)) {
            std::fprintf(stderr, "pulse-check: cannot read log '%s'\n", path);
            return 2;
        }
        logs.push_back(parseLog(text));
        // No window at all is not a short-lived process (the probe writes nothing until it has
        // a window), it is a wrong path or a torn file: bad input.
        if (logs.back().empty()) {
            std::fprintf(stderr, "pulse-check: no probe windows in '%s'\n", path);
            return 2;
        }
    }

    const auto result = checkLogs(*spec, logs, skip_last);
    // Skipped logs go to stderr: stdout stays one WARN line per violation.
    for (size_t i = 0; i < logs.size(); ++i) {
        const auto& p = result.picks[i];
        if (p.pick == eLogPick::kNoCompleteWindow) {
            if (p.partial_marked) {
                std::fprintf(stderr,
                             "pulse-check: note: '%s' has no complete window (all %zu "
                             "partial, the process lived under two windows), not judged\n",
                             log_paths[i], logs[i].size());
            } else {
                std::fprintf(stderr,
                             "pulse-check: note: '%s' has %zu window, --skip-last needs >=2, "
                             "not judged\n",
                             log_paths[i], logs[i].size());
            }
        } else if (p.pick == eLogPick::kStale) {
            std::fprintf(stderr,
                         "pulse-check: note: '%s' window ended %.1f s before the newest "
                         "log's (exited early?), not current state, not judged\n",
                         log_paths[i], p.behind_s);
        }
    }
    if (result.judged == 0) {
        std::fprintf(stderr, "pulse-check: no log has a window to judge\n");
        return 2;
    }

    // A gap rule the logs cannot answer is bad input, not a verdict: exit 0 would claim it was
    // checked and healthy, exit 1 would send someone chasing a stall that was never measured.
    // Print every violation we DID measure first. An unmeasurable gap rule on one topic says
    // nothing about a measured failure on another, and swallowing those would report a broken
    // stack as "bad input", someone fixes the env var, reruns, and only then finds the fault.
    for (const auto& w : result.warnings) {
        std::printf("%s\n", w.c_str());
    }
    if (!result.unmeasured_gaps.empty()) {
        for (const auto& t : result.unmeasured_gaps) {
            std::fprintf(stderr,
                         "pulse-check: spec sets max_gap_ms for '%s' but the logs carry no "
                         "JITTER line for it, was the probe run with "
                         "ROS_TOPIC_STATS_JITTER=1?\n",
                         t.c_str());
        }
        return 2;  // the verdict is incomplete either way, so bad-input dominates
    }
    return result.warnings.empty() ? 0 : 1;
}
