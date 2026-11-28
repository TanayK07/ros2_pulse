// Copyright 2026 ros2_pulse contributors
//
// Licensed under the Apache License, Version 2.0 (the "License").

#include "ros2_pulse/core/log_check.hpp"

namespace ros2_pulse::core {

namespace {

void addUnique(std::vector<std::string>& v, const std::string& s) {
    for (const auto& x : v) {
        if (x == s) {
            return;
        }
    }
    v.push_back(s);
}

auto maxOf(double a, double b) -> double { return a > b ? a : b; }

}  // namespace

auto pickJudgedWindows(const std::vector<std::vector<sLogWindow>>& logs, bool skip_last)
    -> std::vector<sLogPick> {
    std::vector<sLogPick> picks(logs.size());
    for (std::size_t i = 0; i < logs.size(); ++i) {
        const auto& windows = logs[i];
        auto& p = picks[i];
        for (const auto& w : windows) {
            if (w.partial) {
                p.partial_marked = true;
                break;
            }
        }
        if (p.partial_marked) {
            // The flag names the attach and exit windows exactly, so the judged window is the
            // last complete one, whatever --skip-last says.
            for (std::size_t k = windows.size(); k-- > 0;) {
                if (!windows[k].partial) {
                    p.pick = eLogPick::kJudged;
                    p.window = k;
                    break;
                }
            }
        } else if (!windows.empty()) {
            const std::size_t need = skip_last ? 2 : 1;
            if (windows.size() >= need) {
                p.pick = eLogPick::kJudged;
                p.window = windows.size() - need;
            }
        }
    }

    // Staleness against the newest judged window.
    bool any = false;
    long long newest_ns = 0;
    double period_s = 0.0;
    for (std::size_t i = 0; i < logs.size(); ++i) {
        if (picks[i].pick != eLogPick::kJudged) {
            continue;
        }
        const auto& w = logs[i][picks[i].window];
        newest_ns = any ? (w.ts_ns > newest_ns ? w.ts_ns : newest_ns) : w.ts_ns;
        period_s = maxOf(period_s, w.window_s);
        any = true;
    }
    if (!any) {
        return picks;
    }
    const double bound_s = 2.0 * period_s + kStaleSlackS;
    for (std::size_t i = 0; i < logs.size(); ++i) {
        if (picks[i].pick != eLogPick::kJudged) {
            continue;
        }
        const double behind_s =
            static_cast<double>(newest_ns - logs[i][picks[i].window].ts_ns) / 1e9;
        if (behind_s > bound_s) {
            picks[i].pick = eLogPick::kStale;
            picks[i].behind_s = behind_s;
        }
    }
    return picks;
}

void mergeTopicStat(std::vector<sTopicStat>& stats, const sTopicStat& add) {
    for (auto& s : stats) {
        if (s.topic == add.topic) {
            s.pub_inter_hz += add.pub_inter_hz;
            s.pub_intra_hz += add.pub_intra_hz;
            s.recv_inter_hz += add.recv_inter_hz;
            s.recv_intra_hz += add.recv_intra_hz;
            s.recv_endpoint_seen = s.recv_endpoint_seen || add.recv_endpoint_seen;
            // Gap fields are MAX, not sum: adding two logs' gaps would be meaningless.
            if (add.has_pub_max_dt) {
                s.pub_max_dt_ms = s.has_pub_max_dt ? maxOf(s.pub_max_dt_ms, add.pub_max_dt_ms)
                                                   : add.pub_max_dt_ms;
                s.has_pub_max_dt = true;
            }
            if (add.has_recv_max_dt) {
                s.recv_max_dt_ms = s.has_recv_max_dt ? maxOf(s.recv_max_dt_ms, add.recv_max_dt_ms)
                                                     : add.recv_max_dt_ms;
                s.has_recv_max_dt = true;
            }
            return;
        }
    }
    stats.push_back(add);
}

auto checkLogs(const sRateSpec& spec, const std::vector<std::vector<sLogWindow>>& logs,
               bool skip_last) -> sCheckResult {
    sCheckResult r;
    r.picks = pickJudgedWindows(logs, skip_last);
    std::vector<sTopicStat> stats;
    std::vector<std::string> active_nodes;
    std::vector<std::string> known_nodes;
    for (std::size_t i = 0; i < logs.size(); ++i) {
        for (const auto& w : logs[i]) {
            for (const auto& n : w.nodes) {
                addUnique(known_nodes, n);
            }
        }
        if (r.picks[i].pick != eLogPick::kJudged) {
            continue;
        }
        ++r.judged;
        const auto& w = logs[i][r.picks[i].window];
        for (const auto& n : w.nodes) {
            addUnique(active_nodes, n);
        }
        for (const auto& s : w.stats) {
            mergeTopicStat(stats, s);
        }
    }
    if (r.judged == 0) {
        return r;
    }
    r.warnings = evaluateRateSpec(spec, stats, active_nodes, known_nodes,
                                  /*missing_as_zero=*/true, &r.unmeasured_gaps);
    return r;
}

}  // namespace ros2_pulse::core
