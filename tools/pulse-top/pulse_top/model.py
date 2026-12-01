"""Parse the probe's windows (jsonl or the default text format) and keep rolling
per-topic state.

Schema contract (probe CHANGELOG 0.3.0, README "JSON Lines output"): ts_ns is a
decimal string (int64-safe), an ABSENT per-topic key means "not measured", never
zero, and topics/nodes/warns are always present. This module preserves that
absence-vs-zero distinction with Optionals; rendering absence as 0.0 would claim
a measurement the probe deliberately withheld.
"""

from __future__ import annotations

import json
from collections import deque
from dataclasses import dataclass, field
from typing import Any

BLOCKS = "▁▂▃▄▅▆▇█"

# recv_lag (issue #50): relative deficit above which a recv window counts as
# lagging, and the consecutive lagging windows before the warn fires. Three
# absorbs one bad window with margin: a subscriber that starts after the
# publisher has one partial first window, one that exits has one partial last.
LAG_TOL_DEFAULT = 0.10
LAG_WINDOWS_DEFAULT = 3
# The clause every recv_lag detail ends with. The probe counts callbacks, not
# wire samples, so it cannot name lost messages or tell a QoS drop from an
# executor that is behind; the text must never claim more than that.
LAG_LIMIT_TEXT = "callbacks see fewer than published; drop or backlog, probe cannot tell which"


@dataclass
class TopicWindow:
    topic: str
    pub_inter_hz: float | None = None
    pub_intra_hz: float | None = None
    recv_inter_hz: float | None = None
    recv_intra_hz: float | None = None
    recv_endpoint_seen: bool = False
    pub_max_dt_ms: float | None = None
    recv_max_dt_ms: float | None = None
    # Loaned-message subsets of the publish / receive totals (rclcpp#3153 follow-up).
    # Absent (None) when the window saw no loan, never 0.0.
    pub_loaned_hz: float | None = None
    recv_loaned_hz: float | None = None
    # agnocast (zero-copy IPC) subsets of the publish / receive inter totals. Absent (None)
    # when the window saw no agnocast traffic, never 0.0.
    pub_agnocast_hz: float | None = None
    recv_agnocast_hz: float | None = None


@dataclass
class EndpointWindow:
    """One publisher or subscription handle of a window (jsonl "endpoints", text EP).

    The per-node split behind the TopicWindow sums. node is None when the probe did
    not see the owning node's init; max_dt_ms / loaned_hz are None when unmeasured."""
    topic: str
    side: str  # "pub" or "recv"
    id: int = 0
    node: str | None = None
    inter_hz: float = 0.0
    intra_hz: float = 0.0
    max_dt_ms: float | None = None
    loaned_hz: float | None = None
    agnocast_hz: float | None = None


@dataclass
class Warn:
    kind: str
    topic: str | None = None
    node: str | None = None
    detail: str = ""
    # recv_lag only (issue #50): derived by this consumer, never written by the
    # probe. Defaulted so the three probe kinds construct unchanged.
    pub_hz: float | None = None
    recv_hz: float | None = None
    deficit: float | None = None
    windows: int = 0
    source: str | None = None


@dataclass
class Window:
    ts_ns: int
    window_s: float
    topics: list[TopicWindow]
    nodes: list[str]
    warns: list[Warn]
    # Additive (probe 0.7+): empty for older probes and for text logs written without
    # ROS_TOPIC_STATS_ENDPOINTS=1.
    endpoints: list[EndpointWindow] = field(default_factory=list)
    # jsonl only: the probe's first window after attach and its atexit window. The text
    # format has no such marker.
    partial: bool = False
    # The process's DDS domain (probes after 0.8.0, both formats). None when unknown: an older
    # probe, or a process whose rcl contexts are in different domains.
    domain_id: int | None = None


def _warn_detail(w: dict) -> str:
    kind = w.get("kind", "?")
    if kind == "topic_rate":
        lo, hi, hz = w.get("min_hz"), w.get("max_hz"), w.get("hz")
        if lo is not None and hz is not None and hz < lo:
            bound = f"< min {lo}Hz"
        elif hi is not None and hz is not None and hz > hi:
            bound = f"> max {hi}Hz"
        else:  # the probe never warns in-range; say what is known, claim nothing
            bound = f"bounds [{lo}, {hi}]Hz"
        shown = f"{hz:.1f}" if isinstance(hz, (int, float)) else hz
        return f"{w.get('topic')} {shown}Hz {bound}"
    if kind == "topic_gap":
        return f"{w.get('topic')} max_dt {w.get('max_dt_ms')}ms > max_gap {w.get('max_gap_ms')}ms"
    if kind == "node_missing":
        return f"{w.get('node')} expected alive, not seen"
    return json.dumps(w)


def _lag_detail(topic: str, pub_hz: float, recv_hz: float, deficit: float, windows: int) -> str:
    unit = "window" if windows == 1 else "windows"
    return (f"{topic} recv {recv_hz:.1f}Hz < pub {pub_hz:.1f}Hz "
            f"(-{round(deficit * 100)}%, {windows} {unit}) · {LAG_LIMIT_TEXT}")


def parse_jsonl_line(line: str) -> Window | None:
    """One jsonl record -> Window; anything malformed -> None, never an exception.

    Mirrors the C++ log_reader's tolerance: a truncated tail after a crash or a
    foreign line must not kill a live dashboard.
    """
    line = line.strip()
    if not line.startswith("{"):
        return None
    try:
        rec = json.loads(line)
        if not isinstance(rec, dict):
            return None
        ts_ns = int(rec["ts_ns"])
        window_s = float(rec["window_s"])
        topics = [
            TopicWindow(
                topic=t["topic"],
                pub_inter_hz=t.get("pub_inter_hz"),
                pub_intra_hz=t.get("pub_intra_hz"),
                recv_inter_hz=t.get("recv_inter_hz"),
                recv_intra_hz=t.get("recv_intra_hz"),
                recv_endpoint_seen=bool(t.get("recv_endpoint_seen", False)),
                pub_max_dt_ms=t.get("pub_max_dt_ms"),
                recv_max_dt_ms=t.get("recv_max_dt_ms"),
                pub_loaned_hz=t.get("pub_loaned_hz"),
                recv_loaned_hz=t.get("recv_loaned_hz"),
                pub_agnocast_hz=t.get("pub_agnocast_hz"),
                recv_agnocast_hz=t.get("recv_agnocast_hz"),
            )
            for t in rec.get("topics", [])
        ]
        warns = [
            Warn(
                kind=w.get("kind", "?"),
                topic=w.get("topic"),
                node=w.get("node"),
                detail=_warn_detail(w),
            )
            for w in rec.get("warns", [])
        ]
        endpoints = _jsonl_endpoints(rec.get("endpoints"))
        return Window(ts_ns, window_s, topics, list(rec.get("nodes", [])), warns, endpoints,
                      partial=rec.get("partial") is True,
                      domain_id=_domain_id(rec.get("domain_id")))
    except (KeyError, ValueError, TypeError):
        return None


def _jsonl_endpoints(raw: Any) -> list[EndpointWindow]:
    """The additive "endpoints" array; one bad element costs that element, never the window.

    Same contract as the C++ reader (parseEndpointObject): a non-object element, an
    unknown side, a missing topic or a non-numeric field drops only that entry. A
    missing or non-array key is an empty list.
    """
    if not isinstance(raw, list):
        return []
    out = []
    for e in raw:
        if not isinstance(e, dict) or e.get("side") not in ("pub", "recv"):
            continue  # also a side this reader cannot name
        topic, node = e.get("topic"), e.get("node")
        if not isinstance(topic, str) or not (node is None or isinstance(node, str)):
            continue
        try:
            out.append(EndpointWindow(
                topic=topic,
                side=e["side"],
                id=int(e.get("id", 0)),
                node=node,
                inter_hz=float(e.get("inter_hz", 0.0)),
                intra_hz=float(e.get("intra_hz", 0.0)),
                max_dt_ms=_opt_float(e.get("max_dt_ms")),
                loaned_hz=_opt_float(e.get("loaned_hz")),
                agnocast_hz=_opt_float(e.get("agnocast_hz")),
            ))
        except (ValueError, TypeError, OverflowError):
            continue
    return out


def _domain_id(v: Any) -> int | None:
    """jsonl "domain_id" as the probe writes it, a non-negative JSON integer. Anything else
    is no domain, never a lost window."""
    if isinstance(v, int) and not isinstance(v, bool) and v >= 0:
        return v
    return None


def _domain_id_text(v: str | None) -> int | None:
    """The text header's domain_id=, decimal digits."""
    return int(v) if v is not None and v.isascii() and v.isdigit() else None


def _opt_float(v: Any) -> float | None:
    return None if v is None else float(v)


def _num(s: str) -> float | int:
    """A spec bound as the probe prints it (%g): int when integral, as json.loads would
    read the jsonl twin, so a warn detail reads identically from either format."""
    try:
        return int(s)
    except ValueError:
        return float(s)


def _kv(fields: list[str]) -> dict[str, str]:
    return dict(f.split("=", 1) for f in fields if "=" in f)


# Line kinds of the text format (src/core/window_format.cpp, rate_spec.cpp renderWarnLine).
_TEXT_KINDS = ("TOPIC", "PUB", "RECV", "JITTER", "LOAN", "AGNOCAST", "NODE", "WARN", "EP")


class _TextBlock:
    """One text window under construction, keyed by topic in first-seen order."""

    def __init__(self, ts_ns: int, window_s: float, domain_id: int | None = None):
        self.ts_ns = ts_ns
        self.window_s = window_s
        self.domain_id = domain_id
        self.topics: dict[str, TopicWindow] = {}
        self.nodes: list[str] = []
        self.warns: list[Warn] = []
        self.endpoints: list[EndpointWindow] = []

    def topic(self, name: str) -> TopicWindow:
        tw = self.topics.get(name)
        if tw is None:
            tw = self.topics[name] = TopicWindow(topic=name)
        return tw

    def add(self, parts: list[str]) -> None:
        kind = parts[0]
        # Values are parsed BEFORE the topic is touched: a damaged line must not leave
        # an all-absent topic row behind.
        if kind == "TOPIC" and len(parts) == 3:
            hz = float(parts[2])
            tw = self.topic(parts[1])
            tw.pub_inter_hz = hz
            if tw.pub_intra_hz is None:  # jsonl always carries the pub pair, intra 0.0 by default
                tw.pub_intra_hz = 0.0
        elif kind in ("PUB", "RECV") and len(parts) == 4:
            kv = _kv(parts[2:])
            inter, intra = float(kv["inter"]), float(kv["intra"])
            tw = self.topic(parts[1])
            if kind == "PUB":
                tw.pub_inter_hz, tw.pub_intra_hz = inter, intra
            else:
                tw.recv_inter_hz, tw.recv_intra_hz = inter, intra
                tw.recv_endpoint_seen = True
        elif kind == "JITTER" and len(parts) == 4 and parts[2] in ("pub", "recv"):
            ms = float(_kv(parts[3:])["max_dt_ms"])
            setattr(self.topic(parts[1]), f"{parts[2]}_max_dt_ms", ms)
        elif kind == "LOAN" and len(parts) == 4 and parts[2] in ("pub", "recv"):
            hz = float(_kv(parts[3:])["hz"])
            setattr(self.topic(parts[1]), f"{parts[2]}_loaned_hz", hz)
        elif kind == "AGNOCAST" and len(parts) == 4 and parts[2] in ("pub", "recv"):
            hz = float(_kv(parts[3:])["hz"])
            setattr(self.topic(parts[1]), f"{parts[2]}_agnocast_hz", hz)
        elif kind == "NODE" and len(parts) == 2:
            self.nodes.append(parts[1])
        elif kind == "EP" and len(parts) >= 4 and parts[2] in ("pub", "recv"):
            kv = _kv(parts[3:])
            self.endpoints.append(EndpointWindow(
                topic=parts[1], side=parts[2], id=int(kv.get("id", "0")), node=kv.get("node"),
                inter_hz=float(kv["inter"]), intra_hz=float(kv["intra"]),
                max_dt_ms=float(kv["max_dt_ms"]) if "max_dt_ms" in kv else None,
                loaned_hz=float(kv["loaned_hz"]) if "loaned_hz" in kv else None,
                agnocast_hz=float(kv["agnocast_hz"]) if "agnocast_hz" in kv else None))
        elif kind == "WARN":
            w = self._warn(parts)
            if w is not None:
                self.warns.append(Warn(kind=w["kind"], topic=w.get("topic"), node=w.get("node"),
                                       detail=_warn_detail(w)))

    @staticmethod
    def _warn(parts: list[str]) -> dict | None:
        if len(parts) == 4 and parts[1] == "NODE" and parts[3] == "missing":
            return {"kind": "node_missing", "node": parts[2]}
        if len(parts) != 5 or parts[1] != "TOPIC":
            return None
        kv = _kv(parts[3:])
        if "hz" in kv and kv.get("expected", "").startswith("["):
            lo, _, hi = kv["expected"].strip("[]").partition(",")
            w = {"kind": "topic_rate", "topic": parts[2], "hz": float(kv["hz"]), "min_hz": _num(lo)}
            if hi != "inf":  # jsonl omits an unbounded max
                w["max_hz"] = _num(hi)
            return w
        if "max_dt_ms" in kv and "expected_max_gap_ms" in kv:
            return {"kind": "topic_gap", "topic": parts[2], "max_dt_ms": float(kv["max_dt_ms"]),
                    "max_gap_ms": _num(kv["expected_max_gap_ms"])}
        return None

    def window(self) -> Window:
        return Window(self.ts_ns, self.window_s, list(self.topics.values()), self.nodes, self.warns,
                      self.endpoints, domain_id=self.domain_id)


class LogParser:
    """Streaming parser for ONE probe log, both encodings (issue #58).

    The probe's default is text: a "# ts_ns=... window_s=..." header, TOPIC/PUB/RECV/
    JITTER/LOAN/NODE/WARN (and opt-in EP) lines, and a blank line closing the block.
    jsonl is one record per line. Sniffed per line, like the C++ log_reader, so a file
    the probe was restarted into with the other format reads whole. Text maps onto the same Window
    the jsonl twin of that window parses to: a line the probe did not print is an
    absent field, never zero.

    One instance per file: a text block spans lines, and a poll can end mid-block.
    """

    def __init__(self) -> None:
        self._block: _TextBlock | None = None
        self.windows = 0       # windows produced
        self.unrecognised = 0  # non-blank lines in neither format (foreign file, corruption)

    def feed(self, line: str) -> list[Window]:
        out: list[Window] = []
        s = line.strip()
        if not s:
            self._close(out)
        elif s.startswith("{"):
            self._close(out)  # a jsonl record ends any text block in progress
            w = parse_jsonl_line(s)
            if w is None:
                self.unrecognised += 1
            else:
                out.append(w)
        elif s.startswith("# ts_ns="):
            self._close(out)
            self._block = self._header(s)
            if self._block is None:
                self.unrecognised += 1
        else:
            parts = s.split()
            if parts[0] not in _TEXT_KINDS:
                self.unrecognised += 1
            elif self._block is not None:  # else: orphan of a block we attached mid-way
                try:
                    self._block.add(parts)
                except (KeyError, ValueError):
                    pass  # one damaged line costs that line, not the window
        self.windows += len(out)
        return out

    @staticmethod
    def _header(s: str) -> _TextBlock | None:
        kv = _kv(s[2:].split())
        try:
            return _TextBlock(int(kv["ts_ns"]), float(kv["window_s"]),
                              _domain_id_text(kv.get("domain_id")))
        except (KeyError, ValueError):
            return None

    def _close(self, out: list[Window]) -> None:
        if self._block is not None:
            out.append(self._block.window())
            self._block = None


@dataclass
class TopicState:
    latest: TopicWindow
    rate_history: deque = field(default_factory=lambda: deque(maxlen=60))
    warn_kind: str | None = None
    # Timestamp of the newest window this topic appeared in, and that window's
    # period. The probe omits silent topics per window, so "absent" is a
    # statement, the view renders a topic older than ~1.5 windows as STALE
    # instead of repeating the old rate as if current (PR #32 review). Age is
    # measured in TIME, never in windows counted: windows from every probed
    # process interleave in a shared log, so "3 windows ago" says nothing
    # (77-node Orin stack, 2026-08-23).
    last_ts_ns: int = 0
    window_s: float = 0.0
    # Timestamp of the last rate_history sample. One sample per window PERIOD,
    # whichever process's window arrives first in it, twenty subscribers
    # flushing /tf_static in the same period are one data point, not twenty.
    hist_ts_ns: int = 0
    # Timestamp and period of the newest window that carried the PUB side. The
    # merged record cannot say whether its pub fields are from the last window
    # or from ten minutes ago, and a dead publisher's last rate paired with a
    # live recv 0.0 is exactly the recv_lag false positive to gate out.
    pub_ts_ns: int = 0
    pub_window_s: float = 0.0

    @property
    def rate(self) -> float:
        """Headline rate: publish-side if measured, else receive-side, else 0."""
        for v in (self.latest.pub_inter_hz, self.latest.recv_inter_hz):
            if v is not None:
                return v
        return 0.0


_PUB_FIELDS = ("pub_inter_hz", "pub_intra_hz", "pub_max_dt_ms", "pub_loaned_hz")
_RECV_FIELDS = ("recv_inter_hz", "recv_intra_hz", "recv_max_dt_ms", "recv_endpoint_seen",
                "recv_loaned_hz")


def _merge_sides(into: TopicWindow, tw: TopicWindow) -> None:
    """Fold a window's topic record into the retained one, side by side.

    One process publishes /tf_static; twenty receive it. Each process's window
    carries only its own side, so a recv-only window must refresh the recv
    fields and leave the pub fields, learned from the publisher's window,
    untouched. Absence of a whole side is "this process had no such endpoint",
    not "the rate is now unknown".
    """
    if into is tw:
        return
    if _has_pub(tw):
        for f in _PUB_FIELDS:
            setattr(into, f, getattr(tw, f))
    if _has_recv(tw):
        for f in _RECV_FIELDS:
            setattr(into, f, getattr(tw, f))


def _has_pub(tw: TopicWindow) -> bool:
    return any(getattr(tw, f) is not None for f in _PUB_FIELDS)


def _has_recv(tw: TopicWindow) -> bool:
    return tw.recv_endpoint_seen or any(getattr(tw, f) is not None for f in _RECV_FIELDS[:3])


def _has_recv_rate(tw: TopicWindow) -> bool:
    """A receive side WITH a rate in it. recv_endpoint_seen or a recv gap alone is a
    side with no measurement, and absent is never a 100% deficit."""
    return tw.recv_inter_hz is not None or tw.recv_intra_hz is not None


@dataclass
class _LagTrack:
    """recv_lag state for one (topic, source log) pair: the consecutive-window streak
    and, while active, the live Warn. The same object sits in recent_warns so the
    Warns tab treats it as live while its numbers update, and it freezes at its
    last numbers when it clears."""
    streak: int = 0
    warn: Warn | None = None
    # Newest recv window evaluated, and its period, for the time-based expiry.
    ts_ns: int = 0
    window_s: float = 0.0


class StatsState:
    """Rolling view over the window stream: per-topic history, node liveness, warns."""

    def __init__(self, history: int = 60, lag_tol: float = LAG_TOL_DEFAULT,
                 lag_windows: int = LAG_WINDOWS_DEFAULT):
        self._history = history
        self.lag_tol = lag_tol
        self.lag_windows = lag_windows
        self.topics: dict[str, TopicState] = {}
        self.nodes: dict[str, bool] = {}
        self.warns: list[Warn] = []
        # (ts_ns_when_fired, warn), bounded retention so a one-window
        # transient (a single stall) stays readable with an age instead of
        # blinking for one window period (PR #32 review).
        self.recent_warns: deque = deque(maxlen=50)
        # Keyed by (topic, source log path): one file per process by default, so
        # a healthy subscriber process and a lagging one do not alternate and
        # reset each other's streak. A shared file has no provenance (None).
        self._lag: dict[tuple[str, str | None], _LagTrack] = {}
        self.windows_seen = 0
        self.window_s = 0.0
        # Newest timestamp seen across all processes' windows. Monotone: a late
        # flush from a slow process must not rewind everyone else's age.
        self.last_ts_ns = 0

    # A topic is stale once more than this many of its own window periods have
    # passed since its last window: one missed flush plus scheduling slack.
    STALE_FACTOR = 1.5

    def age_s(self, topic: str) -> float:
        """Seconds between the newest window seen and this topic's last window."""
        return max(0, self.last_ts_ns - self.topics[topic].last_ts_ns) / 1e9

    def is_stale(self, topic: str) -> bool:
        st = self.topics[topic]
        return not self._fresh(max(0, self.last_ts_ns - st.last_ts_ns), st.window_s)

    def _fresh(self, age_ns: float, window_s: float) -> bool:
        """Within STALE_FACTOR periods of the given window. The one rule behind
        stale rows, recv_lag pub/recv pairing and recv_lag expiry."""
        return age_ns <= self.STALE_FACTOR * window_s * 1e9

    def warn_age_s(self, fired_ts_ns: int) -> float:
        return max(0, self.last_ts_ns - fired_ts_ns) / 1e9

    def apply(self, window: Window | None, source: str | None = None) -> None:
        """Fold one window in. source is the log file it came from (None for a
        shared file); it is the provenance the recv_lag trackers are keyed by."""
        if window is None:
            return
        self.windows_seen += 1
        self.window_s = window.window_s
        self.last_ts_ns = max(self.last_ts_ns, window.ts_ns)
        for w in window.warns:
            self.recent_warns.append((window.ts_ns, w))

        for tw in window.topics:
            st = self.topics.get(tw.topic)
            if st is None:
                st = TopicState(latest=tw)
                st.rate_history = deque(maxlen=self._history)
                self.topics[tw.topic] = st
            _merge_sides(st.latest, tw)
            if _has_pub(tw) and window.ts_ns >= st.pub_ts_ns:
                st.pub_ts_ns = window.ts_ns
                st.pub_window_s = window.window_s
            if window.ts_ns >= st.last_ts_ns:
                st.last_ts_ns = window.ts_ns
                st.window_s = window.window_s
            if window.ts_ns - st.hist_ts_ns >= 0.5 * window.window_s * 1e9:
                st.hist_ts_ns = window.ts_ns
                st.rate_history.append(st.rate)

        self.warns = window.warns + self._eval_recv_lag(window, source)
        # Warns are a question about NAMES, answer it with a name map, never
        # record equality (PR #32 review: dataclass float-equality here silently
        # changes behavior on the first TopicWindow schema change). A topic absent
        # from this window but warned about (a gap on a stalled topic that emitted
        # nothing, a recv_lag held by its tracker) still carries its warn; the
        # probe's own verdict outranks a derived one.
        warned = {w.topic: w.kind for w in reversed(self.warns) if w.topic}
        for name, st in self.topics.items():
            st.warn_kind = warned.get(name)

        for n in window.nodes:
            self.nodes[n] = True
        for w in window.warns:
            if w.kind == "node_missing" and w.node:
                self.nodes[w.node] = False

    def _eval_recv_lag(self, window: Window, source: str | None) -> list[Warn]:
        """Derive recv_lag warns (issue #50) from this window's recv sides.

        P is the newest pub observation for the topic, R this window's recv rate,
        each combined by the probe's own rule (pub: busier path, recv: sum). Only
        a recv window advances or resets its tracker; windows from other processes
        neither. A pub observation older than STALE_FACTOR periods (dead or idle
        publisher, KNOWN_ISSUES #12: recv reads an explicit 0.0) cannot pair.
        """
        if self.lag_windows <= 0:
            return []
        if window.window_s > 0:  # the parser tolerates a malformed 0; the tick must survive it
            for tw in window.topics:
                if _has_recv_rate(tw):
                    self._track_recv(tw, source, window)
        self._expire_lag()
        return [t.warn for t in self._lag.values() if t.warn is not None]

    def _track_recv(self, tw: TopicWindow, source: str | None, window: Window) -> None:
        key = (tw.topic, source)
        track = self._lag.get(key)
        if track is None:
            track = self._lag[key] = _LagTrack()
        track.ts_ns, track.window_s = window.ts_ns, window.window_s
        recv = (tw.recv_inter_hz or 0.0) + (tw.recv_intra_hz or 0.0)
        pub = self._paired_pub_hz(tw.topic, window)
        self._step_lag(track, tw.topic, source, pub, recv, window)

    def _paired_pub_hz(self, topic: str, window: Window) -> float | None:
        """P for a recv window, or None when the topic has no pub observation that
        can pair with it. Window boundaries are per process; two equal periods at
        any phase offset overlap by at least period - |offset|, so within
        STALE_FACTOR of the period the two means agree at steady state. Periods
        more than STALE_FACTOR apart never pair: a publisher flushing every 5 s
        against 1 s subscriber windows reads 100, 0, 0, 0, 0 on a healthy pipe."""
        st = self.topics[topic]
        if st.pub_ts_ns == 0:
            return None
        long_s = max(window.window_s, st.pub_window_s)
        short_s = min(window.window_s, st.pub_window_s)
        if short_s <= 0 or long_s > self.STALE_FACTOR * short_s:
            return None
        if not self._fresh(abs(window.ts_ns - st.pub_ts_ns), long_s):
            return None
        return max(st.latest.pub_inter_hz or 0.0, st.latest.pub_intra_hz or 0.0)

    def _step_lag(self, track: _LagTrack, topic: str, source: str | None,
                  pub: float | None, recv: float, window: Window) -> None:
        if pub is None or pub <= 0:
            track.streak, track.warn = 0, None
            return
        deficit = (pub - recv) / pub
        # Two thresholds: the relative tolerance, and an absolute floor of two
        # messages per window, since one message can cross a window boundary
        # from phase offset alone (a 20% swing at 1 Hz on 5 s windows). A
        # shortfall inside the floor is healthy whatever the ratio says.
        inside_floor = pub - recv <= 2.0 / window.window_s
        if inside_floor or deficit <= self.lag_tol:
            if inside_floor or deficit <= self.lag_tol / 2:
                track.streak, track.warn = 0, None
            return  # else hysteresis band: hold, neither flap nor re-fire
        track.streak += 1
        if track.streak < self.lag_windows:
            return
        if track.warn is None:  # transition to active: one recent_warns entry, not one per window
            track.warn = Warn("recv_lag", topic=topic, source=source)
            self.recent_warns.append((window.ts_ns, track.warn))
        w = track.warn
        w.pub_hz, w.recv_hz, w.deficit, w.windows = pub, recv, deficit, track.streak
        w.detail = _lag_detail(topic, pub, recv, deficit, track.streak)

    # A tracker idle for this many of its own periods is dropped, or one per
    # process that ever flushed would be kept and scanned on every window.
    LAG_PRUNE_PERIODS = 10

    def _expire_lag(self) -> None:
        # A subscriber process that exits stops flushing while the publisher's
        # windows keep the row live; a warn with no recv observation behind it
        # for more than STALE_FACTOR periods is cleared, by time, like stale rows.
        for key, track in list(self._lag.items()):
            age_ns = self.last_ts_ns - track.ts_ns
            if age_ns > self.LAG_PRUNE_PERIODS * track.window_s * 1e9:
                del self._lag[key]
            elif track.warn is not None and not self._fresh(age_ns, track.window_s):
                track.streak, track.warn = 0, None


def sparkline(values, width: int = 16) -> str:
    """Render a series as block characters, right-aligned, padded to width."""
    vals = list(values)[-width:]
    if not vals:
        return " " * width
    lo, hi = min(vals), max(vals)
    span = hi - lo
    if span <= 0:
        line = BLOCKS[3] * len(vals)
    else:
        line = "".join(BLOCKS[round((v - lo) / span * (len(BLOCKS) - 1))] for v in vals)
    return line.rjust(width)
