# ros2_pulse

**The heartbeat of your ROS 2 graph.** A low-overhead probe that measures per-topic message
rate and active-node liveness for both inter-process and intra-process traffic, on stock ROS 2
binaries, with no rebuild, no privileges and no network traffic. The counting hot path costs
under a nanosecond per message; the whole probe costs about 2 % of workload CPU on a harsh
4,900 msg/s stress and less on real graphs.

Linux only: the probe is an `LD_PRELOAD` shim, tested on glibc. macOS and Windows are not supported.

[![CI](https://github.com/TanayK07/ros2_pulse/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/TanayK07/ros2_pulse/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Lyrical-blue)](https://docs.ros.org/)
[![License](https://img.shields.io/badge/license-Apache%202.0-green)](LICENSE)
[![Docs](https://img.shields.io/badge/docs-tanayk07.github.io%2Fros2__pulse-7b61c4)](https://tanayk07.github.io/ros2_pulse/)

![pulse-top: live terminal dashboard over the probe's jsonl log, catching a /scan stall and a /cmd_vel rate sag as they happen](docs/assets/pulse-top-demo.gif)

*`pulse-top --demo`: the probe's log, live. Sparklines per topic, intra-process rates, structured warnings with ages. Install: `pipx install ros2-pulse-top` ([details](tools/pulse-top/#install)).*

[![40-second launch video: the cost of ros2 topic hz and echo, the one-line probe, pulse-top catching a stall, the measured numbers](docs/assets/launch-video-poster.jpg)](https://www.youtube.com/watch?v=kxVW-43J12M)

*Forty seconds on what watching a topic costs and what the probe does instead. [Watch the video](https://www.youtube.com/watch?v=kxVW-43J12M) (40 s, YouTube) or read the [docs](https://tanayk07.github.io/ros2_pulse/).*

*The long version, for systems programmers: [Watching a ROS 2 topic changes it](docs/blog/2026-09-18-watching-a-ros2-topic-changes-it.md), the observer-effect measurement and the symbol-interposition trick that avoids it.*

---

## Why

The question in production is simple: is every topic flowing at the rate it should, and which
nodes are alive? The existing tools each fall short of answering it.

- `ros2 topic hz` and `ros2 topic echo` subscribe to one topic at a time. Watching a single
  100 KB topic costs 7 % of a core with `hz` and 31 % with `echo`, they cannot see intra-process
  messages at all, and pointing `hz` at an intra-process topic makes the publisher start
  serializing every message, which raised the watched process's CPU by 52 % in our
  [measurements](bench/RESULTS.md#observer-effect-what-watching-a-topic-with-the-stock-cli-costs-2026-08-23).
- Built-in topic statistics are
  [bypassed by intra-process comms](https://github.com/ros2/rclcpp/issues/2911) on Humble-class
  binaries, so composable nodes carrying point clouds lose all introspection. This is fixed on
  `rolling` by [rclcpp#3130](https://github.com/ros2/rclcpp/pull/3130) (merged April 2026),
  but [rclcpp#3203](https://github.com/ros2/rclcpp/pull/3203) (merged October 2026) then removed
  the built-in statistics publisher from `rolling` altogether, so the next distro will not ship
  it. [`pulse_bridge`](#publishing-on-statistics-pulse_bridge) publishes the same
  `/statistics` messages without it.
- `ros2_tracing` / LTTng is built for offline analysis: a session daemon plus post-processing
  of a CTF trace just to get a rate. On Humble it also needs ROS rebuilt with the lttng-ust
  backend (Jazzy and newer trace out of the box).
- CARET (Tier IV) uses the same hook layer as this probe, LD_PRELOAD over tracetools, which is
  a useful independent validation of the mechanism. It is built for deep offline latency and
  chain analysis and needs LTTng, a source build (on Humble with forked rclcpp and ros2_tracing)
  and Jupyter post-processing. Complementary, not always-on. Both can be preloaded together, but
  the probe has to come first. CARET's `setenv_caret.bash` sets `LD_PRELOAD`, so source it and
  then run
  `export LD_PRELOAD=$(ros2 pkg prefix ros2_pulse)/lib/libros2_pulse.so:$LD_PRELOAD`. With
  `libcaret.so` first the probe writes nothing, because CARET does not pass the node, publisher
  and subscription init tracepoints on. [CI-tested](test/caret/test_caret_stacking.py) on Jazzy
  under a live LTTng session.
- eBPF uprobes need `CAP_SYS_ADMIN`, debugfs and a kernel with BTF and uprobes, which is often
  a non-starter on Jetson and other embedded targets, and they pay a kernel trap per message.

`ros2_pulse` hooks the tracetools instrumentation layer that rclcpp already calls on every
publish and every callback, counts in-process with a lock-free hot path, and writes ready-to-read
Hz to a small rolling file.

## What you get

```
# ts_ns=1782887153899445923 window_s=5.000 domain_id=0
TOPIC /scan 20.000000                      # publish-side, inter-process
PUB   /points inter=0.000000 intra=30.000000   # publish-side incl. intra (Iron+)
RECV  /scan inter=20.000000 intra=0.000000 # receive-side, BOTH transports
RECV  /points inter=0.000000 intra=30.000000   # <- intra-process, invisible to other tools on Humble
JITTER /scan recv max_dt_ms=21.284             # largest inter-arrival gap (opt-in, see below)
LOAN  /cloud pub hz=30.000000                  # middleware-loaned share of the publishes (see below)
NODE  /perception
NODE  /planner
WARN  TOPIC /scan hz=1.200000 expected=[18,22]  # only with an expected-rate spec (see below)
```

If a sidecar exporter or a log shipper is reading instead of a person, `ROS_TOPIC_STATS_FORMAT=jsonl`
writes every window as one JSON object per line with the same gates and values. See
[JSON Lines output](#json-lines-output-ros_topic_stats_formatjsonl). Dashboards that already
read rclcpp's built-in topic statistics (removed in `rolling` by
[rclcpp#3203](https://github.com/ros2/rclcpp/pull/3203)) get the same numbers on `/statistics`
from the [`pulse_bridge`](#publishing-on-statistics-pulse_bridge) sidecar, and Prometheus, OTLP and
Grafana get them from [`pulse-export`](#prometheus-otlp-and-grafana-pulse-export).

## How it works

`libros2_pulse.so` is injected with `LD_PRELOAD`. It exports the same symbols as
`libtracetools.so`'s tracepoint API (`ros_trace_rcl_publish`, `ros_trace_callback_start`, the
init tracepoints and so on). The dynamic linker binds rclcpp's calls to ours first; each
interposer records a stat and forwards to the real function through `dlsym(RTLD_NEXT, ...)`.
rclcpp calls these functions unconditionally (the LTTng enable check is inside them), so the
probe works with no tracing session and adds no DDS traffic.

- Intra-process visibility comes from `callback_start(callback, is_intra_process)`, which fires
  for every subscription callback regardless of transport.
- Every publisher handle and every subscription handle has its own counter, attributed to the
  node that created it (`rcl_publisher_init` / `rcl_subscription_init` carry the node handle,
  `rcl_node_init` names it). The per-topic `TOPIC` / `RECV` rates are summed from those at flush
  time, and the per-endpoint split is written too (see
  [Per-node, per-endpoint breakdown](#per-node-per-endpoint-breakdown)).
- The hot path is a per-endpoint relaxed atomic increment behind a 256-slot thread-local cache
  with a stride-breaking hash. No global lock, no per-message string hashing. Counting costs
  about 0.3 ns/op on a fixed endpoint and 0.6 to 1.2 ns/op alternating across a working set on
  the reference box, two orders of magnitude under a single LTTng-UST tracepoint (about 158 ns).
- Loaned messages are the one thing a tracepoint cannot tell apart from a copy, so the probe
  also wraps two rcl functions by name, `rcl_publish_loaned_message` and
  `rcl_take_loaned_message`. rclcpp calls them only when the middleware really loans, so each
  successful call is counted as a loan and reported as an additive `LOAN <topic> pub|recv hz=`
  line (a subset of the `TOPIC` / `RECV` total, absent when zero). See
  [docs/DESIGN.md](docs/DESIGN.md#loaned-messages-wrapping-rcl-not-a-tracepoint).
- Serialized takes get the same treatment: on Humble, rclcpp's `GenericSubscription` (what
  `ros2 bag record` and `create_generic_subscription` use) fires no callback tracepoint and the
  rmw fires no take tracepoint, so the probe also wraps `rcl_take_serialized_message` and counts
  a take there only when no tracepoint already did. See
  [docs/DESIGN.md](docs/DESIGN.md#serialized-takes-wrapping-rcl_take_serialized_message).
- [agnocast](https://github.com/autowarefoundation/agnocast) zero-copy traffic never reaches
  rcl, but libagnocast has tracepoints of its own (`ros_trace_agnocast_*`), which the probe
  interposes the same way. agnocast messages count into the inter rates, and their share is an
  additive `AGNOCAST <topic> pub|recv hz=` line (`pub_agnocast_hz` / `recv_agnocast_hz` in
  jsonl). Preload the probe next to agnocast's heaphook:
  `LD_PRELOAD=libagnocast_heaphook.so:<probe>`. Fully counted with Humble's
  `ros-humble-agnocastlib`; Jazzy's deb no longer calls its publish and callback-delivery hooks,
  so there only takes are counted, and agnocast publishers and callback subscriptions are left
  out rather than reported at 0 Hz. agnocast's bridge manager (`agno_br_<pid>`, forked by every
  agnocast process in the default bridge mode) writes a log of its own. See
  [docs/DESIGN.md](docs/DESIGN.md#agnocast-its-own-tracepoints).
- A background timer snapshots and resets the counts every `ROS_TOPIC_STATISTICS_PUBLISH_PERIOD`
  seconds and appends the rates to `ROS_TOPIC_STATS_OUTPUT_FILE`.

The pure C++ core (`core/`) has no ROS dependency and is unit tested on its own; the probe layer
(`probe/`) is a thin `LD_PRELOAD` shim.

## Install

### apt

Binary packages are built for Humble, Jazzy and Lyrical:

```bash
sudo apt update && sudo apt install ros-$ROS_DISTRO-ros2-pulse
```

All three are in the main ROS 2 apt repository, so that line is all they need. Kilted reached end
of life on November 30, 2026: the line still installs 0.9.2 there, and newer versions need a
[source build](#from-source). A new release sits in `ros2-testing` for a few weeks before the
distro's next sync; to get it before that, add the testing repository first:

```bash
echo "deb [signed-by=/usr/share/keyrings/ros2-archive-keyring.gpg] http://packages.ros.org/ros2-testing/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2-testing.list
sudo apt update
```

On a machine set up before the `ros2-apt-source` package the key is
`/usr/share/keyrings/ros-archive-keyring.gpg`; use whichever keyring your
`/etc/apt/sources.list.d/ros2.*` file names.

### From source

```bash
cd ~/ros2_ws/src && git clone https://github.com/TanayK07/ros2_pulse.git
cd ~/ros2_ws && colcon build --packages-select ros2_pulse && source install/setup.bash
```

### pulse-top

The [`pulse-top`](tools/pulse-top/) dashboard installs separately, no ROS environment needed:

```bash
sudo apt install pipx && pipx ensurepath   # once
pipx install ros2-pulse-top
```

Or `uv tool install ros2-pulse-top`. Containers and the system-pip route: [pulse-top install](tools/pulse-top/#install).

Requires ROS 2 Humble, Jazzy or Lyrical (all CI-tested on stock `ros:<distro>` images,
see [Compatibility](#compatibility)) and a `libtracetools.so` with instrumentation compiled in,
which is the default on stock and Isaac binaries. Verify with:

```bash
nm -D $(ros2 pkg prefix tracetools)/lib/libtracetools.so* | grep -c ros_trace
```

## Usage

```bash
export LD_PRELOAD=libros2_pulse.so                      # resolved from the sourced workspace
export ROS_TOPIC_STATS_OUTPUT_FILE=/tmp/pulse.log       # default: $TMPDIR (or /tmp)/topic_freq.<pid>.log
export ROS_TOPIC_STATISTICS_PUBLISH_PERIOD=5.0          # seconds
export ROS_PULSE_EMIT_IDLE=1                            # optional; default 0, see below
ros2 launch your_stack your.launch.py
tail -f /tmp/pulse.log
```
A missing preload library is non-fatal (`ld.so` warns and ignores it), so the variable is safe to
set fleet-wide.

### Environment variables

| Variable | Default | Meaning |
|---|---|---|
| `ROS_TOPIC_STATS_OUTPUT_FILE` | `$TMPDIR/topic_freq.<pid>.log` (`/tmp` if `TMPDIR` unset) | Where the stats file is appended. Per process by default; set an explicit path to share one file on purpose. The default open refuses symlinks (`O_NOFOLLOW`) because it lives in a world-writable directory; an explicit path may be a symlink. |
| `ROS_TOPIC_STATS_OUTPUT_DIR` | unset | An absolute directory for the per-process files (`<dir>/topic_freq.<pid>.log`) when `ROS_TOPIC_STATS_OUTPUT_FILE` is unset. Unlike pointing `TMPDIR` there, it moves only the probe's file, so a launcher can give each run its own directory. It is not created. A relative value is ignored, with one line on stderr. pulse_bridge and pulse-top look there first. Since 0.9.3. |
| `ROS_TOPIC_STATISTICS_PUBLISH_PERIOD` | `5.0` | Flush/snapshot window, in seconds. |
| `ROS_TOPIC_STATS_MAX_BYTES` | `10485760` (10 MiB) | Size cap: at or over it the file rotates to `<path>.1` (single generation, worst-case disk = 2x cap per process). `0` disables rotation (pure append). The file is reopened per window, so external logrotate also works. |
| `ROS_TOPIC_STATS_JITTER` | `0` | When `1`, measure per-endpoint inter-arrival gaps and emit a `JITTER <topic> <side> max_dt_ms=...` line for each side that saw traffic. Any `max_gap_ms` rule in the spec also switches it on, so a declared rule is never silently unchecked. Costs one clock read per message: +24 ns on x86-64, +51 ns on a Jetson AGX Orin, about 0.01 to 0.03 % of a core at 4,900 msg/s ([measured](test/orin/RESULTS.md)). Opt-in for that reason. Also feeds the receive-side period distribution and message age that `pulse_bridge` publishes: about +3 ns per receive, plus one wall-clock read (about +26 ns on x86-64) per inter-process take that carries a source timestamp. |
| `ROS_PULSE_EMIT_IDLE` | `0` | When `1`, also emit a `TOPIC /x 0.000000` line for a declared but silent topic (no traffic in the window). By default such topics are omitted so a large graph is not padded with a zero line per silent topic every window. Only the publish-side `TOPIC` line is affected: `RECV` emits an explicit `0.000000` line for topics that have delivered at least once (so a stalled upstream stays visible) and omits never-active topics. |
| `ROS_TOPIC_STATS_EXPECTED` | unset | Path to an expected-rate spec (below). When set, each window is checked at flush time and violations are appended as `WARN` lines. Unreadable or malformed specs warn once on stderr and disable alerting; they never crash the host. |
| `ROS_TOPIC_STATS_QUIET` | `0` | When `1`, suppress the `[ros2_pulse] active` stderr banner, for deployments that parse the wrapped process's stderr. Only the informational banner is silenced. Error diagnostics (unreadable, malformed or zero-rule spec, unwritable output file) still print, because each of those disables something you configured, and silently disabled alerting is the 0.2.0 bug class this flag must not bring back. |
| `ROS_TOPIC_STATS_ENDPOINTS` | `0` | When `1`, text windows also get one `EP` line per publisher / subscription (the [per-endpoint breakdown](#per-node-per-endpoint-breakdown)). jsonl always carries it as the `endpoints` key; text keeps it opt-in so the default text output stays byte-identical. Text `EP` lines need pulse-top / `pulse-export` 0.6.0; 0.5.0 counts them as skipped lines. |
| `ROS_TOPIC_STATS_FORMAT` | `text` | Output encoding: `text` (the block format above, byte-identical to previous releases) or `jsonl` (one JSON object per window per line, see below). Any other value warns once on stderr and falls back to `text`; it never crashes the host. `pulse-check` reads both. |

### JSON Lines output (`ROS_TOPIC_STATS_FORMAT=jsonl`)

For sidecar exporters (Prometheus, OpenTelemetry) and log shippers: each flush window becomes one
JSON object on one line, `\n`-terminated, UTF-8 ([jsonlines.org](https://jsonlines.org/)), so
`tail -f pulse.log | jq .` works as is. Same emit gates, same values, same precisions as the text
format; only the encoding changes.

```json
{"ts_ns":"1782887153899445923","window_s":5.000,"domain_id":0,"topics":[{"topic":"/scan","pub_inter_hz":20.000000,"pub_intra_hz":0.000000,"recv_inter_hz":20.000000,"recv_intra_hz":0.000000,"recv_endpoint_seen":true,"recv_max_dt_ms":21.284}],"nodes":["/perception"],"warns":[{"kind":"topic_rate","topic":"/scan","hz":1.200000,"min_hz":18,"max_hz":22}]}
```

Schema rules, pinned by golden-byte unit tests:

- `ts_ns` is a decimal string, not a JSON number. Epoch nanoseconds (about 1.8e18) exceed
  2^53-1, so a number would silently lose the low digits in every IEEE-754 double consumer
  (JavaScript, `jq`). OTLP/JSON encodes `timeUnixNano` and every (u)int64 field the same way.
- An absent key means "not measured", never 0. `pub_*`/`recv_*` pairs appear only when the
  matching text line would, and `pub_max_dt_ms` / `recv_max_dt_ms` only when gap tracking
  measured that side (`ROS_TOPIC_STATS_JITTER`). A missing gap is unknown, not "perfectly
  smooth".
- With gap tracking on, the receive side also carries what `pulse_bridge` needs for rclcpp's
  `/statistics` fields (jsonl only; the text format is unchanged): `recv_min_dt_ms` and
  `recv_stddev_dt_ms` over the intervals observed in the window (each one between two arrivals on
  the same subscription, pooled over the topic's subscriptions in the process), and `recv_age_avg_ms`,
  `recv_age_min_ms`, `recv_age_max_ms`, `recv_age_stddev_ms`, `recv_age_count` for the message
  age (see [below](#publishing-on-statistics-pulse_bridge)). Each group is absent when it has no
  sample. `recv_age_stddev_ms` alone is also absent when the window's ages spread over more than
  ~71 min (the deviation is then unknown, not 0); a constant clock skew of any size does not
  count toward that, only the spread does.
- `pub_loaned_hz` / `recv_loaned_hz` appear only when the window saw a middleware loan
  (`rcl_publish_loaned_message` / `rcl_take_loaned_message` succeeding). They are subsets of
  `pub_inter_hz` and of the receive total, never added to them.
- `pub_agnocast_hz` / `recv_agnocast_hz` appear only when the window saw agnocast traffic. They
  are subsets of `pub_inter_hz` / `recv_inter_hz`.
- `topics`, `nodes` and `warns` are always present (empty arrays when empty), so `.warns[]`
  needs no null guards. Probe 0.7 adds `endpoints` (also always present in probe output, see
  [below](#per-node-per-endpoint-breakdown)); a record without it comes from an older probe.
- `domain_id` is the process's DDS domain, a JSON number (`domain_id=` at the end of the text
  header). It is the domain rmw joined, read with `rcl_context_get_domain_id()` when `rcl_init`
  runs, so an init-options override (`rclcpp::InitOptions::set_domain_id()`,
  `rclpy.init(domain_id=...)`) wins over `ROS_DOMAIN_ID`. Before the first `rcl_init`, or if
  that rcl call is unavailable, the probe falls back to `ROS_DOMAIN_ID` (unset or empty is 0;
  anything but a plain decimal integer gives no field). A process whose contexts are in
  different domains (a domain bridge) carries no `domain_id`; neither do older probes.
- `"partial":true` marks the probe's first window after attach and the one written at exit,
  the two it never judges alerts on: the first one's rates are diluted by the time before
  traffic started, the exit one is cut short. Absent on every other window (and in older
  probes). jsonl only; the text header is unchanged.
- `warns` are structured (`kind` is `topic_rate`, `topic_gap` or `node_missing`, with the
  numbers as JSON numbers) rather than preformatted strings. An unbounded `max_hz` omits the
  key, since JSON has no `Infinity`. The text `WARN` line is a rendering of the same data.
  `pulse-top`'s `recv_lag` (callbacks under the publish rate, compared across two processes'
  windows) is derived by that consumer and never written by the probe.
- Topic and node names are escaped per RFC 8259, so a hostile name cannot break the
  one-object-per-line framing.

`pulse-check` sniffs the format per line (a `{` first byte can only be a jsonl record), so
watchdog and CI gating work unchanged on jsonl logs. A file of non-probe JSON still exits 2
(`no probe windows`) rather than passing.

### Per-node, per-endpoint breakdown

The probe counts per publisher handle and per subscription handle, and attributes each one to
the fully qualified name of the node that created it. The `TOPIC` / `RECV` rates are the per-topic
sums of these, as before. The split itself is written as an additive `endpoints` array in jsonl
(always) and as `EP` lines in text (with `ROS_TOPIC_STATS_ENDPOINTS=1`):

```
EP /scan pub id=3 node=/lidar inter=20.000000 intra=0.000000 max_dt_ms=52.500
EP /scan recv id=7 node=/local_costmap/local_costmap inter=20.000000 intra=0.000000
EP /scan recv id=8 node=/local_costmap/local_costmap inter=20.000000 intra=0.000000
```

```json
"endpoints":[{"topic":"/scan","side":"pub","id":3,"node":"/lidar","inter_hz":20.000000,"intra_hz":0.000000,"max_dt_ms":52.500}, ...]
```

- `side` is `pub` or `recv`. `inter` / `intra` mean the same as on the `PUB` / `RECV` lines, for
  this one handle. Receives are counted where the topic rates count them: `callback_start` for
  rclcpp (both transports), a successful `rmw_take` for rclpy and other rcl clients, and a
  successful `rcl_take_serialized_message` where neither fires (Humble's `GenericSubscription`).
- `id` is unique within the process for the endpoint's lifetime. Two subscriptions of one node on
  one topic (two costmap layers on `/scan`) are two entries with two ids, never one summed rate.
- `node` is absent when the probe never saw that node's `rcl_node_init`.
- `max_dt_ms` is this handle's own largest inter-arrival gap (with `ROS_TOPIC_STATS_JITTER=1`),
  so a second subscription that stopped receiving shows its own stall. The per-topic `JITTER`
  line keeps measuring the gap between any two messages on the topic in the process.
  `loaned_hz` is this handle's loaned subset and `agnocast_hz` its agnocast subset. All are
  absent when not measured.
- jsonl only, with gap tracking on: a subscription also carries its own receive distributions,
  the per-subscription twins of the topic's `recv_*_dt_ms` / `recv_age_*` keys: `avg_dt_ms`,
  `min_dt_ms`, `stddev_dt_ms`, `dt_count` over its observed intervals, and `age_avg_ms`,
  `age_min_ms`, `age_max_ms`, `age_stddev_ms`, `age_count` for its message age. Each group is
  absent when it has no sample. The text `EP` line does not carry them.
- An entry is written under the same gates as the topic lines: traffic this window, a proven
  subscription at an explicit 0.0, a tracked gap, or `ROS_PULSE_EMIT_IDLE=1`. `/rosout`,
  `/parameter_events` and `/diagnostics` are filtered as before.
- Node liveness (`NODE` lines) now looks only at a node's own endpoints. In a component
  container, one node's log line on `/rosout` no longer keeps every other node in the process
  alive.
- A destroyed publisher or subscription (`rcl_publisher_fini` / `rcl_subscription_fini`, or its
  node's `rcl_node_fini`) is written once more if its last window carried traffic, then never
  again.
- Readers: `pulse-check` and `pulse_bridge` from this release read both encodings of the split.
  pulse-top / `pulse-export` 0.6.0 read both. 0.5.0 ignores the jsonl key but does not know the
  text `EP` line: with `ROS_TOPIC_STATS_ENDPOINTS=1` it counts every `EP` line as a skipped line
  (`ros2_pulse_lines_skipped_total` grows by the number of endpoints each window).

### Publishing on `/statistics` (`pulse_bridge`)

If something already consumes rclcpp's built-in topic statistics, `pulse_bridge` republishes the
probe's windows there: one `statistics_msgs/MetricsMessage` per topic per window, in the same
shape (`unit` `ms`, `AVERAGE` = message period, `SAMPLE_COUNT` = messages in the window). With
jitter tracking on (`ROS_TOPIC_STATS_JITTER=1`) the receive side adds `MAXIMUM`, `MINIMUM` and
`STDDEV` of the inter-arrival period. Points are in libstatistics_collector's order (`AVERAGE`,
`MAXIMUM`, `MINIMUM`, `SAMPLE_COUNT`, `STDDEV`); in this default layout an unmeasured point is
left out. Intra-process topics
included, which is what the built-in statistics cannot report on Humble
([rclcpp#2911](https://github.com/ros2/rclcpp/issues/2911)).

The built-in publisher is gone from `rolling` as of
[rclcpp#3203](https://github.com/ros2/rclcpp/pull/3203), so the next distro will not have it.
Existing `/statistics` consumers keep working by running `pulse_bridge` instead: same message
type, same topic, no change to the nodes being measured.

`metrics_source:=metric` switches to rclcpp's own layout: `metrics_source` is the metric name
(`message_period`, `message_age`) instead of the topic, as the built-in publisher wrote it, and
every receive-side topic gets a `message_age` message before its `message_period` one, as
upstream's per-subscription collectors published them; with no age measured that window it is
empty (`SAMPLE_COUNT` 0). Publisher-only topics are left out of this layout: upstream had no
collector for them, and without the topic name a publish rate would read as a receive period.
Every message there carries
all five points, an unmeasured one as NaN, as libstatistics_collector does for an empty window,
so consumers that index the points by position read it unchanged. The age is measured at
`rmw_take`: the local wall clock minus the DDS source timestamp, so it is publish-to-take latency.
That matches rclcpp Jazzy+ (`now - message_info.source_timestamp`, negative ages kept when the
publisher's clock runs ahead of ours). Humble / Iron rclcpp computed age from the message's
`header.stamp` instead, which the probe cannot read without the message type; for a driver that
stamps at publish the two agree, for a stamp taken at sensor acquisition that age also included
the time before publish. Age needs jitter tracking and an inter-process delivery through an rmw
that emits `rmw_take` (Cyclone DDS, Fast DDS); an intra-process delivery itself never reaches
`rmw_take` and carries no age. One exception: with intra-process comms on and a subscriber in
another process as well, the publisher also sends every message over DDS, and the same-process
subscription's DDS reader still takes that copy at `rmw_take` before rclcpp discards it as
already delivered. That copy is age-sampled, so `message_age` then reflects the DDS path to this
process; the counts and the receive period are unaffected (they come from `callback_start`).
Like upstream, that layout does not carry the topic name.

```bash
# Probed processes write jsonl (the bridge reads line by line; text windows span lines).
export ROS_TOPIC_STATS_FORMAT=jsonl
LD_PRELOAD=$(ros2 pkg prefix ros2_pulse)/lib/libros2_pulse.so ros2 launch my_robot bringup.launch.py

# One sidecar per machine. Follows $TMPDIR/topic_freq.*.log by default and picks up
# processes that start later.
ros2 run ros2_pulse pulse_bridge
ros2 topic echo /statistics
```

It is a separate process on purpose. The probe stays out of the DDS graph and never links
rclcpp, so watching the numbers still cannot perturb them; what joins the graph is one small
message per topic per window from a process that is not the one under test.

| Parameter | Default | Meaning |
|---|---|---|
| `files` | `[]` | Explicit log paths to follow. |
| `glob` | `$TMPDIR/topic_freq.*.log` | Re-expanded on every poll, so a probed process that starts later is picked up. |
| `topic` | `/statistics` | Where to publish. |
| `unit` | `ms` | `ms`: `AVERAGE` is the message period (built-in convention). `Hz`: `AVERAGE` is the rate, no `MINIMUM` / `MAXIMUM` / `STDDEV`. |
| `poll_period_s` | `1.0` | How often the logs are read. |
| `source_name` | `""` | `measurement_source_name`. Empty: the window's single node name, or `ros2_pulse` when the process has several. |
| `metrics_source` | `topic` | `topic`: `metrics_source` is the topic name, `message_period` only. `metric`: rclcpp's layout, receive-side topics only, `metrics_source` is `message_age` / `message_period`, all five points (NaN when unmeasured). |

The rate is taken at the subscription when the process has one (what the built-in statistics
measure) and at the publisher otherwise. Inter- and intra-process paths report the busier of
the two, not the sum: one publish can hit both tracepoints. A text-format log is refused with
one warning per file.

#### graph-monitor (`rosgraph_monitor_msgs/TopicStatistics`)

With `graph_monitor:=true` the bridge also publishes one
[`rosgraph_monitor_msgs/TopicStatistics`](https://github.com/ros-tooling/graph-monitor) per
window on `/topic_statistics` (`graph_monitor_topic`), the input
[graph-monitor](https://github.com/ros-tooling/graph-monitor) checks topic deadlines against
([graph-monitor#14](https://github.com/ros-tooling/graph-monitor/issues/14)).

```bash
# A 1 s probe window: graph-monitor flags an endpoint Stale (ERROR) after 3 s without a statistic.
export ROS_TOPIC_STATS_FORMAT=jsonl ROS_TOPIC_STATISTICS_PUBLISH_PERIOD=1 ROS_TOPIC_STATS_JITTER=1
LD_PRELOAD=$(ros2 pkg prefix ros2_pulse)/lib/libros2_pulse.so ros2 launch my_robot bringup.launch.py

ros2 run ros2_pulse pulse_bridge --ros-args -p graph_monitor:=true
```

graph-monitor's `topic_statistics.stale_timeout_ms` (3000 by default) is the constraint: one
statistic per endpoint arrives per probe window, up to `poll_period_s` late, so
`ROS_TOPIC_STATISTICS_PUBLISH_PERIOD` (5 s by default) plus `poll_period_s` must stay under it, or
every endpoint reads `Stale topic statistics` between windows. The bridge warns once per log
when a window breaks that; if you raise graph-monitor's timeout instead, pass the same value as
`graph_monitor_stale_timeout_ms`. `ROS_TOPIC_STATS_JITTER=1` is optional and adds `min`, the
interval `mean`, `max` and `TAKE_AGE`.

| Parameter | Default | Meaning |
|---|---|---|
| `graph_monitor` | `false` | Also publish `rosgraph_monitor_msgs/TopicStatistics`. |
| `graph_monitor_topic` | `/topic_statistics` | Where to publish those. |
| `graph_monitor_stale_timeout_ms` | `3000` | graph-monitor's `topic_statistics.stale_timeout_ms`, only used for the warning above. |

| `TopicStatistic` field | Filled with |
|---|---|
| `statistic_type` | `PUBLISHED_PERIOD` per publisher, `RECEIVED_PERIOD` per subscription, and `TAKE_AGE` per subscription when its message age was measured. |
| `node_name`, `topic_name` | The endpoint's owning node (`/ns/name`) and the topic. |
| `window_count` | Periods: messages in the window (rate x window length). `TAKE_AGE`: age samples. |
| `mean` | `RECEIVED_PERIOD`: mean of the subscription's own inter-arrival intervals when jitter tracking is on (what graph-monitor's shim averages), else 1 / rate. `PUBLISHED_PERIOD`: 1 / rate. Busier of the inter- and intra-process paths. `TAKE_AGE`: mean age. |
| `max` | Periods: the endpoint's largest inter-arrival gap when jitter tracking is on (a stall still open at the window's end included), else 0. `TAKE_AGE`: largest age. |
| `min` | `RECEIVED_PERIOD`: smallest interval, `TAKE_AGE`: smallest age, when jitter tracking is on, else 0. `PUBLISHED_PERIOD`: always 0, not tracked. |

`TAKE_AGE` is the probe's `message_age` (see above): jitter tracking on, inter-process takes
with a DDS source timestamp. graph-monitor does not evaluate it today. A negative age (the
publisher's clock ahead of this host's) is sent as 0, since `Duration` there is a span.

Each publisher and subscription is reported under its own node, from the probe's per-endpoint
split, so a component container reports every node it hosts. graph-monitor keeps one statistic
per (node, topic): a node with two subscriptions (or two publishers) on one topic reports the
slower one, never the sum, and nothing when one of them stalled. Endpoints of a node the probe
never saw initialize, and `/rosout` / `/parameter_events`, are not sent. A log from a probe
older than the per-endpoint split only carries per-process sums: there a process with several
active nodes is skipped with a warning rather than credited to the wrong node. An endpoint with
zero traffic is left out, so graph-monitor's stale timeout flags it.

Partial windows (`"partial":true`, see the jsonl schema) send no `PUBLISHED_PERIOD`, and
`RECEIVED_PERIOD` only when jitter tracking measured the subscription's interval mean, since
1 / rate there reads slower than the topic is. The cost is at startup: graph-monitor starts an
endpoint's stale clock when it discovers it, so a publisher's first statistic comes one window
later, and it reads `Stale topic statistics` (ERROR) in between when two windows plus
`poll_period_s` exceed `stale_timeout_ms`. The alternative was a wrong "sending too slowly" WARN
on every start.

`timestamp` is the bridge's system-clock time at publish, as graph-monitor's own shim stamps
it (graph-monitor measures staleness from it), not the window's end. `rosgraph_monitor_msgs` is
released for Humble through Rolling; a source build without it still builds the bridge, and the
parameter then only warns.

#### diagnostic_aggregator (`/diagnostics`)

With `diagnostics:=true` the bridge also publishes a `diagnostic_msgs/DiagnosticArray` on
`/diagnostics` every poll, so [expected-rate](#expected-rate-alerting) violations reach
`diagnostic_aggregator` (and `rqt_robot_monitor`) without a `DiagnosedPublisher` in each driver.
The verdict is the probe's: the bridge maps the `warns` of each process's latest window onto
levels and does not re-judge the rates.

```bash
export ROS_TOPIC_STATS_FORMAT=jsonl ROS_TOPIC_STATS_EXPECTED=/etc/pulse/expected.yaml
LD_PRELOAD=$(ros2 pkg prefix ros2_pulse)/lib/libros2_pulse.so ros2 launch my_robot bringup.launch.py

ros2 run ros2_pulse pulse_bridge --ros-args -p diagnostics:=true -p hardware_id:=robot1 \
  -p expected_file:=/etc/pulse/expected.yaml
```

| Status name | Level |
|---|---|
| `ros2_pulse: <topic> (<side>)` | One per spec rule (`, inter` / `, intra` appended for a transport rule). `OK`, or `WARN` while the probe reports a `topic_rate` or `topic_gap` warn for it. Values: `hz`, `min_hz` / `max_hz` / `max_gap_ms` when the rule sets them, `max_dt_ms` when gap tracking measured it. |
| `ros2_pulse: node <name>` | One per spec node. `OK` while a window lists it, `ERROR` (`missing`) on a `node_missing` warn. |
| `ros2_pulse: log <file>` | One per log. `ERROR` (`stale: no window for N s`) once no window has arrived for two window periods plus `poll_period_s`, the same rule `pulse-export` uses. Values: `path`, `age_s`, `window_s`, `nodes`. |
| `ros2_pulse: <topic>` | A topic warn no spec rule accounts for (no spec given to the bridge, or the probe runs a different one): `WARN`, side unknown. |

The spec is read for its rules and nodes, so a rule that holds still has an `OK` status rather
than none. `expected_file` defaults to `$ROS_TOPIC_STATS_EXPECTED`; without either, only warns,
`missing` nodes and log staleness are reported. Probe warns carry no side, so the bridge matches
each one to a rule by topic, bounds and the observed value in the same window.

Only rules and nodes some process hosts get a status: a rule on a topic no probed process has
on that side, or a node no process knows, is left out, since it may belong to another machine's
bridge. Several processes on one rule fold into one status with the worst level (and on a tie the
slowest rate). A stale log's windows are not used, its status is the `ERROR`; after five minutes
of silence the log is dropped. Staleness is measured from the file's modification time, so a log
left over from an earlier run reads as stale at once. A process that exits cleanly writes a
final partial window; when that is a log's latest window, the log and all its statuses are dropped
at once rather than read as stale. With `diagnostics_all_topics:=true` every other topic and side in
the logs is reported too, as `OK` with its `hz`.

| Parameter | Default | Meaning |
|---|---|---|
| `diagnostics` | `false` | Also publish `diagnostic_msgs/DiagnosticArray`. |
| `diagnostics_topic` | `/diagnostics` | Where to publish it. |
| `hardware_id` | `""` | `hardware_id` of every status. |
| `diagnostics_all_topics` | `false` | Also report topics without a rule, as `OK`. |
| `expected_file` | `""` | The expected-rate spec. Empty: `$ROS_TOPIC_STATS_EXPECTED` when set. |

### Prometheus, OTLP and Grafana (`pulse-export`)

`pulse-export` ships with pulse-top (`pipx install ros2-pulse-top`) and serves the probe's logs
(text or jsonl) as Prometheus metrics on `:10061/metrics` (per-topic publish and callback rates, gaps,
`recv_lag`, warns, node liveness, per-process window age), optionally pushing the same series
over OTLP/HTTP (`--otlp http://collector:4318`). Standard library only, no ROS dependency, no
graph presence. To see a probed robot on a Grafana dashboard:

```bash
docker compose -f examples/grafana/docker-compose.yml up --build   # then open http://localhost:3000
```

Metric names, labels and staleness rules: [docs/EXPORT.md](docs/EXPORT.md). Prometheus alerting
rules, with promtool unit tests: [examples/prometheus/](examples/prometheus/ros2_pulse_alerts.yml).

### Expected-rate alerting

Declare what "healthy" means and let the probe say when reality disagrees, for the whole process
tree at once and without per-node `diagnostic_updater` code:

```yaml
# /etc/pulse/expected.yaml, a documented YAML subset (flow-map topic rules; no YAML lib in the probe)
topics:
  /scan:   {min_hz: 18, max_hz: 22, side: recv}   # side: pub|recv (default recv)
  /scan:   {min_hz: 18, side: pub}                # same topic, other end, allowed
  /points: {min_hz: 25, transport: intra}         # transport: inter|intra|any (default any)
nodes: [/perception, /planner]                    # expected alive
```

`transport: any` is the topic's rate however it travels. On the receive side the two buckets are
disjoint deliveries, so they are summed. On the publish side one `publish()` can fire both the
intra-process and the RMW tracepoint for the same message (Iron and newer, and always under
TransientLocal QoS on Jazzy and newer), so the larger bucket is used rather than the sum.

```bash
export ROS_TOPIC_STATS_EXPECTED=/etc/pulse/expected.yaml
```

Violations render inside the normal window block. They are additive, so existing parsers are
unaffected:

```
WARN TOPIC /scan hz=1.200000 expected=[18,22]
WARN NODE /planner missing
```

#### Catching stalls a rate bound cannot see

A windowed mean cannot detect a freeze. At 50 Hz with `min_hz: 45` and the default 5 s window,
the rule fires only below 225 messages, which is more than half a second of dead time. A 400 ms
freeze, 20 lost cycles and catastrophic for a control loop, reports 46 Hz and passes. Widening
the window makes it worse: the same 2 s stall at a 20 s window averages to exactly 45.0 Hz and
never fires. One 500 ms freeze and 500 spread-out 1 ms hiccups both read 45.0 Hz.

`max_gap_ms` bounds the largest inter-arrival gap instead, which does not depend on the window
length:

```yaml
topics:
  /scan:    {min_hz: 45, max_gap_ms: 60, side: recv}   # too slow AND frozen are different faults
  /cmd_vel: {max_gap_ms: 30, side: pub}                # gap-only rules are valid on their own
```

```
WARN TOPIC /scan max_dt_ms=812.400 expected_max_gap_ms=60
```

A rule may violate the rate bound and the gap bound independently, producing two lines. Setting
`max_gap_ms` turns measurement on by itself; you do not also need `ROS_TOPIC_STATS_JITTER=1`.
This also covers control loops driven by `rclcpp::Rate` or a raw `sleep_until` rather than a
timer (`ros2_control`, Nav2, MoveIt Servo): they publish, so their stalls show up here.

A gap is reported in every window it is open in and in the window where the next message
arrives, so a silent topic's gap grows window by window and a `max_gap_ms` rule fires while it
stays silent (a `min_hz` rule fires on the 0 Hz as well). If the whole probed process freezes
(SIGSTOP, a debugger, a VM pause) its flush thread freezes too, so nothing is written during the
stall; the first window after it resumes is one long window (its `window_s` spans the stall) that
carries the full gap, and the cadence restarts from there. Watch window age from outside
(`pulse-top`, `pulse-export`) to see a process that is frozen right now.

Evaluation happens only at flush time (the hot path never sees the spec) and each probed process
only judges endpoints it hosts. The first window (attach ramp-up) and the final atexit window (a
sub-period sliver whose rate is a one-sample estimate) are skipped, so a healthy start or stop
never raises an alert. Their rates are still logged.

`pulse-check` turns any log, or a set of per-process logs, into an exit code for watchdogs,
systemd or CI. It re-derives the verdict from the raw rates of each log's current window and
needs no ROS:

```bash
# live watchdog: the last window IS the current state
pulse-check --spec /etc/pulse/expected.yaml /tmp/pulse.*.log && echo healthy

# post-run CI gate: the stack has exited, so skip its atexit window
pulse-check --spec /etc/pulse/expected.yaml --skip-last /tmp/pulse.*.log

# exit 0: pass   1: violations (printed)   2: bad input, or no log has a window to judge
# a max_gap_ms rule whose logs carry no JITTER line is exit 2, not a pass: the check could not
# be performed, and reporting that as healthy would be wrong. Measured violations still print.
# offline it owns the whole picture: a spec topic in NO log is reported at 0 Hz
```

Which window of a log is judged:

- **jsonl logs** mark the attach window and the exit window `"partial":true` (since 0.7.0).
  They are judged on their last complete window, with or without `--skip-last`, so the exit
  sliver is never judged and the last window of a process killed without one is.
- **Text logs** (and jsonl from older probes) carry no marker and are judged by position: the
  last window, or with `--skip-last` the second-to-last. Use `--skip-last` on logs from a stack
  that has already stopped: the probe's final window is the atexit flush, a sub-period sliver
  whose rate is a one-sample estimate, so gating on it can go red on a healthy shutdown.
- **A log with nothing to judge** (only partial windows, or one window under `--skip-last`: a
  process that lived under about two windows) is noted on stderr and skipped. Short-lived
  helpers in a launch no longer fail the run. Its nodes still count as known, so a spec node
  that only lived there is reported missing.
- **A log whose window ended long before the newest one** (more than two windows plus 5 s
  earlier: a process that exited or crashed early) is noted on stderr and not judged either.
  Its old rates are not the current state, so they cannot satisfy a `min_hz` rule: a topic
  only it published is judged at 0 Hz, and its spec nodes are reported missing. Timestamps are
  wall clock, so logs from several hosts need synchronized clocks.

Exit 2 for "nothing to judge" happens only when no log has a judgeable window; a file with no
probe window at all is still bad input. Notes go to stderr, so stdout stays one WARN line per
violation. Receive rates sum across logs, so `max_hz` belongs on `side: pub`: K subscriber
processes on one topic legitimately report K times the publish rate.

## Benchmarks

Measured in `ros:humble`, `ros:jazzy` and `ros:kilted` containers with a workload of about
4,900 msg/s across 53 mixed topics (30 light at 100 Hz, 8 heavy of about 100 KB at 50 Hz
inter-process, 15 intra-process at 100 Hz), a harsh stress by design. Paired, order-alternated
trials (N=10 per distro) with error bars; the harness and method are in [`bench/`](bench/).

| Method | CPU overhead | Monitor's own cost | Disk | Intra-proc | Stock binaries | Privileges |
|---|---|---|---|---|---|---|
| ros2_pulse | about +2 % at worst-case stress (pooled +1.9 % ± 0.7 % across humble/jazzy/kilted; about 1 µs/msg all in) | in-process | about 22 KB rolling | yes | yes | none |
| eBPF uprobe | noise at this rate¹ | bpftrace process | 0 | yes | yes | CAP_SYS_ADMIN + BTF |
| LTTng / ros2_tracing | captured 0 events on stock binaries² | daemons | CTF (large) | yes | needs rebuild | sessiond |

The counting hot path measures about 0.3 ns/op warm-cache and 0.6 to 1.2 ns/op alternating
endpoints, two orders of magnitude under one LTTng-UST tracepoint (about 158 ns). The
end-to-end 2 % is the diffuse footprint of observing at all (chained tracepoints, cache and TLB
residency), attributed by controlled experiments in [`bench/RESULTS.md`](bench/RESULTS.md).
Real graphs with lower aggregate rates see proportionally less.

¹ A uprobe is a per-event kernel trap of about a microsecond and grows with message rate.
² Stock `libtracetools.so` is not always linked to lttng-ust; then the tracepoints are no-ops.
See [`bench/RESULTS.md`](bench/RESULTS.md).

On a Jetson AGX Orin (aarch64, L4T R36.4, a production 77-node Humble/CycloneDDS stack) the
probe loads into every process on the stock deployed binaries, opens 0 sockets, and the hot path
measures 0.9 ns/op fixed and 2.1 ns/op alternating. The opt-in jitter clock read costs
+51 ns/msg ± 0.6 (vs +24 on x86). The `CLOCK_MONOTONIC` vDSO works on this kernel; the
difference is a slower clock, not a syscall fallback. Raw trials and the redacted production log
are in [`test/orin/RESULTS.md`](test/orin/RESULTS.md).

## Limitations

- Linux only. The probe is injected with `LD_PRELOAD` and finds the real functions with
  `dlsym(RTLD_NEXT)`, and CI runs it only on Ubuntu with glibc. macOS and Windows are not
  supported, and other C libraries such as musl are untested.
- On ROS 2 Humble there is no intra-process publish tracepoint, so intra rate is measured
  receive-side (per subscription), which is usually the signal you want. On Iron and newer the
  probe also hooks `rclcpp_intra_publish` and emits an additive `PUB` line with publish-side
  intra rates.
- Node liveness is traffic-derived. There is no node-teardown tracepoint on stock Humble, so a
  node appears in the `NODE` lines only while one of its own publishers or subscriptions has
  carried traffic within the last few windows; a node silent for several windows is treated as quiet and
  drops out. A live but idle node (a pure timer or service node with no topic traffic) therefore
  reads as quiet. Re-initialising a node name does not duplicate its entry.
- Requires tracing instrumentation compiled into the ROS build (the default on Humble and Isaac
  debs; checkable at runtime with `ros_trace_compile_status()`). The startup banner names the
  tracetools version it found and warns if it is not one CI runs (4.x, 8.x, 9.x): tracepoints
  are only promised stable within a distro.
- Python (rclpy) and other non-rclcpp nodes are counted on both sides, through the C layers:
  `rcl_publish` for publishes and the rmw's `rmw_take` tracepoint for receives (rclpy itself was
  never instrumented, [ros2_tracing#15](https://github.com/ros2/ros2_tracing/issues/15)). The
  receive side depends on the rmw emitting `rmw_take`: Cyclone DDS and Fast DDS do on every distro,
  Connext only from Jazzy. On Humble a loaned take emits no tracepoint, so it is not counted for
  a non-rclcpp subscriber.
- Serialized takes are counted by wrapping `rcl_take_serialized_message`, by name, under the same
  ABI rules as the loan wrappers below. It only matters where nothing else counts them: on
  Humble, rclcpp's `GenericSubscription` (`ros2 bag record`, `create_generic_subscription`)
  fires no `callback_start` and Fast DDS and Cyclone DDS fire no `rmw_take` inside a serialized
  take, so in 0.9.1 and earlier a recorder or an rclpy `raw=True` subscriber on Humble had no
  `RECV` line. On Jazzy, Kilted and Rolling both hooks already count them, and the wrapper stands down:
  it learns from the first serialized take whether `rmw_take` fired inside it, and it skips
  subscriptions rclcpp registered (counted at `callback_start`), so a delivery is counted once
  on every distro. Those receives carry no message age, which is measured at `rmw_take`.
- Loaned-message counts (`LOAN` lines, `pub_loaned_hz` / `recv_loaned_hz`) come from wrapping
  `rcl_publish_loaned_message` and `rcl_take_loaned_message`, not from a tracepoint. Those
  signatures are stable within a distro and identical from Humble to Rolling today, but rcl does
  not promise them across distros the way tracetools promises its tracepoints, so a future
  distro that changed them would need a probe update. The real function is resolved through
  `RTLD_NEXT`, or through the already-loaded librcl when a plugin loaded it `RTLD_LOCAL`; if
  neither works, the probe warns once on stderr and returns `RCL_RET_ERROR` for that call
  rather than crash. A loan is counted when rcl reports success; how each reader then gets the
  sample is the middleware's business (Fast DDS data sharing only covers readers on the same
  host, a remote reader still gets it over the network). On Humble, rclcpp refuses a loaned
  publish on an intra-process publisher, so loans and intra-process never mix. Before this, a
  loaned publisher on Humble had no `TOPIC` line at all: Humble's `rcl_publish_loaned_message`
  fires no tracepoint.
- There is no destroy tracepoint for publishers, subscriptions or nodes, so the probe also wraps
  `rcl_publisher_fini`, `rcl_subscription_fini` and `rcl_node_fini` by name. A destroyed
  endpoint is reported for its last window's traffic and then dropped, so a subscription removed
  in a lifecycle `on_cleanup` or an unloaded component never lingers as a stalled `inter=0.0`
  endpoint of a live node, and a node address reused by the next node never hands it the old
  node's endpoints. When a destroyed handle's address is reused for a new one, the probe re-homes
  that endpoint (new topic, node and `id`); counts the old endpoint took in the same window
  before its fini are reported under the new one. The per-topic `RECV` line keeps its
  KNOWN_ISSUES #12 meaning: a topic that delivered once in the process still reads 0.0 after its
  last subscription is gone.
- File output only; no live network export, by design.

## Compatibility

| Distro | Status | Notes |
|---|---|---|
| Humble (LTS, EOL 2027) | CI-tested | tracetools ships without the LTTng backend, the case where this probe is the only zero-rebuild option |
| Jazzy (LTS, EOL 2029) | CI-tested | full suite green on stock `ros:jazzy`; tracetools is LTTng-enabled and the probe forwards, so a live tracing session coexists |
| Lyrical (LTS, EOL 2031) | CI-tested | full suite green on stock `ros:lyrical`; tracetools moved LTTng into `libtracetools_provider.so` and the probe forwards the same way |
| Kilted | end of life | EOL November 2026; apt stays at 0.9.2, CI still runs the suite on stock `ros:kilted` |
| Rolling | non-blocking CI lane | observational, watches upstream churn |
| Iron | not targeted | EOL December 2024 |

On Iron and newer the probe additionally hooks the dedicated `rclcpp_intra_publish` tracepoint,
so publish-side intra rates appear on an additive `PUB` line. On Humble intra stays receive-side
because the tracepoint does not exist there.

### Middleware (RMW) matrix

The hooks bind above the rmw layer (rclcpp and rcl call the tracetools functions before any
middleware sees the message), so the probe should be RMW-agnostic by construction. "Should" is
not a support claim, so every row below is measured by `test/rmw/run_rmw_matrix.sh <distro>`
(one command, re-runnable): talker and listener as separate processes plus an intra-process node,
probe preloaded, and publish-side `TOPIC`, receive-side `RECV inter` and `RECV intra` each
asserted at the nominal 50 Hz ±30 % with the same parser the CI accuracy suite uses. Evidence
(probe logs, per-process stderr, daemon logs, exact deb versions) lands in `test/rmw/out/`.

All four configurations passed on `ros:humble`, `ros:jazzy` and `ros:kilted` on 2026-08-08. The
quoted rates are from the jazzy run; humble and kilted matched within ±0.1 Hz (full per-distro
logs under `test/rmw/out/`):

| RMW | Status | Evidence |
|---|---|---|
| `rmw_fastrtps_cpp` (the default on all three distros) | CI-tested | every integration lane runs it; kept as the matrix control leg. TOPIC 50.007 / RECV inter 50.002 / RECV intra 50.055 Hz |
| `rmw_cyclonedds_cpp` | validated | rmw 1.3.4 (humble) / 2.2.3 (jazzy) / 4.0.2 (kilted), cyclonedds 0.10.5. TOPIC 50.022 / RECV inter 50.020 / RECV intra 50.019 Hz |
| CycloneDDS + iceoryx SHM | validated¹ | iceoryx-posh 2.0.5 to 2.0.6: `iox-roudi` up, `<SharedMemory><Enable>true</>`, fixed-size UInt64 pair (String is not SHM-eligible). TOPIC 50.002 / RECV inter 50.002 Hz |
| `rmw_zenoh_cpp` (no DDS in the process at all) | validated | rmw-zenoh-cpp 0.1.9 (humble) / 0.2.9 (jazzy) / 0.6.6 (kilted, [Tier 1 there](https://github.com/ros2/rmw_zenoh/issues/265); the default RMW everywhere is still FastDDS), `rmw_zenohd` router up for discovery. TOPIC 50.000 / RECV inter 50.001 / RECV intra 50.055 Hz |

¹ What the SHM run proves: both processes attach to RouDi (`roudi.log`), CycloneDDS creates
iceoryx endpoints for the measured topic in both processes (`Writer's/Reader's topic name will
be DDS:Cyclone:rt/chatter_fixed` in the per-process `Tracing shm` logs), and the probe reads
50 Hz on both sides throughout. Per-sample SHM-versus-loopback attribution is internal to
Cyclone (stock images ship no scriptable iceoryx introspection), so that residual is stated
rather than papered over. The claim under test, that the probe's numbers are transport
independent, holds either way.

## Used with

- [autoware_carla_scenario](https://github.com/autowarefoundation/autoware_carla_scenario)
  (Autoware Foundation): with `autoware.launcher.topic_rates`, both Autoware launchers preload
  the probe into each stack they start, give each stack its own log directory, and write a
  summary after the stack stops of what each process published and received and which topics
  went quiet before the end
  ([#2646](https://github.com/autowarefoundation/autoware_carla_scenario/pull/2646), docs in
  [#2645](https://github.com/autowarefoundation/autoware_carla_scenario/pull/2645)).
- [ros2_data_collection](https://github.com/Minipada/ros2_data_collection): the `TopicStatistics`
  measurement turns the `MetricsMessage`s `pulse_bridge` publishes on `/statistics` into records
  ([#564](https://github.com/Minipada/ros2_data_collection/pull/564)), with an e2e CI job that runs
  a preloaded publisher.
- [ros2-kubernetes-lab](https://github.com/MSKazemi/ros2-kubernetes-lab): an opt-in telemetry
  pilot in the jazzy image, the probe preloaded and `pulse-export` beside it as a sidecar
  ([#115](https://github.com/MSKazemi/ros2-kubernetes-lab/pull/115)). Across pods the receive
  side needs a discovery mechanism such as a discovery server.
- [rosnav](https://github.com/darshmenon/rosnav): `fleet_health.py` reads per-robot rates from
  the probe's jsonl logs instead of subscribing to every robot's odom and scan, and falls back to
  its own subscriptions when ros2_pulse isn't installed
  ([f59f290](https://github.com/darshmenon/rosnav/commit/f59f29049b53588b6325ad2450d100f880196489)).
  Tested on a two-robot Gazebo, Nav2 and slam_toolbox stack (37 processes), with rates matching
  `ros2 topic hz`.

Using it somewhere? Open a PR adding a line here.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md). Issues and PRs welcome.

## License

Apache-2.0. See [LICENSE](LICENSE).
