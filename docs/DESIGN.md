# ros2_pulse design

## Problem

Answer, in production and cheaply: *is each topic flowing at its expected rate, and which nodes are
alive?*, including **intra-process** traffic, which `use_intra_process_comms` routes through the
rclcpp `IntraProcessManager` ring buffer, bypassing the middleware (rmw) and the built-in topic
statistics ([rclcpp#2911](https://github.com/ros2/rclcpp/issues/2911)).

## Why hook the tracetools layer (not rmw)

rclcpp calls the tracetools `ros_trace_*` functions unconditionally on every publish and every
callback, they are exported symbols in `libtracetools.so`, and the LTTng enable-check is *inside*
them, so the call happens even with no tracing session. Hooking here (one layer above the DDS
vendor) buys two things the rmw layer cannot:

1. **Intra-process visibility**: `callback_start(callback, is_intra_process)` fires for every
   subscription callback regardless of transport.
2. **Middleware independence**: works identically on FastRTPS, CycloneDDS, etc.

A prior approach (`rmw_stats_shim`) relied on `RMW_IMPLEMENTATION_WRAPPER`, which does not exist in
stock ROS 2 Humble `rmw_implementation`, so it silently never ran. `ros2_pulse` needs no patched
rmw and no ROS rebuild.

**Related work.** [CARET](https://tier4.github.io/caret_doc/) (Tier IV) independently validates
this exact mechanism at Autoware scale, LD_PRELOAD function hooking over the tracetools layer,
but points it at deep offline latency/chain analysis (LTTng sessions, a source build, Jupyter
post-processing). ros2_pulse makes the opposite trade: zero dependencies and an always-on,
online Hz file. See `docs/ALTERNATIVES.md` for the full landscape.

## Mechanism

`libros2_pulse.so` is `LD_PRELOAD`ed. It exports the same symbols as `libtracetools.so`; the dynamic
linker binds rclcpp's calls to ours first. Each interposer records a stat, then forwards to the real
function obtained once via `dlsym(RTLD_NEXT, …)` (cached in a function-local `static`, resolving it
per call would cost a symbol-table lookup per message).

Hooked functions:
- Graph (rare): `rcl_node_init`, `rcl_publisher_init`, `rcl_subscription_init`,
  `rclcpp_subscription_init`, `rclcpp_subscription_callback_added`, build the handle→endpoint
  maps and attribute each endpoint to its node. `rcl_init` (once per context) reads the
  context's DDS domain with `rcl_context_get_domain_id()`, the domain rmw joined after every
  override, for the windows' `domain_id`; until one is seen, or if that call cannot be resolved,
  `ROS_DOMAIN_ID` is used instead.
- Publish (inter-process): `rcl_publish` → increment the publisher handle's own counter.
- Receive, rclcpp (all transports): `callback_start` → resolve callback→subscription endpoint,
  increment inter/intra by the `is_intra_process` flag.
- Receive, every other rcl client (rclpy, rclc, ...): `rmw_take(rmw_sub, msg, source_ts, taken)`
  → if `taken`, map rmw handle → rcl handle → topic (from `rcl_subscription_init`) and increment
  inter. A subscription that `rclcpp_subscription_init` named is skipped here, because
  `callback_start` already counts it.
- Loaned messages: `rcl_publish_loaned_message` and `rcl_take_loaned_message`, real rcl
  functions rather than tracepoints, see below.
- Serialized takes: `rcl_take_serialized_message`, also a real rcl function, counted only where
  neither `callback_start` nor `rmw_take` sees the delivery (Humble's `GenericSubscription`,
  a Humble rclpy `raw=True` subscription), see below.
- Teardown: `rcl_publisher_fini`, `rcl_subscription_fini`, `rcl_node_fini`, also real rcl
  functions (there is no destroy tracepoint), see "Teardown" under Core.

### Why rmw_take and not rcl_take

`rcl_take`'s tracepoint carries only the message pointer, and `rcl_take()` fires it before checking
whether anything was taken, so it can neither be attributed to a topic nor trusted as a receive.
Correlating it with `rmw_take` through a thread-local would work (rcl calls
`rmw_take_with_info()`, which fires `rmw_take`, then fires `rcl_take` on the same thread), but it
adds a second interposer per message and still gets every fact from `rmw_take`. So the probe counts
at `rmw_take` directly. The cost: the hook depends on the rmw emitting it. On Humble,
rmw_cyclonedds_cpp and rmw_fastrtps_cpp emit it for typed takes only (serialized and loaned takes
emit nothing, the serialized ones are counted by a wrapper, see "Serialized takes" below);
rmw_connextdds emits it only from Jazzy.

### Receive dedupe: one source per subscription

An rclcpp inter-process delivery fires both `rmw_take` and `callback_start(intra=false)`. The probe
keeps `callback_start` as the rclcpp source, because it also sees the loaned deliveries and the
typed serialized ones that emit no `rmw_take` on Humble, and the intra-process ones that never
touch rmw. (Humble's `GenericSubscription` is the exception: it fires neither, see "Serialized
takes" below.) It
also avoids a subtle overcount: with intra-process on and an external subscriber, rclcpp's
subscription takes the DDS copy of its own publish and drops it, so `rmw_take` fires for a message
whose callback ran via intra-process. Ownership is decided per subscription, not per topic, so an
rclcpp and an rclpy subscription on one topic in one process each count their own deliveries.
Takes on rmw handles that no `rcl_subscription_init` named (the rmw's internal discovery reader)
and takes with `taken=false` are ignored.

## Loaned messages: wrapping rcl, not a tracepoint

At the tracepoint level a loaned message is indistinguishable from a copied one
([rclcpp#3153](https://github.com/ros2/rclcpp/issues/3153) asks for exactly this introspection):

| distro | `rcl_publish_loaned_message` | `rcl_take_loaned_message` |
|---|---|---|
| Humble | no tracepoint at all | no tracepoint |
| Jazzy | fires the plain `rcl_publish` tracepoint | no tracepoint |
| Rolling | fires the plain `rcl_publish` tracepoint | fires the plain `rcl_take` tracepoint |

So the probe interposes the two rcl functions themselves, by name, through the same preload
mechanism. Both are reached through a PLT: the publish from `rclcpp::Publisher::publish(
LoanedMessage&&)`, a header template compiled into the user's binary, the take from
`rclcpp::Executor::execute_subscription` in `librclcpp.so`. `librcl.so` is not linked with
`-Bsymbolic`, so the preloaded definitions win.

**Why a successful call is a real loan.** rclcpp only reaches these functions when the rmw said
it can loan (line numbers from the `humble` branches, rclcpp 16.0.x):
- `LoanedMessage`'s constructor calls `rcl_borrow_loaned_message` only if `can_loan_messages()`,
  otherwise it allocates locally (`rclcpp/include/rclcpp/loaned_message.hpp:66`).
- `Publisher::publish(LoanedMessage&&)` throws on an intra-process publisher (`publisher.hpp:411`),
  calls `do_loaned_message_publish` and so `rcl_publish_loaned_message` (`publisher.hpp:490`)
  only if `can_loan_messages()` (`publisher.hpp:421`), and otherwise publishes the local message
  through `do_inter_process_publish`, that is plain `rcl_publish`.
- `GenericPublisher::publish_as_loaned_msg` reaches `rcl_publish_loaned_message`
  (`src/rclcpp/generic_publisher.cpp:71`) only after `rcl_borrow_loaned_message` succeeded, and
  it throws when the rmw cannot loan.
- The executor takes through `rcl_take_loaned_message` (`src/rclcpp/executor.cpp:615`) only in the
  `subscription->can_loan_messages()` branch (`executor.cpp:603`); every other subscription is
  taken by copy. Jazzy has the same branch.
- Below rclcpp, `rcl_publish_loaned_message` (`rcl/src/rcl/publisher.c:279`) returns
  `RCL_RET_ERROR` when the rmw fails, and Fast DDS answers `RMW_RET_UNSUPPORTED` for a publisher
  or subscription that cannot loan (`rmw_fastrtps_shared_cpp/src/rmw_publish.cpp:130`,
  `rmw_take.cpp:492`). Fast DDS sets `can_loan_messages` only for data sharing on a plain
  (bounded, self-contained) type on Humble (`rmw_fastrtps_cpp/src/publisher.cpp:313`). From
  Jazzy on the data-sharing condition is gone and any plain type can loan by default
  (`can_loan_messages = is_plain()`, jazzy `publisher.cpp:307`), so a Float64 publisher loans
  with no XML at all. `ROS_DISABLE_LOANED_MESSAGES=1` turns publisher loans off on every
  distro (jazzy `rcl/src/rcl/publisher.c:478`).
- `can_loan_messages()` is the rmw's own flag AND `ROS_DISABLE_LOANED_MESSAGES`: on Humble the
  publisher side is on unless that variable is `1` (`rcl/src/rcl/publisher.c:438`), the
  subscription side is off unless it is `0` (`rcl/src/rcl/subscription.c:734`).

**Counting rules.**
- A publish loan counts when `rcl_publish_loaned_message` returns `RCL_RET_OK`; a take loan when
  `rcl_take_loaned_message` returns `RCL_RET_OK` with a non-null message (`TAKE_FAILED` is a
  spurious wake-up, not a delivery).
- Handles map to topics through the existing `rcl_publisher_init` / `rcl_subscription_init` hooks:
  rclcpp passes the very same `rcl_publisher_t*` / `rcl_subscription_t*`.
- `TOPIC` / `pub_inter_hz` stays the TOTAL publish rate and the loaned rate is a subset. On Jazzy+
  the plain tracepoint inside the loaned call has already counted the publish, on Humble nothing
  has. The probe does not sniff the distro: it learns, from the first successful loaned publish
  in the process, whether the tracepoint fired inside it (a thread-local latch the tracepoint
  interposer marks), caches that per process (one librcl per process), and from then on adds the
  publish to the total only where no tracepoint did. No double count on any distro, and on Humble
  a loaned publisher finally has a `TOPIC` line (it had none before: the probe saw nothing).
- The receive total stays the `callback_start` count, which a loaned delivery also fires; the
  loaned take count is a subset of it.
- Output: an additive `LOAN <topic> pub|recv hz=` line and `pub_loaned_hz` / `recv_loaned_hz`
  jsonl keys, absent when zero, so loan-free logs stay byte-identical.

**Getting a real loan on Humble (how the e2e test does it).** Fast DDS 2.6 loans only with
data sharing, and rmw_fastrtps forces data sharing off unless it reads QoS from XML:

```
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/path/to/datasharing.xml   # FASTDDS_... on Fast DDS 3
export RMW_FASTRTPS_USE_QOS_FROM_XML=1
export ROS_DISABLE_LOANED_MESSAGES=0   # Humble: subscriptions do not loan otherwise
```

```xml
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <data_writer profile_name="default_datawriter" is_default_profile="true">
    <historyMemoryPolicy>PREALLOCATED_WITH_REALLOC</historyMemoryPolicy>
    <qos><data_sharing><kind>AUTOMATIC</kind></data_sharing></qos>
  </data_writer>
  <data_reader profile_name="default_datareader" is_default_profile="true">
    <historyMemoryPolicy>PREALLOCATED_WITH_REALLOC</historyMemoryPolicy>
    <qos><data_sharing><kind>AUTOMATIC</kind></data_sharing></qos>
  </data_reader>
</profiles>
```

The message type must be plain (`std_msgs/msg/Float64` or `UInt64` loans, `std_msgs/msg/String`
falls back), and the subscriber should use a const-reference callback (rclcpp warns that loans
are only safe with those). Independently of the probe, the borrowed pointer then lives in a
`/dev/shm/fast_datasharing_*` mapping instead of the heap.

**Hot-path cost.** Every ordinary publish now also runs `noteRclPublishTracepoint()`, a relaxed
load of a global that is nonzero only while a process is learning (its first loaned publish).
Measured on the real `.so` with paired, order-alternated n=10 trials (a stub librcl behind the
probe), across three such runs: at most +0.35 ns per ordinary publish on a ~6 to 7 ns
interposer path (two of the runs could not separate it from zero, e.g. -0.02 +- 0.06 ns at 1
thread and +0.01 +- 0.07 ns at 8), and +5.7 to +8.0 ns per loaned publish for the wrapper
(+6.6 ns at 1 thread, +7.9 ns at 8). Two designs were measured and dropped:
a thread-local check on every publish (+1.4 ns with the default TLS model of a shared object,
+0.45 ns with initial-exec) and a process-wide "loan in flight" counter (one shared RMW per
loaned publish, 340 ns per loaned publish with 8 publishing threads).

**ABI caveat.** `ros_trace_*` is a tracing contract; `rcl_publish_loaned_message(const
rcl_publisher_t*, void*, rmw_publisher_allocation_t*)` and `rcl_take_loaned_message(const
rcl_subscription_t*, void**, rmw_message_info_t*, rmw_subscription_allocation_t*)` are ordinary
API whose signatures are stable within a distro and identical Humble to Rolling today, but are
not promised across distros. The wrappers therefore use only opaque pointers and the `int32_t`
`rcl_ret_t`, forward every argument verbatim, dereference nothing except the take's
out-parameter after success, and are exported by exact name in `src/probe/exports.map` (a
wildcard would let any future `rcl_*` hook in unreviewed). The fini wrappers
(`rcl_publisher_fini(rcl_publisher_t*, rcl_node_t*)`, `rcl_subscription_fini(rcl_subscription_t*,
rcl_node_t*)`, `rcl_node_fini(rcl_node_t*)`, identical Humble to Rolling) follow the same rules,
dereference nothing at all, and tell the registry after the real call returns. The real function is found with
`dlsym(RTLD_NEXT, ...)`, which searches only the global scope. A plugin that links librcl and is
`dlopen()`ed `RTLD_LOCAL` by a host that does not still binds its call to the preloaded wrapper,
but its librcl is not in the global scope, so the wrapper falls back to
`dlopen("librcl.so", RTLD_NOLOAD)` and looks the symbol up in that already-loaded library
(pinned by `test_wrapper_forwards_when_librcl_is_rtld_local`). Without that fallback the probe
would turn a working loaned publish into an error. If neither lookup finds the function, the
wrapper warns once on stderr and returns `RCL_RET_ERROR` instead of crashing. A future distro
that changes either signature needs a probe release.

## Serialized takes: wrapping rcl_take_serialized_message

A subscription whose `is_serialized()` is true (rclcpp's `GenericSubscription`, a typed
`Subscription<T>` with a `SerializedMessage` callback) is taken through
`SubscriptionBase::take_serialized`, which calls `rcl_take_serialized_message` from
`librclcpp.so` through its PLT; rclpy calls it for a `raw=True` subscription. What fires, read
from the `humble`, `jazzy`, `kilted` and `rolling` branches of rclcpp, rmw_fastrtps and
rmw_cyclonedds:

| distro | `GenericSubscription` init tracepoints | its callback | `rmw_take` in a serialized take |
|---|---|---|---|
| Humble | none (ctor fires neither `rclcpp_subscription_init` nor `callback_added`) | called directly, no `callback_start` | not emitted (Fast DDS, Cyclone DDS) |
| Jazzy, Kilted, Rolling | both | `AnySubscriptionCallback::dispatch`, fires `callback_start` | emitted (Fast DDS, Cyclone DDS) |

A typed `Subscription<T>` with a serialized callback fires `rclcpp_subscription_init`,
`callback_added` and `callback_start` on every distro. So before the wrapper, on Humble a
`GenericSubscription` (every `ros2 bag record`, and every tool built on
`create_generic_subscription`) and an rclpy raw subscription were counted by nothing; on Jazzy+
everything was already counted once.

**Counting rule.** A successful (`RCL_RET_OK`) serialized take is added to the subscription's
`recv_inter` only when both hold:
- the subscription is not rclcpp-owned. Ownership is the per-subscription flag
  `rclcpp_subscription_init` already sets for the receive dedupe above; an owned subscription is
  counted at `callback_start`. Humble's `GenericSubscription` never fires that tracepoint, so it
  stays unowned, which is exactly the case nothing else counts.
- the rmw did not fire `rmw_take` inside the call. If it did (Jazzy+), `onTake` already counted
  an unowned subscription. Like the loaned publish, this is learned from the first successful
  serialized take in the process (a thread-local latch the `rmw_take` interposer marks while a
  learning call is open, gated by a global count of learning calls) and cached, since a process
  has one rmw. No distro or version sniffing: an rmw on any distro that emits `rmw_take` there
  is handled the same way, one that does not is counted by the wrapper.

Deciding by distro or tracetools version instead was rejected: the `rmw_take` behaviour belongs to
the rmw, not to tracetools (Fast DDS and Cyclone DDS added it to the serialized take in Jazzy,
other rmws need not follow the same schedule), and a Humble rmw backport of the tracepoint would
silently double count. Deciding by per-subscription state alone (count until a
`callback_start` or `rmw_take` is seen for that subscription) was rejected too: the first
delivery would always be counted twice, and it adds a check to the `callback_start` path.

**Cost.** Every `rmw_take` now also does one relaxed load of a global that is nonzero only while
the first serialized take(s) of a process run. Once learned, a serialized take on Jazzy+ is the
forwarded call plus one relaxed load; on Humble it is that plus the registry's thread-local
cached lookup (keyed by the rcl handle and the subscription epoch, so a later ownership mark or a
recycled handle is honoured) and one relaxed increment. No message age is sampled for these
receives (the age comes from `rmw_take`, which is exactly what does not fire); the inter-arrival
gap is tracked like any other receive.

**ABI.** `rcl_take_serialized_message(const rcl_subscription_t*, rcl_serialized_message_t*,
rmw_message_info_t*, rmw_subscription_allocation_t*)` is identical Humble to Rolling. Same rules
as the loaned wrappers: opaque pointers, every argument forwarded verbatim, nothing
dereferenced, the `RTLD_NEXT` then `RTLD_NOLOAD` lookup, warn once and return `RCL_RET_ERROR` if
the real function cannot be found, exported by exact name.

## agnocast: its own tracepoints

[agnocast](https://github.com/autowarefoundation/agnocast) is zero-copy IPC for rclcpp: a
publisher borrows a message in shared memory managed by agnocast's kernel module and hands its
address to the subscribers. None of it goes through rcl or the rmw, so no rcl, rmw or rclcpp
tracepoint fires for an agnocast message, and before this the probe saw none of that traffic.

libagnocast.so has tracepoints of its own, `ros_trace_agnocast_*`
(`agnocast_tracepoint_wrapper.c`), exported C functions with the same shape as tracetools' and
kept stable for CARET. The probe interposes six of them, matched by name through the existing
`ros_trace_*` export glob:

| hook | called from | probe |
|---|---|---|
| `agnocast_node_init(node, name, ns)` | agnocast::Node ctor | names the node (`onNodeInit`) |
| `agnocast_publisher_init(pub, node, topic, depth)` | Publisher ctor (header) | binds the publisher (`onAgnocastPublisherInit`), held pending until `agnocast_publish` has fired once in the process |
| `agnocast_subscription_init(sub, node, cb, cbg, sym, topic, depth, id)` | Subscription / TakeSubscription ctor (header) | binds the subscription, and `id` (pid << 32, callback_info_id) to it, held pending until `agnocast_create_callable` has fired once; a TakeSubscription passes 0 and binds at once |
| `agnocast_publish(pub, entry_id)` | `publish_core`, inside libagnocast | one publish |
| `agnocast_create_callable(callable, entry_id, id)` | callback receive loop, inside libagnocast | one delivery to the callback subscription named by `id` |
| `agnocast_take(sub, message, entry_id)` | `TakeSubscription::take` (header) | one receive when `message` is non-null and `entry_id` differs from the previous take's |

An rclcpp::Node passes its rcl node handle as `node`, which `rcl_node_init` already named; an
agnocast::Node passes its own base address, named by `agnocast_node_init`. `create_callable`'s
`callable` is a per-message stack address, so the subscription is found through `id`.
`take(allow_same_message=true)` returns the newest message again while nothing newer arrived,
which the entry id check keeps from counting twice.

**Reporting.** An agnocast message crossed a process boundary, through shared memory instead of
DDS, so it is counted into the inter totals (`TOPIC`, `RECV inter=`, `pub_inter_hz`,
`recv_inter_hz`, an endpoint's `inter`), which keeps every existing reader, rate spec and
pulse_bridge working on agnocast topics unchanged. The agnocast share is reported the way loans
are: an additive `AGNOCAST <topic> pub|recv hz=` text line, `pub_agnocast_hz` /
`recv_agnocast_hz` jsonl keys and `agnocast_hz` on an endpoint, all absent when zero, so a log
without agnocast stays byte-identical. agnocast's ROS 2 bridge republishes onto plain ROS 2
through a separate rclcpp publisher (or subscribes through a separate rclcpp subscription); that
is its own endpoint, counted by the rcl hooks, so a message is counted once per endpoint that
handled it, never twice on one. In agnocast's default standard bridge mode those endpoints live
in another process: heaphook's `__libc_start_main` forks an `agno_br_<pid>` bridge manager
before `main()`, and it creates an rclcpp node (`agnocast_bridge_node_<pid>`) right away (see
Limits).

**Interposability.** The init and take hooks are called from agnocast's header templates, i.e.
from the user's binary, which reaches them through its own PLT exactly like an rclcpp
tracepoint. `publish` and `create_callable` are called from inside libagnocast.so, so a
preloaded definition sees them only if the compiled library still calls its own exported
function through a PLT or GOT relocation. That depends on how the library was built, so the
`agnocast` workflow checks the build farm's `ros-<distro>-agnocastlib` deb on every run
(`test/agnocast/check_plt.sh`), and pins what it found for agnocast 2.3.4:

| deb | publish, create_callable | what the probe counts |
|---|---|---|
| `ros-humble-agnocastlib` 2.3.4-1jammy | called through the PLT (`R_X86_64_JUMP_SLOT`) | everything above |
| `ros-jazzy-agnocastlib` 2.3.4-1noble | no call to either anywhere in the library | inits and TakeSubscription takes; no publishes, no callback deliveries |

On the jazzy deb the tracepoint wrappers are empty functions (agnocast is built there without
LTTng) and every in-library call to the publish, create_callable, publisher_init and
subscription_init hooks is gone, most likely inlined away; the calls compiled into the user's
own binary (inits from the agnocast headers, `take`) are unaffected. A libagnocast that does
call them (check it with `test/agnocast/check_plt.sh path/to/libagnocast.so`) is counted fully.

**Unreachable hooks are not 0 Hz.** A publisher bound at init whose publish hook can never fire
would read as a live topic at 0 Hz: the default `side: recv` rule, any `min_hz` rule and a
`nodes:` rule on its node would warn every window about a topic that is running. Reachability
is a property of the library build, so the registry decides it once per hook, per process:
agnocast publishers and callback subscriptions stay pending (no topic, no endpoint, and their
node left out of `knownNodes()`, so a `nodes:` rule skips it) until `agnocast_publish` /
`agnocast_create_callable` fires for the first time. That first call binds everything pending
for its hook, and later inits bind at once, so with the hook proven a publisher that stops, or
never starts, reads 0 Hz like an rcl one. On Jazzy the agnocast publishers and callback
subscriptions therefore do not appear at all. A pending init at an address a later endpoint
reuses, or under a node that is finalized, is dropped, never flushed over the live one.

**Limits.**
- A libagnocast built with `TRACETOOLS_DISABLED` makes none of these calls; nothing to count.
- Jazzy's build farm deb: publishes and callback deliveries are not visible (see above).
- A process in which no agnocast publisher ever publishes (or no callback subscription is ever
  delivered to) never proves that hook, so its agnocast publishers (subscriptions) stay out of
  the output instead of reading 0 Hz. One publish anywhere in the process is enough.
- The standard-mode bridge manager (`agno_br_<pid>`) is forked without `exec`, so the preloaded
  probe is still mapped in it. It starts no probe state of its own until its rclcpp node's first
  tracepoint, then writes its own per-process log (`topic_freq.<bridge pid>.log`), holding the
  bridge's rclcpp endpoints: real traffic of a separate process, not a copy of the parent's
  (the fork happens before `main()`, before the parent's probe has anything to inherit). The
  `poll_for_unlink` daemon starts no ROS and writes nothing.
- `create_callable` is kept by agnocast for CARET ("retained ... to ensure that CARET can be
  used"); if it is ever removed, callback deliveries need another hook (`callable_start` carries
  only the stack address).
- agnocast has no destroy tracepoint and does not go through `rcl_*_fini`, so a destroyed
  agnocast publisher or subscription is not retired; its address being reused by a new endpoint
  re-homes it as usual.
- Tests: no runner can move a real agnocast message without the kernel module, so
  `test_agnocast.cpp` drives the registry and `test_agnocast_hooks.py` replays agnocast's calls
  into the built probe. The `agnocast` workflow also records whether a hosted runner can load
  the module (it can: agnocast's DKMS package from its PPA loads on the ubuntu-22.04 and
  ubuntu-24.04 runners), which leaves room for a real end-to-end test.

## Core (`core/`, no ROS dependency)

- `TopicRegistry`: owns one `sEndpointCounter{atomic inter, intra, loaned, gap}` per publisher
  handle and per rcl subscription handle, plus one `sTopicCounter` per topic that lists its
  endpoints and holds the merged-stream gap accumulators. Pointer-keyed maps for
  publisher_handle→endpoint and the callback→…→subscription endpoint chain. Publish and receive
  endpoints are separate objects, so a same-process pub+sub of one topic never collide.
- **Per endpoint, summed at flush.** Counting per topic made every endpoint of a topic in one
  process share one counter: two subscriptions of one topic interleaved one inter-arrival
  stream, two subscriptions of one node doubled a rate, and every node's `/rosout` publisher
  shared one counter, so one node's log line kept every node in a container alive (PR #68 and
  #70 reviews). The hot path still does one relaxed add, on the handle's own counter; the
  per-topic `sTopicStat` is the sum of the endpoints' drained counts, built in `snapshotWindow()`
  under the write lock that already serializes the drain. The per-endpoint `sEndpointStat` list
  comes out of the same drain, so the two views of a window always agree.
- **Node attribution.** Each endpoint remembers the node handle its init carried and is listed
  under that node. rcl creates a node's `/rosout` publisher inside `rcl_node_init`, before that
  function's tracepoint fires, so the endpoint init routinely arrives first; `onNodeInit` claims
  the live, still-unowned endpoints indexed under its handle. It never takes an endpoint another
  node owns: on a recycled node address the destroyed node's endpoints left the index at their
  fini and the handle stopped naming that node at its `rcl_node_fini`, so only the new node's
  pre-init `/rosout` is unowned.
- **Teardown.** ros2_tracing has init tracepoints but no fini ones, so the probe wraps
  `rcl_publisher_fini`, `rcl_subscription_fini` and `rcl_node_fini` (same pattern and ABI rules
  as the loaned wrappers below; graph-rate, never on the per-message path). A fini marks the
  endpoint retired; `snapshotWindow()` drains it once more, reports it only if that last window
  carried traffic (never as a proven-idle 0.0 or by its open gap), then drops it from its topic
  and node. `rcl_node_fini` retires everything still bound to the node handle, because rcl
  finalizes the `/rosout` publisher inside it, a call within librcl that need not go through the
  PLT (Ubuntu builds link with `-Bsymbolic-functions`). The topic-level `recv_endpoint_seen`
  stays sticky (KNOWN_ISSUES #12).
- **Recycled handles.** A publisher or subscription address that comes back in a new init
  re-homes its existing endpoint object in place (new topic, node, id; gap state reset; retired
  flag cleared) instead of allocating a second one, so thread-local cache slots and resolved
  callbacks that still point at it follow the new identity. Memory is bounded by distinct
  addresses, not churn. The endpoint's `topic` pointer is atomic for this reason; topic records
  are never freed, so a hot-path reader racing a re-home updates at worst the old topic's merged
  gap once. The thread-local cache tag carries the kind of key (publisher handle, rcl
  subscription handle, callback, rmw handle), so one address reused across kinds is never served
  the other kind's endpoint, and an address that comes back as the other kind retires the dead
  endpoint still mapped there. `callback_added` drops the callback's resolved verdict and bumps
  the subscription epoch that callback and take tags carry, so a re-created subscription at the
  same callback address re-resolves (and is re-proven) on its first delivery.
- **Hot path**: a thread-local `{registry-id, key, counter*}` cache serves the common repeated-
  endpoint case with a single relaxed atomic increment; a miss takes a `shared_lock` (concurrent),
  and only the first sighting of a callback takes the `unique_lock` to resolve + cache. No global
  mutex, no per-message string hashing. The take path shares the cache; its entries are tagged
  with the registry id plus a subscription-graph epoch, bumped by every subscription init, so a
  recycled rmw handle or a late rclcpp ownership mark is never served a stale verdict.
- `Timer`: background thread; every window: snapshot + reset counters, compute Hz, append to file.

## Key nuances (learned the hard way)

- **Lazy callback resolution.** For an intra-process subscription, rclcpp creates a separate intra
  waitable whose `callback_added` fires *before* its `sub_handle→topic` chain is populated. Resolve
  at `callback_start` (everything is populated by delivery time), not eagerly.
- **Thread-local cache is scoped by a per-registry id, not `this`.** Otherwise a recycled
  stack/heap address (e.g. across unit tests) can serve a destroyed instance's counter → UAF.
- **Humble has no intra-*publish* tracepoint** (`rclcpp_intra_publish` landed later), so intra rate
  is measured receive-side.
- **Humble has no tracepoint in `rcl_publish_loaned_message` either**, so before the loaned wrappers
  a loaned publisher was invisible on Humble (no `TOPIC` line at all).
- **Benchmarking:** single short samples carry ~±10% variance; overhead must be measured with
  interleaved trials + averaging (see `bench/`). The clean per-op signal is the microbench.

## Layout

```
include/ros2_pulse/core/   pure C++: registry, timer, types
src/core/                  core impl
src/probe/interposers.cpp  LD_PRELOAD entry points + dlsym(RTLD_NEXT)
test/unit/                 GTest on the core (no ROS)
test/integration/          launch/pytest end-to-end under the real .so
bench/                     bake-off harness + RESULTS + microbench
test/orin/                 on-hardware field-test kit
```
