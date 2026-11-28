// Copyright 2026 ros2_pulse contributors
//
// Test nodes for the ros2_pulse integration test. Modes:
//   talker     : publishes std_msgs/String on /chatter at 50 Hz (separate process)
//   domain_talker <id> : the talker, in the DDS domain set through rclcpp::InitOptions, which
//                overrides ROS_DOMAIN_ID                         -> the probe's domain_id
//   stall_pub <ms> <at_s> : same, but freezes the executor once mid-run for <ms> (ROADMAP R5)
//   listener   : subscribes /chatter (separate process)          -> inter-process receive
//   slow_listener <ms> : same, but the callback sleeps <ms>, so callbacks run under the publish
//                rate and the reader history overflows           -> recv_lag (issue #50)
//   talker_fixed / listener_fixed : same pair on /chatter_fixed with std_msgs/UInt64, a
//                FIXED-SIZE (self-contained) type, so CycloneDDS+iceoryx is allowed to carry
//                it over shared memory; String would silently fall back to loopback UDP and
//                the RMW-matrix SHM leg (test/rmw/) would prove nothing.
//   loan_talker / loan_listener : /chatter_loan, std_msgs/UInt64 at 50 Hz. The talker publishes
//                through borrow_loaned_message() + publish(std::move(loan)); the listener uses a
//                const-ref callback (the only loan-safe kind). Whether the rmw really loans
//                depends on the environment: Fast DDS with data sharing on (XML profile) does,
//                anything else falls back to rclcpp's local allocation and plain rcl_publish.
//                                                                -> loaned counting
//   generic_listener : subscribes /chatter through create_generic_subscription, the
//                serialized path rosbag2 records with             -> serialized-take receive
//   serialized_listener : a typed Subscription<std_msgs/String> whose callback takes the
//                SerializedMessage, so rclcpp takes it serialized but still fires
//                callback_start                                   -> serialized, not doubled
//   intra      : single process, intra-process comms ON, self pub+sub on /intra_topic at 50 Hz
//                                                                -> intra-process receive
//   churn      : one process publishes AND subscribes /churn at 50 Hz, destroys both endpoints
//                after ~3 s and keeps publishing /churn_keepalive -> endpoint retirement through
//                the rcl_publisher_fini / rcl_subscription_fini wrappers (PR #72)
//   exit_storm : detached threads hammer the ros_trace_* interposers while main() returns
//                                                                -> KNOWN_ISSUES #9 exit hazard
//   fork_pub   : fork() WITHOUT exec; the child publishes via the interposers and must flush
//                its own windows                                 -> KNOWN_ISSUES #10

#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int64.hpp"

// exit_storm / fork_pub drive the probe's interposed tracepoints directly (they resolve to
// libros2_pulse.so under LD_PRELOAD, or to tracetools' real no-op functions otherwise). No rcl
// machinery is involved: DDS state is not fork-safe and is irrelevant to the probe path, so the
// ONLY thing that can fail is the probe itself.
extern "C" void ros_trace_rcl_publish(const void* pub_handle, const void* message);
extern "C" void ros_trace_callback_start(const void* callback, bool is_intra_process);
extern "C" void ros_trace_rcl_node_init(const void* node_handle, const void* rmw_handle,
                                        const char* name, const char* ns);
extern "C" void ros_trace_rcl_publisher_init(const void* pub_handle, const void* node_handle,
                                             const void* rmw_pub, const char* topic, size_t depth);

using namespace std::chrono_literals;

static auto qos() -> rclcpp::QoS { return rclcpp::QoS(rclcpp::KeepLast(10)); }

class Talker : public rclcpp::Node {
public:
    explicit Talker(const rclcpp::NodeOptions& o) : Node("poc_talker", o) {
        m_pub = create_publisher<std_msgs::msg::String>("chatter", qos());
        m_timer = create_wall_timer(20ms, [this]() {
            std_msgs::msg::String m;
            m.data = "hello " + std::to_string(m_n++);
            m_pub->publish(m);
        });
    }

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_pub;
    rclcpp::TimerBase::SharedPtr m_timer;
    size_t m_n = 0;
};

// Like Talker, but freezes the executor once, mid-run, by sleeping INSIDE the timer callback.
// Under the default single-threaded spin this blocks everything, so publishing stops for exactly
// the requested duration, deterministic, unlike killing a process and racing the flush boundary.
// The point is a stall a windowed mean cannot see: 800 ms out of a 5 s window at 50 Hz still
// averages ~42 Hz, so a min_hz rule passes while the gap detector fires (ROADMAP R5).
class StallTalker : public rclcpp::Node {
public:
    StallTalker(const rclcpp::NodeOptions& o, int stall_ms, double stall_at_s)
        : Node("poc_talker", o), m_stall_ms(stall_ms),
          m_stall_at(std::chrono::steady_clock::now() +
                     std::chrono::milliseconds(static_cast<long>(stall_at_s * 1000.0))) {
        m_pub = create_publisher<std_msgs::msg::String>("chatter", qos());
        m_timer = create_wall_timer(20ms, [this]() {
            if (!m_stalled && std::chrono::steady_clock::now() >= m_stall_at) {
                m_stalled = true;
                std::this_thread::sleep_for(std::chrono::milliseconds(m_stall_ms));
            }
            std_msgs::msg::String m;
            m.data = "hello " + std::to_string(m_n++);
            m_pub->publish(m);
        });
    }

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_pub;
    rclcpp::TimerBase::SharedPtr m_timer;
    size_t m_n = 0;
    int m_stall_ms;
    std::chrono::steady_clock::time_point m_stall_at;
    bool m_stalled = false;
};

// Fixed-size pair for the RMW-matrix SHM leg (test/rmw/run_rmw_matrix.sh). std_msgs/UInt64 is
// self-contained, so CycloneDDS 0.10+iceoryx may move it through a RouDi shared-memory segment;
// a String publisher would be quietly ineligible and the leg would measure plain loopback UDP.
class FixedTalker : public rclcpp::Node {
public:
    explicit FixedTalker(const rclcpp::NodeOptions& o) : Node("poc_talker_fixed", o) {
        m_pub = create_publisher<std_msgs::msg::UInt64>("chatter_fixed", qos());
        m_timer = create_wall_timer(20ms, [this]() {
            std_msgs::msg::UInt64 m;
            m.data = m_n++;
            m_pub->publish(m);
        });
    }

private:
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr m_pub;
    rclcpp::TimerBase::SharedPtr m_timer;
    uint64_t m_n = 0;
};

class FixedListener : public rclcpp::Node {
public:
    explicit FixedListener(const rclcpp::NodeOptions& o) : Node("poc_listener_fixed", o) {
        m_sub = create_subscription<std_msgs::msg::UInt64>(
            "chatter_fixed", qos(), [this](std_msgs::msg::UInt64::SharedPtr) { ++m_got; });
    }

private:
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr m_sub;
    size_t m_got = 0;
};

class LoanTalker : public rclcpp::Node {
public:
    explicit LoanTalker(const rclcpp::NodeOptions& o) : Node("poc_loan_talker", o) {
        m_pub = create_publisher<std_msgs::msg::UInt64>("chatter_loan", qos());
        m_timer = create_wall_timer(20ms, [this]() {
            auto loan = m_pub->borrow_loaned_message();
            loan.get().data = m_n++;
            m_pub->publish(std::move(loan));
        });
    }

private:
    rclcpp::Publisher<std_msgs::msg::UInt64>::SharedPtr m_pub;
    rclcpp::TimerBase::SharedPtr m_timer;
    uint64_t m_n = 0;
};

class LoanListener : public rclcpp::Node {
public:
    explicit LoanListener(const rclcpp::NodeOptions& o) : Node("poc_loan_listener", o) {
        m_sub = create_subscription<std_msgs::msg::UInt64>(
            "chatter_loan", qos(), [this](const std_msgs::msg::UInt64&) { ++m_got; });
    }

private:
    rclcpp::Subscription<std_msgs::msg::UInt64>::SharedPtr m_sub;
    size_t m_got = 0;
};

class Listener : public rclcpp::Node {
public:
    explicit Listener(const rclcpp::NodeOptions& o) : Node("poc_listener", o) {
        m_sub = create_subscription<std_msgs::msg::String>(
            "chatter", qos(), [this](std_msgs::msg::String::SharedPtr) { ++m_got; });
    }

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_sub;
    size_t m_got = 0;
};

// rclcpp::GenericSubscription, as rosbag2's recorder and most monitoring tools use. On Humble
// it fires no rclcpp init tracepoint and no callback_start, so its receives reach the probe only
// through the rcl_take_serialized_message wrapper. The const-SharedPtr callback converts to
// Humble's std::function<void(std::shared_ptr<SerializedMessage>)> and is a plain const-SharedPtr
// callback on Jazzy+.
class GenericListener : public rclcpp::Node {
public:
    explicit GenericListener(const rclcpp::NodeOptions& o) : Node("poc_generic_listener", o) {
        m_sub = create_generic_subscription(
            "chatter", "std_msgs/msg/String", qos(),
            [this](std::shared_ptr<const rclcpp::SerializedMessage>) { ++m_got; });
    }

private:
    rclcpp::GenericSubscription::SharedPtr m_sub;
    size_t m_got = 0;
};

// A typed subscription taken serialized: rclcpp_subscription_init and callback_start fire on
// every distro, so the serialized-take wrapper must not add a second count.
class SerializedListener : public rclcpp::Node {
public:
    explicit SerializedListener(const rclcpp::NodeOptions& o)
        : Node("poc_serialized_listener", o) {
        m_sub = create_subscription<std_msgs::msg::String>(
            "chatter", qos(),
            [this](std::shared_ptr<const rclcpp::SerializedMessage>) { ++m_got; });
    }

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_sub;
    size_t m_got = 0;
};

// Like Listener, but the callback sleeps, so under the single-threaded spin callbacks run at
// most 1000/<ms> per second against the 50 Hz talker. With KeepLast(10) RELIABLE the reader
// history overflows and the DDS reader drops the oldest samples: the probe's recv rate reads
// well under the talker's pub rate, which is the gap pulse-top's recv_lag warn is derived from
// (issue #50). The probe counts callbacks, so it reports exactly this and nothing more.
class SlowListener : public rclcpp::Node {
public:
    SlowListener(const rclcpp::NodeOptions& o, int sleep_ms)
        : Node("poc_listener", o), m_sleep_ms(sleep_ms) {
        m_sub = create_subscription<std_msgs::msg::String>(
            "chatter", qos(), [this](std_msgs::msg::String::SharedPtr) {
                std::this_thread::sleep_for(std::chrono::milliseconds(m_sleep_ms));
                ++m_got;
            });
    }

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_sub;
    size_t m_got = 0;
    int m_sleep_ms;
};

class IntraNode : public rclcpp::Node {
public:
    explicit IntraNode(const rclcpp::NodeOptions& o) : Node("poc_intra", o) {
        m_pub = create_publisher<std_msgs::msg::String>("intra_topic", qos());
        m_sub = create_subscription<std_msgs::msg::String>(
            "intra_topic", qos(), [this](std_msgs::msg::String::SharedPtr) { ++m_got; });
        m_timer = create_wall_timer(20ms, [this]() {
            auto m = std::make_unique<std_msgs::msg::String>();
            m->data = "intra " + std::to_string(m_n++);
            m_pub->publish(std::move(m));  // unique_ptr publish = intra-process fast path
        });
    }

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_pub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_sub;
    rclcpp::TimerBase::SharedPtr m_timer;
    size_t m_n = 0, m_got = 0;
};

// Lifecycle-style teardown: the /churn publisher and subscription are reset mid-run while the
// node lives on. Without the fini wrappers the once-delivered subscription stayed in every
// window as a stalled `recv inter=0.0` endpoint of /poc_churn, and the publisher's open gap grew.
class ChurnNode : public rclcpp::Node {
public:
    explicit ChurnNode(const rclcpp::NodeOptions& o) : Node("poc_churn", o) {
        m_pub = create_publisher<std_msgs::msg::String>("churn", qos());
        m_sub = create_subscription<std_msgs::msg::String>(
            "churn", qos(), [this](std_msgs::msg::String::SharedPtr) { ++m_got; });
        m_keepalive = create_publisher<std_msgs::msg::String>("churn_keepalive", qos());
        m_timer = create_wall_timer(20ms, [this]() {
            std_msgs::msg::String m;
            m.data = "churn " + std::to_string(m_n);
            if (++m_n == 150) {  // ~3 s in
                m_pub.reset();
                m_sub.reset();
            }
            if (m_pub) m_pub->publish(m);
            m_keepalive->publish(m);
        });
    }

private:
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_pub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_sub;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_keepalive;
    rclcpp::TimerBase::SharedPtr m_timer;
    size_t m_n = 0, m_got = 0;
};

int main(int argc, char** argv) {
    std::string mode = argc > 1 ? argv[1] : "talker";

    if (mode == "fork_pub") {
        // fork()-without-exec hazard (KNOWN_ISSUES #10). Synthetic graph via direct interposer
        // calls: arm the probe, register a publisher, then fork. The CHILD publishes ~500
        // messages over ~2.5 s and exits normally, its counts must appear in the output file
        // (periodic and/or final window). The parent publishes nothing and waits.
        //
        // Deliberately NO rclcpp::init in this mode: forking after rclcpp::init wedges the
        // child inside rclcpp/DDS fork handlers even WITHOUT the probe preloaded (verified
        // with a no-preload control), and the probe path needs no rcl machinery anyway.
        const auto* node_h = reinterpret_cast<const void*>(0xF0);
        const auto* pub_h = reinterpret_cast<const void*>(0xF1);
        ros_trace_rcl_node_init(node_h, nullptr, "forker", "");
        ros_trace_rcl_publisher_init(pub_h, node_h, nullptr, "/forked", 10);

        const pid_t pid = fork();
        if (pid == 0) {
            for (int i = 0; i < 500; ++i) {
                ros_trace_rcl_publish(pub_h, nullptr);
                std::this_thread::sleep_for(5ms);
            }
            return 0;  // normal exit: atexit final flush must persist the child's counts
        }
        int status = 0;
        waitpid(pid, &status, 0);
        return WIFEXITED(status) ? WEXITSTATUS(status) : 3;
    }

    rclcpp::InitOptions init_options;
    if (mode == "domain_talker") {
        init_options.set_domain_id(argc > 2 ? std::strtoul(argv[2], nullptr, 10) : 0);
    }
    rclcpp::init(argc, argv, init_options);

    rclcpp::NodeOptions plain;
    rclcpp::NodeOptions ipc;
    ipc.use_intra_process_comms(true);

    rclcpp::Node::SharedPtr node;
    if (mode == "talker" || mode == "domain_talker") {
        node = std::make_shared<Talker>(plain);
    } else if (mode == "stall_pub") {
        const int stall_ms = argc > 2 ? std::atoi(argv[2]) : 800;
        const double stall_at_s = argc > 3 ? std::atof(argv[3]) : 7.0;
        node = std::make_shared<StallTalker>(plain, stall_ms, stall_at_s);
    } else if (mode == "listener") {
        node = std::make_shared<Listener>(plain);
    } else if (mode == "generic_listener") {
        node = std::make_shared<GenericListener>(plain);
    } else if (mode == "serialized_listener") {
        node = std::make_shared<SerializedListener>(plain);
    } else if (mode == "slow_listener") {
        const int sleep_ms = argc > 2 ? std::atoi(argv[2]) : 100;
        node = std::make_shared<SlowListener>(plain, sleep_ms);
    } else if (mode == "talker_fixed") {
        node = std::make_shared<FixedTalker>(plain);
    } else if (mode == "listener_fixed") {
        node = std::make_shared<FixedListener>(plain);
    } else if (mode == "loan_talker") {
        node = std::make_shared<LoanTalker>(plain);
    } else if (mode == "loan_listener") {
        node = std::make_shared<LoanListener>(plain);
    } else if (mode == "intra") {
        node = std::make_shared<IntraNode>(ipc);
    } else if (mode == "churn") {
        node = std::make_shared<ChurnNode>(plain);
    } else if (mode == "exit_storm") {
        // Straggler-tracepoint exit hazard (KNOWN_ISSUES #9): a node init arms the probe, then
        // detached threads hammer the interposers with unknown handles and are STILL RUNNING
        // when main() returns and static destruction begins. The threads never touch rcl, so a
        // non-zero exit (SIGSEGV/SIGABRT) can only come from the probe's teardown behaviour.
        node = std::make_shared<rclcpp::Node>("exit_storm", plain);
        for (int t = 0; t < 4; ++t) {
            std::thread([] {
                while (true) {
                    ros_trace_rcl_publish(reinterpret_cast<const void*>(0x5751), nullptr);
                    ros_trace_callback_start(reinterpret_cast<const void*>(0x5752), false);
                }
            }).detach();
        }
        std::this_thread::sleep_for(400ms);
        rclcpp::shutdown();
        return 0;
    } else {
        fprintf(stderr, "unknown mode %s\n", mode.c_str());
        return 2;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
