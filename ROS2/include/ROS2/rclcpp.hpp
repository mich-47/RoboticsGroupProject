#pragma once
#include <algorithm>
#include <any>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <unordered_map>
#include <ROS2/msg.hpp>

namespace rclcpp {

    class Node;

    namespace detail {

        struct SubEntry {
            const Node* owner;
            std::function<void(const std::any&)> deliver;
        };

        struct Pending {
            std::string topic;
            std::any msg;
        };

        struct Context {
            double time = 0.0;           // seconds? seems to be some lag check clock
            bool ok = true;
            std::vector<Node*> nodes;
            std::vector<Pending> queue;
            std::unordered_map<std::string, std::vector<SubEntry>> subs;
        };

        inline Context& ctx() {
            static Context c;
            return c;
        }

        inline void set_sim_time(double t) { ctx().time = t; }

    }  

    class Time {
    public:
        explicit Time(double seconds = 0.0) : ns_((int64_t)(seconds * 1e9)) {}
        double seconds() const { return ns_ / 1e9; }
        int64_t nanoseconds() const { return ns_; }
        builtin_interfaces::msg::Time to_msg() const {
            builtin_interfaces::msg::Time t;
            t.sec = (int32_t)(ns_ / 1000000000LL);
            t.nanosec = (uint32_t)(ns_ % 1000000000LL);
            return t;
        }
    private:
        int64_t ns_;
    };

    class Logger {
    public:
        explicit Logger(std::string name) : name_(std::move(name)) {}
        void log(const char* level, const char* fmt, ...) const {
            char buf[1024];
            va_list args;
            va_start(args, fmt);
            std::vsnprintf(buf, sizeof(buf), fmt, args);
            va_end(args);
            std::printf("[%s] [%.2f] [%s]: %s\n", level, detail::ctx().time, name_.c_str(), buf);
            std::fflush(stdout);
        }
    private:
        std::string name_;
    };

#define RCLCPP_INFO(logger, ...)  (logger).log("INFO", __VA_ARGS__)
#define RCLCPP_WARN(logger, ...)  (logger).log("WARN", __VA_ARGS__)
#define RCLCPP_ERROR(logger, ...) (logger).log("ERROR", __VA_ARGS__)

   
    template <typename Msg>
    class Publisher {
    public:
        using SharedPtr = std::shared_ptr<Publisher<Msg>>;
        explicit Publisher(std::string topic) : topic_(std::move(topic)) {}
        void publish(const Msg& message) const {
            detail::ctx().queue.push_back({ topic_, std::any(message) });
        }
        const std::string& get_topic_name() const { return topic_; }
    private:
        std::string topic_;
    };

    template <typename Msg>
    class Subscription {
    public:
        using SharedPtr = std::shared_ptr<Subscription<Msg>>;
        explicit Subscription(std::string topic) : topic_(std::move(topic)) {}
        const std::string& get_topic_name() const { return topic_; }
    private:
        std::string topic_;
    };

    class TimerBase {
    public:
        using SharedPtr = std::shared_ptr<TimerBase>;
        TimerBase(double period, std::function<void()> callback)
            : period_(period), callback_(std::move(callback)),
            next_(detail::ctx().time + period) {
        }
        void cancel() { active_ = false; }
        void reset() { active_ = true; next_ = detail::ctx().time + period_; }
        void check(double now) {
            if (!active_ || now < next_) return;
            next_ += period_;
            if (next_ <= now) next_ = now + period_;   // never fire in a burst
            callback_();
        }
    private:
        double period_;
        std::function<void()> callback_;
        double next_;
        bool active_ = true;
    };

   
    class Node {
    public:
        using SharedPtr = std::shared_ptr<Node>;

        explicit Node(std::string name) : name_(std::move(name)) {
            detail::ctx().nodes.push_back(this);
        }
        Node(const Node&) = delete;
        Node& operator=(const Node&) = delete;

        virtual ~Node() {
            auto& c = detail::ctx();
            c.nodes.erase(std::remove(c.nodes.begin(), c.nodes.end(), this), c.nodes.end());
            for (auto& kv : c.subs) {
                auto& v = kv.second;
                v.erase(std::remove_if(v.begin(), v.end(),
                    [this](const detail::SubEntry& e) { return e.owner == this; }),
                    v.end());
            }
        }

        const std::string& get_name() const { return name_; }
        Logger get_logger() const { return Logger(name_); }
        Time now() const { return Time(detail::ctx().time); }

        template <typename Msg>
        typename Publisher<Msg>::SharedPtr
            create_publisher(const std::string& topic, size_t /*qos_depth*/ = 10) {
            return std::make_shared<Publisher<Msg>>(topic);
        }

        
        template <typename Msg, typename Callback>
        typename Subscription<Msg>::SharedPtr
            create_subscription(const std::string& topic, size_t /*qos_depth*/, Callback callback) {
            detail::SubEntry entry;
            entry.owner = this;
            entry.deliver = [callback, topic](const std::any& m) mutable {
                const Msg* received = std::any_cast<Msg>(&m);
                if (!received) {
                    std::printf("[WARN] topic %s received a message of the wrong type\n", topic.c_str());
                    return;
                }
                callback(std::make_shared<Msg>(*received));   
                };
            detail::ctx().subs[topic].push_back(entry);
            return std::make_shared<Subscription<Msg>>(topic);
        }

        
        template <typename Rep, typename Period>
        TimerBase::SharedPtr
            create_wall_timer(std::chrono::duration<Rep, Period> period, std::function<void()> callback) {
            double seconds = std::chrono::duration<double>(period).count();
            auto timer = std::make_shared<TimerBase>(seconds, std::move(callback));
            timers_.push_back(timer);
            return timer;
        }

        void check_timers(double now) {   
            auto copy = timers_;
            for (auto& t : copy) t->check(now);
        }

    private:
        std::string name_;
        std::vector<TimerBase::SharedPtr> timers_;
    };

    
    inline void init(int = 0, char** = nullptr) { detail::ctx().ok = true; }
    inline bool ok() { return detail::ctx().ok; }
    inline void shutdown() { detail::ctx().ok = false; }

    
    inline void spin_some() {
        auto& c = detail::ctx();

        std::vector<detail::Pending> pending;
        pending.swap(c.queue);
        for (auto& p : pending) {
            auto it = c.subs.find(p.topic);
            if (it == c.subs.end()) continue;
            auto entries = it->second;
            for (auto& e : entries) e.deliver(p.msg);
        }

        auto nodes = c.nodes;
        for (Node* n : nodes) n->check_timers(c.time);
    }

}  