// The small part of rclcpp the four navigation nodes use: parameters, topics, timers and time.
// Everything runs in one thread, in order, when the simulation says so.
#pragma once

#include "../prelude.hpp"

enum rcl_clock_type_t { RCL_ROS_TIME };

namespace builtin_interfaces::msg
{
struct Time {
  std::int32_t sec{0};
  std::uint32_t nanosec{0};
};
}  // namespace builtin_interfaces::msg

namespace std_msgs::msg
{
struct Header {
  builtin_interfaces::msg::Time stamp;
  std::string frame_id;
};
}  // namespace std_msgs::msg

#define RCLCPP_INFO(...) ((void)0)
#define RCLCPP_ERROR(...) ((void)0)
#define RCLCPP_WARN_THROTTLE(...) ((void)0)

namespace rclcpp
{

class Duration {
public:
  explicit Duration(std::int64_t nanoseconds) : nanoseconds_(nanoseconds) {}
  double seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }

private:
  std::int64_t nanoseconds_;
};

class Time {
public:
  Time(std::int32_t seconds = 0, std::uint32_t nanoseconds = 0, rcl_clock_type_t = RCL_ROS_TIME)
  : nanoseconds_(seconds * 1000000000LL + nanoseconds) {}
  Time(const builtin_interfaces::msg::Time & stamp) : Time(stamp.sec, stamp.nanosec) {}
  std::int64_t nanoseconds() const { return nanoseconds_; }
  Duration operator-(const Time & other) const { return Duration(nanoseconds_ - other.nanoseconds_); }
  bool operator!=(const Time & other) const { return nanoseconds_ != other.nanoseconds_; }

private:
  std::int64_t nanoseconds_;
};

class Logger {};

class Clock {
public:
  Time now() const
  {
    return Time(static_cast<std::int32_t>(shim::now_ns / 1000000000LL),
      static_cast<std::uint32_t>(shim::now_ns % 1000000000LL));
  }
};

struct QoS {
  QoS(int) {}
  QoS & reliable() { return *this; }
  QoS & transient_local() { keep_last = true; return *this; }
  bool keep_last{false};
};
struct SensorDataQoS : QoS {
  SensorDataQoS() : QoS(5) {}
};

class TimerBase {
public:
  using SharedPtr = std::shared_ptr<TimerBase>;
  TimerBase(std::int64_t period, std::function<void()> callback)
  : period_(period), next_(shim::now_ns + period), callback_(std::move(callback)) {}
  void fire_if_due()
  {
    if (shim::now_ns < next_) return;
    next_ += period_;
    callback_();
  }

private:
  std::int64_t period_;
  std::int64_t next_;
  std::function<void()> callback_;
};

namespace graph
{
template<typename Message>
struct Topic {
  std::vector<std::function<void(std::shared_ptr<Message>)>> subscribers;
  std::shared_ptr<Message> last;
};
template<typename Message>
std::map<std::string, Topic<Message>> & topics()
{
  static std::map<std::string, Topic<Message>> all;
  return all;
}
inline std::vector<TimerBase::SharedPtr> & timers()
{
  static std::vector<TimerBase::SharedPtr> all;
  return all;
}
/// Defined by the simulation from the packages' params.yaml files.
bool parameter(const std::string & node, const std::string & name, double & value);
}  // namespace graph

template<typename Message>
class Publisher {
public:
  using SharedPtr = std::shared_ptr<Publisher>;
  Publisher(std::string topic, bool keep_last) : topic_(std::move(topic)), keep_last_(keep_last) {}
  void publish(const Message & message)
  {
    auto shared = std::make_shared<Message>(message);
    auto & topic = graph::topics<Message>()[topic_];
    if (keep_last_) topic.last = shared;
    for (const auto & deliver : topic.subscribers) deliver(shared);
  }

private:
  std::string topic_;
  bool keep_last_;
};

template<typename Message>
class Subscription {
public:
  using SharedPtr = std::shared_ptr<Subscription>;
};

class Node {
public:
  explicit Node(std::string name) : name_(std::move(name)) {}
  virtual ~Node() = default;

  Logger get_logger() const { return {}; }
  std::shared_ptr<Clock> get_clock() const { return clock_; }

  template<typename Value>
  Value declare_parameter(const std::string & name, Value fallback)
  {
    double value = 0.0;
    return graph::parameter(name_, name, value) ? static_cast<Value>(value) : fallback;
  }
  template<typename Message>
  typename Publisher<Message>::SharedPtr create_publisher(const std::string & topic, const QoS & qos)
  {
    return std::make_shared<Publisher<Message>>(topic, qos.keep_last);
  }
  template<typename Message, typename Callback>
  typename Subscription<Message>::SharedPtr create_subscription(const std::string & name,
    const QoS &, Callback callback)
  {
    auto & topic = graph::topics<Message>()[name];
    topic.subscribers.emplace_back(callback);
    if (topic.last) topic.subscribers.back()(topic.last);
    return std::make_shared<Subscription<Message>>();
  }
  template<typename Period>
  TimerBase::SharedPtr create_wall_timer(Period period, std::function<void()> callback)
  {
    const auto nanoseconds = std::chrono::duration_cast<std::chrono::nanoseconds>(period).count();
    graph::timers().push_back(std::make_shared<TimerBase>(nanoseconds, std::move(callback)));
    return graph::timers().back();
  }

private:
  std::string name_;
  std::shared_ptr<Clock> clock_{std::make_shared<Clock>()};
};

inline void init(int, char **) {}
inline void shutdown() {}
/// Keeps the node alive and returns. The simulation drives its timers and topics.
inline void spin(std::shared_ptr<Node> node)
{
  static std::vector<std::shared_ptr<Node>> running;
  running.push_back(std::move(node));
}

}  // namespace rclcpp
