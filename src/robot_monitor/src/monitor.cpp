#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "robot_monitor/checks.hpp"

using robot_monitor::CheckResult;

// ---------------------------------------------------------------
// 统计层：某一时刻的统计快照
// ---------------------------------------------------------------
struct Snapshot
{
  double rate{0.0};         // 窗口内平均频率
  double age{-1.0};         // 距最近一条消息的时间；-1 表示从未收到
  double max_gap{0.0};      // 窗口内相邻两条消息的最长间隔
  bool nonfinite{false};    // 窗口内是否出现过 NaN/inf
  double min_ratio{-1.0};   // 窗口内最低的有效点比例；-1 表示不适用
  double delay{std::numeric_limits<double>::quiet_NaN()};  // now - header.stamp；NaN 表示没有
  double frozen_sec{0.0};   // 数据连续没变化的时长
};

class RateTracker
{
public:
  explicit RateTracker(double window_sec) : window_sec_(window_sec) {}
  //tick() 是 RateTracker 的“入口”——每收到一条消息就被调用一次，
  //把 CheckResult 拆包、记录进滑动窗口，并更新“最新值”状态。它是统计层的“收数据”动作。
  void tick(const rclcpp::Time & now, const CheckResult & r)   //
  {
    std::lock_guard<std::mutex> lock(mutex_);

    // 冻结计时：数据指纹变了、第一次收到、或刚经历过断流，都重新计时
    const bool outage = has_msg_ && (now - last_).seconds() > window_sec_;
    if (!has_msg_ || outage || r.fingerprint != last_fp_) {
      fp_since_ = now;
    }
    last_fp_ = r.fingerprint;

    entries_.push_back(Entry{now, r.nonfinite, r.valid_ratio});
    last_ = now;
    has_msg_ = true;
    last_delay_ = r.has_stamp ?
      (now - r.stamp).seconds() : std::numeric_limits<double>::quiet_NaN();
    trim(now);
  }

  Snapshot snapshot(const rclcpp::Time & now)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    trim(now);

    Snapshot s;
    s.age = has_msg_ ? (now - last_).seconds() : -1.0;
    s.delay = last_delay_;
    s.frozen_sec = has_msg_ ? (now - fp_since_).seconds() : 0.0;

    const size_t n = entries_.size();
    if (n >= 2) {
      const double span = (entries_.back().t - entries_.front().t).seconds();
      if (span > 0.0) {
        s.rate = static_cast<double>(n - 1) / span;
      }
    }
    for (size_t i = 0; i < n; ++i) {
      if (i > 0) {
        s.max_gap = std::max(s.max_gap, (entries_[i].t - entries_[i - 1].t).seconds());
      }
      s.nonfinite = s.nonfinite || entries_[i].nonfinite;
      if (entries_[i].ratio >= 0.0) {
        s.min_ratio = (s.min_ratio < 0.0) ? entries_[i].ratio :
          std::min(s.min_ratio, entries_[i].ratio);
      }
    }
    return s;
  }

private:
  struct Entry
  {
    rclcpp::Time t;
    bool nonfinite;
    double ratio;
  };

  void trim(const rclcpp::Time & now)     //裁剪窗口
  {
    while (!entries_.empty() && (now - entries_.front().t).seconds() > window_sec_) {
      entries_.pop_front();
    }
  }

  double window_sec_;
  std::deque<Entry> entries_;                    //历史：窗口内每条消息
  rclcpp::Time last_{0, 0, RCL_ROS_TIME};        
  rclcpp::Time fp_since_{0, 0, RCL_ROS_TIME};    //当前这份数据是从什么时候开始没变的
  uint64_t last_fp_{0};
  double last_delay_{std::numeric_limits<double>::quiet_NaN()};
  bool has_msg_{false};
  std::mutex mutex_;
};

// ---------------------------------------------------------------
// 状态
// 优先级（严重 -> 轻）：NO_DATA > STALE > INVALID > FROZEN > DELAYED > GAP > SLOW > OK
// ---------------------------------------------------------------
enum class Status { NO_DATA, STALE, INVALID, FROZEN, DELAYED, GAP, SLOW, OK };

static const char * to_str(Status s)
{
  switch (s) {
    case Status::NO_DATA: return "NO_DATA";
    case Status::STALE: return "STALE";
    case Status::INVALID: return "INVALID";
    case Status::FROZEN: return "FROZEN";
    case Status::DELAYED: return "DELAYED";
    case Status::GAP: return "GAP";
    case Status::SLOW: return "SLOW";
    case Status::OK: return "OK";
  }
  return "?";
}

// 一个被监控话题的"档案卡"
struct Channel
{
  Channel(const std::string & n, double window) : name(n), tracker(window) {}

  std::string name;
  std::string topic;
  std::string type;
  double expected_hz{0.0};          // 0 = 不检查频率
  double timeout_sec{1.0};          // 超过这么久没消息 = STALE
  double max_delay_sec{0.0};        // 0 = 不检查延迟
  double max_gap_sec{0.0};          // 0 = 不检查最大间隔
  double min_valid_ratio{0.0};      // 0 = 不检查（仅 scan 有意义）
  double freeze_timeout_sec{0.0};   // 0 = 不检查冻结

  RateTracker tracker;

  Status status{Status::NO_DATA};   // 已经对外报告的状态（防抖之后）
  Status pending{Status::NO_DATA};  // 正在"观察"的新状态
  int pending_count{0};             // 新状态已经连续出现了几次

  Snapshot last_snap;               // [2b] report() 每秒更新，诊断任务只读这份

  rclcpp::SubscriptionBase::SharedPtr sub;
};

class RobotMonitor : public rclcpp::Node
{
public:
  RobotMonitor() : Node("robot_monitor"), updater_(this)   // [2b] 初始化 updater_
  {
    updater_.setHardwareID("fishbot");                     // [2b]

    const double window = declare_parameter("window_sec", 2.0);                   // [2b] 统计窗口长度
    const double report_period = declare_parameter("report_period_sec", 1.0);     // [2b] 每秒输出一次诊断
    const double summary_period = declare_parameter("summary_period_sec", 5.0);   // [2b] 每 5 秒输出一次汇总
    slow_ratio_ = declare_parameter("slow_ratio", 0.7);       //频率低于“期望值的 70%”算 SLOW
    bad_count_ = declare_parameter("debounce_bad_count", 3);  //坏状态要连续出现 3 次切换
    good_count_ = declare_parameter("debounce_good_count", 2);//好状态要连续出现 2 次切换
    summary_every_ = std::max(1, static_cast<int>(summary_period / report_period + 0.5));   //

    const auto names = declare_parameter("topics", std::vector<std::string>{});  // [2b] 要监控的话题列表
    const auto qos = rclcpp::SensorDataQoS();    // [2b] 传感器数据 QoS 配置

    for (const auto & name : names) {
      auto ch = std::make_unique<Channel>(name, window);
      ch->topic = declare_parameter(name + ".topic", std::string(""));   
      ch->type = declare_parameter(name + ".type", std::string(""));
      ch->expected_hz = declare_parameter(name + ".expected_hz", 0.0);
      //从 ROS 参数服务器读一个叫 "<通道名>.timeout_sec" 的参数（读不到就用默认 1.0），把结果存进这个 Channel 的 timeout_sec 成员。
      ch->timeout_sec = declare_parameter(name + ".timeout_sec", 1.0);  
      ch->max_delay_sec = declare_parameter(name + ".max_delay_sec", 0.0);
      ch->max_gap_sec = declare_parameter(name + ".max_gap_sec", 0.0);
      ch->min_valid_ratio = declare_parameter(name + ".min_valid_ratio", 0.0);
      ch->freeze_timeout_sec = declare_parameter(name + ".freeze_timeout_sec", 0.0);

      if (ch->topic.empty() || ch->type.empty()) {
        RCLCPP_ERROR(get_logger(), "[%s] topic/type 未配置, 已跳过", name.c_str());
        continue;
      }

      Channel * raw = ch.get();
      if (ch->type == "sensor_msgs/msg/LaserScan") {
        ch->sub = make_sub<sensor_msgs::msg::LaserScan>(raw, qos);
      } else if (ch->type == "nav_msgs/msg/Odometry") {
        ch->sub = make_sub<nav_msgs::msg::Odometry>(raw, qos);
      } else if (ch->type == "sensor_msgs/msg/Imu") {
        ch->sub = make_sub<sensor_msgs::msg::Imu>(raw, qos);
      } else {
        RCLCPP_ERROR(get_logger(), "[%s] 不支持的消息类型 '%s', 已跳过",
          name.c_str(), ch->type.c_str());
        continue;
      }

      // [2b] 每个话题注册一个诊断任务
      updater_.add(raw->name,
        [this, raw](diagnostic_updater::DiagnosticStatusWrapper & stat) {
          fill_diag(*raw, stat);
        });

      RCLCPP_INFO(get_logger(),
        "monitoring %-14s %s (%s) hz=%.1f timeout=%.1f delay=%.2f gap=%.2f valid=%.2f freeze=%.1f",
        name.c_str(), ch->topic.c_str(), ch->type.c_str(), ch->expected_hz, ch->timeout_sec,
        ch->max_delay_sec, ch->max_gap_sec, ch->min_valid_ratio, ch->freeze_timeout_sec);
      channels_.push_back(std::move(ch));
    }

    timer_ = create_wall_timer(
      std::chrono::duration<double>(report_period), [this]() { report(); });
  }

private:
  // 为某种消息类型创建订阅：回调里做"检查这条消息 + 记录"
  template<typename Msg>
  rclcpp::SubscriptionBase::SharedPtr make_sub(Channel * raw, const rclcpp::QoS & qos)
  {
    return create_subscription<Msg>(
      raw->topic, qos,
      [this, raw](typename Msg::ConstSharedPtr msg) {
        raw->tracker.tick(this->now(), robot_monitor::check(*msg));
      });
  }

  // 判定层：根据统计快照得到"原始状态"（还没防抖）
  Status evaluate(const Channel & ch, const Snapshot & s) const
  {
    if (s.age < 0.0) {
      return Status::NO_DATA;
    }
    if (s.age > ch.timeout_sec) {
      return Status::STALE;
    }
    if (s.nonfinite ||
      (ch.min_valid_ratio > 0.0 && s.min_ratio >= 0.0 && s.min_ratio < ch.min_valid_ratio))
    {
      return Status::INVALID;
    }
    if (ch.freeze_timeout_sec > 0.0 && s.frozen_sec > ch.freeze_timeout_sec) {
      return Status::FROZEN;
    }
    if (ch.max_delay_sec > 0.0 && !std::isnan(s.delay) &&
      std::fabs(s.delay) > ch.max_delay_sec)
    {
      return Status::DELAYED;
    }
    if (ch.max_gap_sec > 0.0 && s.max_gap > ch.max_gap_sec) {
      return Status::GAP;
    }
    if (ch.expected_hz > 0.0 && s.rate < slow_ratio_ * ch.expected_hz) {
      return Status::SLOW;
    }
    return Status::OK;
  }

  // 防抖：决定对外报告的状态要不要切换
  void debounce(Channel & ch, Status raw)
  {
    // 断流类状态本身已有 timeout 作门槛，立刻生效
    if (raw == Status::NO_DATA || raw == Status::STALE) {
      ch.status = raw;
      ch.pending = raw;
      ch.pending_count = 0;
      return;
    }
    // 和当前报告的状态一致：没有变化，计数清零
    if (raw == ch.status) {
      ch.pending_count = 0;
      return;
    }
    // 和当前不同：看是不是连续出现
    if (raw == ch.pending) {
      ++ch.pending_count;
    } else {
      ch.pending = raw;
      ch.pending_count = 1;
    }
    const int needed = (raw == Status::OK) ? good_count_ : bad_count_;
    if (ch.pending_count >= needed) {
      ch.status = raw;
      ch.pending_count = 0;
    }
  }

  static std::string describe(const Channel & ch, const Snapshot & s)
  {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "%.1f Hz (expect %.1f), age %.2f s, gap %.2f s",
      s.rate, ch.expected_hz, s.age, s.max_gap);
    std::string out(buf);
    if (!std::isnan(s.delay)) {
      std::snprintf(buf, sizeof(buf), ", delay %.3f s", s.delay);
      out += buf;
    }
    if (s.min_ratio >= 0.0) {
      std::snprintf(buf, sizeof(buf), ", valid %.0f%%", s.min_ratio * 100.0);
      out += buf;
    }
    if (ch.freeze_timeout_sec > 0.0) {
      std::snprintf(buf, sizeof(buf), ", unchanged %.1f s", s.frozen_sec);
      out += buf;
    }
    if (s.nonfinite) {
      out += ", NaN/inf found";
    }
    return out;
  }

  // [2b] 诊断任务：把 Channel 的当前状态翻译成 diagnostics 的级别和键值
  void fill_diag(const Channel & ch, diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    const Snapshot & s = ch.last_snap;

    switch (ch.status) {
      case Status::NO_DATA:
      case Status::STALE:
        stat.summary(DS::ERROR, to_str(ch.status));
        break;
      case Status::OK:
        stat.summary(DS::OK, "OK");
        break;
      default:
        stat.summary(DS::WARN, to_str(ch.status));
        break;
    }

    stat.add("topic", ch.topic);
    stat.addf("rate_hz", "%.1f", s.rate);
    stat.addf("expected_hz", "%.1f", ch.expected_hz);
    stat.addf("age_sec", "%.2f", s.age);
    stat.addf("max_gap_sec", "%.2f", s.max_gap);
    if (!std::isnan(s.delay)) {
      stat.addf("delay_sec", "%.3f", s.delay);
    }
    if (s.min_ratio >= 0.0) {
      stat.addf("valid_ratio", "%.2f", s.min_ratio);
    }
    if (ch.freeze_timeout_sec > 0.0) {
      stat.addf("unchanged_sec", "%.1f", s.frozen_sec);
    }
    stat.add("nonfinite", s.nonfinite ? "true" : "false");
  }

  // 输出层：每秒调用一次
  void report()
  {
    const auto t = now();
    const bool print_summary = (++tick_ % summary_every_ == 0);   // 每 summary_every_ 秒输出一次汇总

    for (auto & ch : channels_) {
      const Snapshot s = ch->tracker.snapshot(t);
      ch->last_snap = s;                                   // [2b] 缓存给诊断任务用
      const Status raw = evaluate(*ch, s);
      const Status prev = ch->status;
      debounce(*ch, raw);
      const std::string d = describe(*ch, s);

      if (ch->status != prev) {
        if (ch->status == Status::OK) {
          RCLCPP_INFO(get_logger(), "[%s] %s -> OK  (%s)",
            ch->topic.c_str(), to_str(prev), d.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "[%s] %s -> %s  (%s)",
            ch->topic.c_str(), to_str(prev), to_str(ch->status), d.c_str());
        }
      } else if (print_summary) {
        if (ch->status == Status::OK) {
          RCLCPP_INFO(get_logger(), "[%s] OK  %s", ch->topic.c_str(), d.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "[%s] %s  %s",
            ch->topic.c_str(), to_str(ch->status), d.c_str());
        }
      }
    }
  }

  std::vector<std::unique_ptr<Channel>> channels_;
  rclcpp::TimerBase::SharedPtr timer_;
  diagnostic_updater::Updater updater_;                    // [2b]
  double slow_ratio_{0.7};
  int bad_count_{3};
  int good_count_{2};
  int summary_every_{5};
  int tick_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RobotMonitor>());
  rclcpp::shutdown();
  return 0;
}