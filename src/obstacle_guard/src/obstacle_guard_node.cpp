// Thin ROS 2 wrapper around the core detector + safety monitor.
// Subscribes:  /lidar/points (sensor_msgs/PointCloud2, x/y/z float32)
// Publishes:   ~/stop (std_msgs/Bool), ~/nearest_distance (std_msgs/Float32),
//              ~/state (std_msgs/String), ~/processing_ms (std_msgs/Float32)
// The stop topic is published on a timer, not only on new clouds, so a dead
// sensor still produces a STOP (fail-safe) instead of silence.
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

#include "obstacle_guard/detector.hpp"
#include "obstacle_guard/safety_monitor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

namespace obstacle_guard {

class ObstacleGuardNode : public rclcpp::Node {
 public:
  ObstacleGuardNode()
      : Node("obstacle_guard"),
        steady_clock_(RCL_STEADY_TIME),
        watchdog_(declare_parameter<int>("watchdog_timeout_ms", 300) * 1000000LL) {
    DetectorConfig cfg;
    cfg.roi_max_x = static_cast<float>(declare_parameter<double>("roi_max_x", cfg.roi_max_x));
    cfg.voxel_size = static_cast<float>(declare_parameter<double>("voxel_size", cfg.voxel_size));
    cfg.ground_dist_threshold = static_cast<float>(
        declare_parameter<double>("ground_dist_threshold", cfg.ground_dist_threshold));
    cfg.cluster_tolerance =
        static_cast<float>(declare_parameter<double>("cluster_tolerance", cfg.cluster_tolerance));
    cfg.min_cluster_points = static_cast<std::size_t>(
        declare_parameter<int>("min_cluster_points", static_cast<int>(cfg.min_cluster_points)));
    cfg.protective_field_length = static_cast<float>(
        declare_parameter<double>("protective_field_length", cfg.protective_field_length));
    cfg.protective_field_half_width = static_cast<float>(declare_parameter<double>(
        "protective_field_half_width", cfg.protective_field_half_width));
    cfg.coverage_bin_deg =
        static_cast<float>(declare_parameter<double>("coverage_bin_deg", cfg.coverage_bin_deg));
    cfg.coverage_min_returns = static_cast<std::size_t>(declare_parameter<int>(
        "coverage_min_returns", static_cast<int>(cfg.coverage_min_returns)));
    // REQ-04: data older than this (header stamp vs node clock) is not used.
    max_data_age_ns_ = declare_parameter<int>("max_data_age_ms", 300) * 1000000LL;
    detector_ = std::make_unique<Detector>(cfg);
    safety_cfg_.max_invalid_fraction = static_cast<float>(
        declare_parameter<double>("max_invalid_fraction", safety_cfg_.max_invalid_fraction));

    stop_pub_ = create_publisher<std_msgs::msg::Bool>("~/stop", rclcpp::QoS(10).reliable());
    nearest_pub_ = create_publisher<std_msgs::msg::Float32>("~/nearest_distance", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("~/state", 10);
    latency_pub_ = create_publisher<std_msgs::msg::Float32>("~/processing_ms", 10);

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar/points", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onCloud(*msg); });

    const auto period = std::chrono::milliseconds(declare_parameter<int>("publish_period_ms", 50));
    // Wall timer on purpose: keeps publishing STOP even if sim time freezes.
    timer_ = create_wall_timer(period, [this]() { publishDecision(); });
  }

 private:
  void onCloud(const sensor_msgs::msg::PointCloud2& msg) {
    const auto t0 = std::chrono::steady_clock::now();
    // ISSUE-6: arrival time alone is not enough; check how old the data is.
    // The stamp is read with the node clock's type, so in simulation
    // (use_sim_time) both sides are sim time. Old or future data is dropped
    // without refreshing the watchdog, so the guard reports FAULT_STALE.
    const rclcpp::Time stamp(msg.header.stamp, get_clock()->get_clock_type());
    const std::int64_t now_ns = get_clock()->now().nanoseconds();
    if (!dataFresh(stamp.nanoseconds(), now_ns, max_data_age_ns_, kMaxFutureNs)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "dropping cloud: data age %.0f ms outside [-%.0f, %.0f] ms",
                           static_cast<double>(now_ns - stamp.nanoseconds()) / 1e6,
                           static_cast<double>(kMaxFutureNs) / 1e6,
                           static_cast<double>(max_data_age_ns_) / 1e6);
      std::lock_guard<std::mutex> lock(mutex_);
      watchdog_.reject();
      return;
    }
    std::vector<Point3> points;
    points.reserve(static_cast<std::size_t>(msg.width) * msg.height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");
      for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
        points.push_back({*it_x, *it_y, *it_z});
      }
    } catch (const std::exception& e) {
      // Malformed cloud: do NOT feed the watchdog, so it degrades to STALE.
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "bad cloud: %s", e.what());
      return;
    }
    const auto result = detector_->process(points);
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_result_ = result;
      watchdog_.feed(steady_clock_.now().nanoseconds());
    }
    std_msgs::msg::Float32 nearest;
    nearest.data = result.nearest_distance;
    nearest_pub_->publish(nearest);
    std_msgs::msg::Float32 latency;
    latency.data = static_cast<float>(ms);
    latency_pub_->publish(latency);
    publishDecision();
  }

  void publishDecision() {
    SafetyDecision decision;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto input = watchdog_.check(steady_clock_.now().nanoseconds());
      decision = decide(safety_cfg_, input, last_result_ ? &*last_result_ : nullptr);
    }
    std_msgs::msg::Bool stop;
    stop.data = decision.stop;
    stop_pub_->publish(stop);
    std_msgs::msg::String state;
    state.data = toString(decision.state);
    state_pub_->publish(state);
  }

  static constexpr std::int64_t kMaxFutureNs = 50000000LL;  // 50 ms clock skew allowance

  std::int64_t max_data_age_ns_{300000000LL};
  rclcpp::Clock steady_clock_;
  InputWatchdog watchdog_;
  SafetyConfig safety_cfg_;
  std::unique_ptr<Detector> detector_;
  std::optional<DetectionResult> last_result_;
  std::mutex mutex_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr nearest_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr latency_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace obstacle_guard

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<obstacle_guard::ObstacleGuardNode>());
  rclcpp::shutdown();
  return 0;
}
