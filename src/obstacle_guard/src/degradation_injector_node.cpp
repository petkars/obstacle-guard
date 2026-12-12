// Fault-injection node: sits between the simulator and the guard.
//   /lidar/points_raw  --[degrade + delay + frame drop]-->  /lidar/points
// Spatial degradations reuse the same core degrade() as the offline sweep.
// Temporal ones (latency, dropped frames, freeze) only exist here.
// All parameters are dynamic, so a test can change them mid-run with
// `ros2 param set /degradation_injector dropout_prob 0.6`.
#include <chrono>
#include <deque>
#include <memory>
#include <random>

#include "obstacle_guard/degradation.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace obstacle_guard {

class DegradationInjectorNode : public rclcpp::Node {
 public:
  DegradationInjectorNode() : Node("degradation_injector") {
    declare_parameter("noise_stddev", 0.0);
    declare_parameter("dropout_prob", 0.0);
    declare_parameter("blind_sector_start_deg", 0.0);
    declare_parameter("blind_sector_end_deg", 0.0);
    declare_parameter("clutter_points", 0);
    declare_parameter("clutter_max_range", 1.5);
    declare_parameter("max_range", 1000.0);
    declare_parameter("nan_prob", 0.0);
    declare_parameter("latency_ms", 0);
    declare_parameter("frame_drop_prob", 0.0);
    declare_parameter("freeze", false);  // stop forwarding entirely
    declare_parameter("seed", 7);

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lidar/points", rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar/points_raw", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onCloud(*msg); });
    // Release delayed frames; wall timer so latency is real time.
    timer_ = create_wall_timer(std::chrono::milliseconds(2), [this]() { release(); });
    rng_.seed(static_cast<std::uint32_t>(get_parameter("seed").as_int()));
  }

 private:
  DegradationConfig currentConfig() {
    DegradationConfig c;
    c.noise_stddev = static_cast<float>(get_parameter("noise_stddev").as_double());
    c.dropout_prob = static_cast<float>(get_parameter("dropout_prob").as_double());
    c.blind_sector_start_deg = static_cast<float>(get_parameter("blind_sector_start_deg").as_double());
    c.blind_sector_end_deg = static_cast<float>(get_parameter("blind_sector_end_deg").as_double());
    c.clutter_points = static_cast<std::size_t>(get_parameter("clutter_points").as_int());
    c.clutter_max_range = static_cast<float>(get_parameter("clutter_max_range").as_double());
    c.max_range = static_cast<float>(get_parameter("max_range").as_double());
    c.nan_prob = static_cast<float>(get_parameter("nan_prob").as_double());
    c.seed = static_cast<std::uint32_t>(get_parameter("seed").as_int()) + frame_count_;
    return c;
  }

  void onCloud(const sensor_msgs::msg::PointCloud2& in) {
    ++frame_count_;
    if (get_parameter("freeze").as_bool()) return;
    const double drop_p = get_parameter("frame_drop_prob").as_double();
    if (drop_p > 0.0 && std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < drop_p) return;

    std::vector<Point3> pts;
    pts.reserve(static_cast<std::size_t>(in.width) * in.height);
    sensor_msgs::PointCloud2ConstIterator<float> ix(in, "x"), iy(in, "y"), iz(in, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) pts.push_back({*ix, *iy, *iz});
    const auto out_pts = degrade(pts, currentConfig());

    auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
    out->header = in.header;  // keep the original stamp: latency stays visible downstream
    out->height = 1;
    out->is_dense = false;
    sensor_msgs::PointCloud2Modifier mod(*out);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(out_pts.size());
    sensor_msgs::PointCloud2Iterator<float> ox(*out, "x"), oy(*out, "y"), oz(*out, "z");
    for (const auto& p : out_pts) {
      *ox = p.x;
      *oy = p.y;
      *oz = p.z;
      ++ox;
      ++oy;
      ++oz;
    }
    const auto release_at =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(get_parameter("latency_ms").as_int());
    queue_.push_back({release_at, std::move(out)});
  }

  void release() {
    const auto now = std::chrono::steady_clock::now();
    while (!queue_.empty() && queue_.front().first <= now) {
      pub_->publish(std::move(queue_.front().second));
      queue_.pop_front();
    }
  }

  std::mt19937 rng_;
  std::uint32_t frame_count_{0};
  std::deque<std::pair<std::chrono::steady_clock::time_point,
                       std::unique_ptr<sensor_msgs::msg::PointCloud2>>> queue_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace obstacle_guard

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<obstacle_guard::DegradationInjectorNode>());
  rclcpp::shutdown();
  return 0;
}
