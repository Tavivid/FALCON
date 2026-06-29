#include <cmath>
#include <chrono>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "pointcloud_sharing_ros2/protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

namespace {

class VehiclePublisherRos2 : public rclcpp::Node {
 public:
  VehiclePublisherRos2() : Node("vehicle_publisher_ros2"), rng_(42), noise_(-1.0F, 1.0F) {
    vehicle_id_ = declare_parameter<std::string>("vehicle_id", "vehicle_A");
    status_.vehicle_id = vehicle_id_;
    status_.x = declare_parameter<double>("x", 2.0);
    status_.y = declare_parameter<double>("y", 3.0);
    status_.velocity = declare_parameter<double>("velocity", 6.0);
    status_.heading = declare_parameter<double>("heading", 0.15);
    status_.success = declare_parameter<double>("send_success_rate", 0.93);
    status_.latency_ms = declare_parameter<double>("latency_ms", 8.0);
    const int period_ms = declare_parameter<int>("period_ms", 100);

    const auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    status_pub_ = create_publisher<std_msgs::msg::String>("/v2x/status", reliable_qos);
    region_pub_ = create_publisher<std_msgs::msg::String>("/v2x/region_meta", reliable_qos);
    high_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/v2x/raw/" + vehicle_id_ + "/high/pointcloud", cloud_qos);
    low_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "/v2x/raw/" + vehicle_id_ + "/low/pointcloud", cloud_qos);

    grant_sub_ = create_subscription<std_msgs::msg::String>(
        "/v2x/coordinator/window_grant/" + vehicle_id_,
        reliable_qos,
        [this](const std_msgs::msg::String& msg) {
          latest_grant_ = pcs_ros2::ParseGrant(msg.data);
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(period_ms), [this]() { Tick(); });
  }

 private:
  std::string vehicle_id_;
  int frame_ = 0;
  pcs_ros2::Status status_;
  pcs_ros2::Grant latest_grant_;
  std::map<pcs_ros2::CellId, std::vector<pcs_ros2::Point3D>> segmented_;
  std::mt19937 rng_;
  std::uniform_real_distribution<float> noise_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr region_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr high_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr low_cloud_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr grant_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  void Tick() {
    Move();
    GenerateSyntheticPointCloud();
    PublishMeta();
    PublishPointCloudIfGranted();
    ++frame_;
  }

  void Move() {
    const double dt = 0.1;
    status_.frame = frame_;
    status_.x += std::cos(status_.heading) * status_.velocity * dt;
    status_.y += std::sin(status_.heading) * status_.velocity * dt;
    status_.heading += 0.015 * std::sin(frame_ * 0.3 + status_.velocity);
    status_.success = pcs_ros2::Clamp(status_.success + 0.01 * std::sin(frame_ * 0.4), 0.45, 0.99);
    status_.latency_ms = pcs_ros2::Clamp(status_.latency_ms + 0.4 * std::cos(frame_ * 0.2), 5.0, 45.0);
    status_.loss = pcs_ros2::Clamp(1.0 - status_.success, 0.0, 0.35);
    status_.queue = pcs_ros2::Clamp(status_.queue + 0.05 * std::sin(frame_ * 0.5), 0.0, 3.0);
  }

  void GenerateSyntheticPointCloud() {
    segmented_.clear();
    const int center_i = static_cast<int>(std::round(status_.x / pcs_ros2::kCellSizeMeters));
    const int center_j = static_cast<int>(std::round(status_.y / pcs_ros2::kCellSizeMeters));

    for (int di = -2; di <= 2; ++di) {
      for (int dj = -2; dj <= 2; ++dj) {
        pcs_ros2::CellId cell{center_i + di, center_j + dj};
        const int base_points = 32 + static_cast<int>(10.0 / (1.0 + std::abs(di) + std::abs(dj)));
        const int point_count = base_points + (frame_ % 5) * 5;
        auto& points = segmented_[cell];
        for (int k = 0; k < point_count; ++k) {
          points.push_back({
              static_cast<float>(pcs_ros2::CellCenterX(cell) + noise_(rng_)),
              static_cast<float>(pcs_ros2::CellCenterY(cell) + noise_(rng_)),
              static_cast<float>(0.2 * std::sin(k * 0.2)),
          });
        }
      }
    }
  }

  void PublishMeta() {
    std_msgs::msg::String status_msg;
    status_msg.data = pcs_ros2::PackStatus(status_);
    status_pub_->publish(status_msg);

    for (const auto& [cell, points] : segmented_) {
      pcs_ros2::Region region;
      region.vehicle_id = vehicle_id_;
      region.frame = frame_;
      region.cell = cell;
      region.points = static_cast<int>(points.size());
      region.bytes = static_cast<int>(points.size() * sizeof(pcs_ros2::Point3D));
      region.distance = pcs_ros2::Distance(status_.x, status_.y, pcs_ros2::CellCenterX(cell), pcs_ros2::CellCenterY(cell));
      region.view_angle = pcs_ros2::AngleDifference(
          status_.heading, std::atan2(pcs_ros2::CellCenterY(cell) - status_.y, pcs_ros2::CellCenterX(cell) - status_.x));

      std_msgs::msg::String region_msg;
      region_msg.data = pcs_ros2::PackRegion(region);
      region_pub_->publish(region_msg);
    }
  }

  void PublishPointCloudIfGranted() {
    if (latest_grant_.vehicle_id != vehicle_id_ || latest_grant_.quality == "meta" || latest_grant_.expires < frame_) {
      return;
    }

    std::vector<pcs_ros2::Point3D> points;
    for (const auto& cell : pcs_ros2::MakeWindow(latest_grant_.anchor)) {
      auto it = segmented_.find(cell);
      if (it == segmented_.end()) {
        continue;
      }
      if (latest_grant_.rank == 3) {
        std::vector<pcs_ros2::Point3D> low = pcs_ros2::DownsampleEveryNth(it->second, 3);
        points.insert(points.end(), low.begin(), low.end());
      } else {
        points.insert(points.end(), it->second.begin(), it->second.end());
      }
    }

    const std::string frame_id = "vehicle=" + vehicle_id_ +
                                 ";frame=" + std::to_string(frame_) +
                                 ";rank=" + std::to_string(latest_grant_.rank) +
                                 ";quality=" + latest_grant_.quality +
                                 ";anchor=" + pcs_ros2::CellToString(latest_grant_.anchor);
    auto cloud_msg = pcs_ros2::MakePointCloud2(points, frame_id, now());
    if (latest_grant_.quality == "low") {
      low_cloud_pub_->publish(cloud_msg);
    } else {
      high_cloud_pub_->publish(cloud_msg);
    }
  }
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehiclePublisherRos2>());
  rclcpp::shutdown();
  return 0;
}
