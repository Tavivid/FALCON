#include <chrono>
#include <memory>
#include <string>

#include "pointcloud_sharing_ros2/protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

namespace {

class VehicleSubscriberRos2 : public rclcpp::Node {
 public:
  VehicleSubscriberRos2() : Node("vehicle_subscriber_ros2") {
    receiver_id_ = declare_parameter<std::string>("receiver_id", "receiver_1");
    center_i_ = declare_parameter<int>("center_i", 4);
    center_j_ = declare_parameter<int>("center_j", 2);
    quality_ = declare_parameter<std::string>("quality", "medium");
    radius_ = declare_parameter<int>("radius", 1);
    const int period_ms = declare_parameter<int>("period_ms", 100);

    const auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(3)).best_effort();

    request_pub_ = create_publisher<std_msgs::msg::String>("/v2x/request", reliable_qos);
    shared_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/v2x/shared/pointcloud",
        cloud_qos,
        [this](const sensor_msgs::msg::PointCloud2& msg) {
          const auto points = pcs_ros2::ReadPointCloud2(msg);
          RCLCPP_INFO(
              get_logger(),
              "received shared cloud: points=%zu meta='%s'",
              points.size(),
              msg.header.frame_id.c_str());
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(period_ms), [this]() { PublishRequest(); });
  }

 private:
  std::string receiver_id_;
  int frame_ = 0;
  int center_i_ = 0;
  int center_j_ = 0;
  std::string quality_;
  int radius_ = 1;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr request_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr shared_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  void PublishRequest() {
    pcs_ros2::Request request;
    request.receiver_id = receiver_id_;
    request.frame = frame_;
    request.center = {center_i_, center_j_};
    request.quality = quality_;
    request.radius = radius_;

    std_msgs::msg::String msg;
    msg.data = pcs_ros2::PackRequest(request);
    request_pub_->publish(msg);
    ++frame_;
  }
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleSubscriberRos2>());
  rclcpp::shutdown();
  return 0;
}
