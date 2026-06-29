#include "vehicle_subscriber_node.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>

#include "utils.hpp"

namespace pcs {

VehicleSubscriberNode::VehicleSubscriberNode(std::string receiver_id)
    : receiver_id_(std::move(receiver_id)), logger_("subscriber_" + receiver_id_) {}

ReceiverRequest VehicleSubscriberNode::BuildRequest(int frame_id, CellId center, std::string quality) const {
  ReceiverRequest request;
  request.receiver_id = receiver_id_;
  request.frame_id = frame_id;
  request.requested_cells = MakeWindow(center, quality == "low" ? 2 : 1);
  request.quality = std::move(quality);
  request.max_bytes = request.quality == "high" ? 20000 : (request.quality == "medium" ? 12000 : 7000);
  return request;
}

void VehicleSubscriberNode::Receive(const Delivery& delivery) {
  std::filesystem::create_directories("output/received/" + receiver_id_);
  const std::string path = "output/received/" + receiver_id_ + "/" + PadFrame(delivery.frame_id) + ".pcd";
  SavePcd(path, delivery.points);
  logger_.Write("{\"event\":\"receive_delivery\",\"frame_id\":" + std::to_string(delivery.frame_id) +
                ",\"receiver_id\":\"" + receiver_id_ + "\",\"strategy\":\"" + delivery.strategy +
                "\",\"points\":" + std::to_string(delivery.points.size()) + ",\"bytes\":" +
                std::to_string(delivery.bytes) + ",\"path\":\"" + path + "\"}");
}

std::string VehicleSubscriberNode::PadFrame(int frame_id) {
  std::ostringstream oss;
  oss << std::setw(6) << std::setfill('0') << frame_id;
  return oss.str();
}

void VehicleSubscriberNode::SavePcd(const std::string& path, const std::vector<Point3D>& points) {
  std::ofstream out(path, std::ios::out | std::ios::trunc);
  out << "# .PCD v0.7 - Point Cloud Data file format\n";
  out << "VERSION 0.7\n";
  out << "FIELDS x y z\n";
  out << "SIZE 4 4 4\n";
  out << "TYPE F F F\n";
  out << "COUNT 1 1 1\n";
  out << "WIDTH " << points.size() << "\n";
  out << "HEIGHT 1\n";
  out << "VIEWPOINT 0 0 0 1 0 0 0\n";
  out << "POINTS " << points.size() << "\n";
  out << "DATA ascii\n";
  for (const auto& p : points) {
    out << std::fixed << std::setprecision(4) << p.x << ' ' << p.y << ' ' << p.z << '\n';
  }
}

}  // namespace pcs
