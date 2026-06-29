#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace pcs_ros2 {

constexpr double kPi = 3.14159265358979323846;
constexpr double kCellSizeMeters = 3.0;
constexpr int kWindowRadius = 1;
constexpr int kGrantTtlFrames = 3;

struct CellId {
  int i = 0;
  int j = 0;

  bool operator<(const CellId& other) const {
    return std::tie(i, j) < std::tie(other.i, other.j);
  }
};

struct Point3D {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
};

struct Status {
  std::string vehicle_id;
  int frame = 0;
  double x = 0.0;
  double y = 0.0;
  double velocity = 0.0;
  double heading = 0.0;
  double success = 1.0;
  double latency_ms = 0.0;
  double loss = 0.0;
  double queue = 0.0;
};

struct Region {
  std::string vehicle_id;
  int frame = 0;
  CellId cell;
  int points = 0;
  int bytes = 0;
  double distance = 0.0;
  double view_angle = 0.0;
};

struct Grant {
  std::string vehicle_id;
  int frame = 0;
  int expires = 0;
  CellId anchor;
  int rank = 0;
  std::string quality;
};

struct Request {
  std::string receiver_id;
  int frame = 0;
  CellId center;
  std::string quality;
  int radius = 1;
};

inline double Clamp(double value, double lo, double hi) {
  return std::max(lo, std::min(hi, value));
}

inline double Distance(double x1, double y1, double x2, double y2) {
  const double dx = x1 - x2;
  const double dy = y1 - y2;
  return std::sqrt(dx * dx + dy * dy);
}

inline double AngleDifference(double a, double b) {
  double diff = std::fmod(std::fabs(a - b) + kPi, 2.0 * kPi) - kPi;
  return std::fabs(diff);
}

inline double CellCenterX(CellId cell) {
  return cell.i * kCellSizeMeters;
}

inline double CellCenterY(CellId cell) {
  return cell.j * kCellSizeMeters;
}

inline std::vector<CellId> MakeWindow(CellId anchor, int radius = kWindowRadius) {
  std::vector<CellId> cells;
  for (int di = -radius; di <= radius; ++di) {
    for (int dj = -radius; dj <= radius; ++dj) {
      cells.push_back({anchor.i + di, anchor.j + dj});
    }
  }
  return cells;
}

inline std::string QualityForRank(int rank) {
  if (rank == 1 || rank == 2) {
    return "high";
  }
  if (rank == 3) {
    return "low";
  }
  return "meta";
}

inline std::map<std::string, std::string> ParseKv(const std::string& text) {
  std::map<std::string, std::string> values;
  std::stringstream ss(text);
  std::string item;
  while (std::getline(ss, item, ';')) {
    const std::size_t pos = item.find('=');
    if (pos != std::string::npos) {
      values[item.substr(0, pos)] = item.substr(pos + 1);
    }
  }
  return values;
}

inline std::string CellToString(CellId cell) {
  return std::to_string(cell.i) + "," + std::to_string(cell.j);
}

inline CellId ParseCell(const std::string& value) {
  const std::size_t pos = value.find(',');
  if (pos == std::string::npos) {
    return {};
  }
  return {std::stoi(value.substr(0, pos)), std::stoi(value.substr(pos + 1))};
}

inline std::string PackStatus(const Status& status) {
  std::ostringstream oss;
  oss << "vehicle=" << status.vehicle_id
      << ";frame=" << status.frame
      << ";x=" << status.x
      << ";y=" << status.y
      << ";velocity=" << status.velocity
      << ";heading=" << status.heading
      << ";success=" << status.success
      << ";latency_ms=" << status.latency_ms
      << ";loss=" << status.loss
      << ";queue=" << status.queue;
  return oss.str();
}

inline Status ParseStatus(const std::string& text) {
  const auto kv = ParseKv(text);
  Status status;
  status.vehicle_id = kv.at("vehicle");
  status.frame = std::stoi(kv.at("frame"));
  status.x = std::stod(kv.at("x"));
  status.y = std::stod(kv.at("y"));
  status.velocity = std::stod(kv.at("velocity"));
  status.heading = std::stod(kv.at("heading"));
  status.success = std::stod(kv.at("success"));
  status.latency_ms = std::stod(kv.at("latency_ms"));
  status.loss = std::stod(kv.at("loss"));
  status.queue = std::stod(kv.at("queue"));
  return status;
}

inline std::string PackRegion(const Region& region) {
  std::ostringstream oss;
  oss << "vehicle=" << region.vehicle_id
      << ";frame=" << region.frame
      << ";cell=" << CellToString(region.cell)
      << ";points=" << region.points
      << ";bytes=" << region.bytes
      << ";distance=" << region.distance
      << ";view_angle=" << region.view_angle;
  return oss.str();
}

inline Region ParseRegion(const std::string& text) {
  const auto kv = ParseKv(text);
  Region region;
  region.vehicle_id = kv.at("vehicle");
  region.frame = std::stoi(kv.at("frame"));
  region.cell = ParseCell(kv.at("cell"));
  region.points = std::stoi(kv.at("points"));
  region.bytes = std::stoi(kv.at("bytes"));
  region.distance = std::stod(kv.at("distance"));
  region.view_angle = std::stod(kv.at("view_angle"));
  return region;
}

inline std::string PackGrant(const Grant& grant) {
  std::ostringstream oss;
  oss << "vehicle=" << grant.vehicle_id
      << ";frame=" << grant.frame
      << ";expires=" << grant.expires
      << ";anchor=" << CellToString(grant.anchor)
      << ";rank=" << grant.rank
      << ";quality=" << grant.quality;
  return oss.str();
}

inline Grant ParseGrant(const std::string& text) {
  const auto kv = ParseKv(text);
  Grant grant;
  grant.vehicle_id = kv.at("vehicle");
  grant.frame = std::stoi(kv.at("frame"));
  grant.expires = std::stoi(kv.at("expires"));
  grant.anchor = ParseCell(kv.at("anchor"));
  grant.rank = std::stoi(kv.at("rank"));
  grant.quality = kv.at("quality");
  return grant;
}

inline std::string PackRequest(const Request& request) {
  std::ostringstream oss;
  oss << "receiver=" << request.receiver_id
      << ";frame=" << request.frame
      << ";center=" << CellToString(request.center)
      << ";quality=" << request.quality
      << ";radius=" << request.radius;
  return oss.str();
}

inline Request ParseRequest(const std::string& text) {
  const auto kv = ParseKv(text);
  Request request;
  request.receiver_id = kv.at("receiver");
  request.frame = std::stoi(kv.at("frame"));
  request.center = ParseCell(kv.at("center"));
  request.quality = kv.at("quality");
  request.radius = std::stoi(kv.at("radius"));
  return request;
}

inline std::vector<Point3D> DownsampleEveryNth(const std::vector<Point3D>& points, int nth) {
  if (nth <= 1) {
    return points;
  }
  std::vector<Point3D> sampled;
  for (std::size_t i = 0; i < points.size(); i += static_cast<std::size_t>(nth)) {
    sampled.push_back(points[i]);
  }
  return sampled;
}

inline sensor_msgs::msg::PointCloud2 MakePointCloud2(
    const std::vector<Point3D>& points,
    const std::string& frame_id,
    const rclcpp::Time& stamp) {
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(points.size());
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.point_step = 12;
  msg.row_step = msg.point_step * msg.width;
  msg.fields.resize(3);
  msg.fields[0].name = "x";
  msg.fields[0].offset = 0;
  msg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[0].count = 1;
  msg.fields[1].name = "y";
  msg.fields[1].offset = 4;
  msg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[1].count = 1;
  msg.fields[2].name = "z";
  msg.fields[2].offset = 8;
  msg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[2].count = 1;
  msg.data.resize(points.size() * msg.point_step);
  for (std::size_t i = 0; i < points.size(); ++i) {
    std::memcpy(&msg.data[i * msg.point_step + 0], &points[i].x, sizeof(float));
    std::memcpy(&msg.data[i * msg.point_step + 4], &points[i].y, sizeof(float));
    std::memcpy(&msg.data[i * msg.point_step + 8], &points[i].z, sizeof(float));
  }
  return msg;
}

inline std::vector<Point3D> ReadPointCloud2(const sensor_msgs::msg::PointCloud2& msg) {
  std::vector<Point3D> points;
  if (msg.point_step < 12) {
    return points;
  }
  points.resize(static_cast<std::size_t>(msg.width) * msg.height);
  for (std::size_t i = 0; i < points.size(); ++i) {
    std::memcpy(&points[i].x, &msg.data[i * msg.point_step + 0], sizeof(float));
    std::memcpy(&points[i].y, &msg.data[i * msg.point_step + 4], sizeof(float));
    std::memcpy(&points[i].z, &msg.data[i * msg.point_step + 8], sizeof(float));
  }
  return points;
}

}  // namespace pcs_ros2
