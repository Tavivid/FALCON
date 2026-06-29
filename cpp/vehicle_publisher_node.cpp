#include "vehicle_publisher_node.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <utility>

#include "utils.hpp"

namespace pcs {

VehiclePublisherNode::VehiclePublisherNode(std::string vehicle_id,
                                           double x,
                                           double y,
                                           double velocity,
                                           double heading,
                                           double send_success_rate,
                                           double latency_ms)
    : logger_("vehicle_" + vehicle_id),
      rng_(std::hash<std::string>{}(vehicle_id)),
      point_noise_(-1.0, 1.0) {
  status_.vehicle_id = std::move(vehicle_id);
  status_.x = x;
  status_.y = y;
  status_.velocity_mps = velocity;
  status_.heading_rad = heading;
  status_.send_success_rate = send_success_rate;
  status_.average_latency_ms = latency_ms;
}

VehicleTelemetry VehiclePublisherNode::Tick(int frame_id) {
  Move(frame_id);
  GenerateSyntheticLidar(frame_id);

  VehicleTelemetry telemetry;
  telemetry.status = status_;
  telemetry.regions = BuildRegionMeta();

  logger_.Write("{\"event\":\"send_meta\",\"frame_id\":" + std::to_string(frame_id) +
                ",\"vehicle_id\":\"" + status_.vehicle_id + "\",\"regions\":" +
                std::to_string(telemetry.regions.size()) + ",\"bytes\":" +
                std::to_string(EstimateMetaBytes(telemetry)) + "}");
  return telemetry;
}

std::optional<BrokerPointCloud> VehiclePublisherNode::PublishIfGranted(const WindowGrant& grant) const {
  if (grant.vehicle_id != status_.vehicle_id || grant.quality == "meta" || status_.disconnected) {
    return std::nullopt;
  }

  BrokerPointCloud cloud;
  cloud.source_vehicle_id = status_.vehicle_id;
  cloud.window_id = MakeWindowId(grant);
  cloud.center_cell = grant.anchor;
  cloud.cells = grant.cells;
  cloud.rank = grant.rank;
  cloud.quality = grant.quality;
  cloud.frame_id = grant.frame_id;

  for (const auto& cell : grant.cells) {
    auto it = segmented_points_.find(cell);
    if (it == segmented_points_.end()) {
      continue;
    }
    const std::vector<Point3D>& points = it->second.points;
    if (grant.rank == 3) {
      std::vector<Point3D> low = DownsampleEveryNth(points, 3);
      cloud.points.insert(cloud.points.end(), low.begin(), low.end());
    } else {
      cloud.points.insert(cloud.points.end(), points.begin(), points.end());
    }
  }

  return cloud;
}

const std::string& VehiclePublisherNode::id() const {
  return status_.vehicle_id;
}

void VehiclePublisherNode::Move(int frame_id) {
  const double dt = 0.1;
  status_.timestamp_ns = NowNs();
  status_.x += std::cos(status_.heading_rad) * status_.velocity_mps * dt;
  status_.y += std::sin(status_.heading_rad) * status_.velocity_mps * dt;
  status_.heading_rad += 0.015 * std::sin(frame_id * 0.3 + status_.velocity_mps);
  status_.send_success_rate = Clamp(status_.send_success_rate + 0.01 * std::sin(frame_id * 0.4), 0.45, 0.99);
  status_.average_latency_ms = Clamp(status_.average_latency_ms + 0.4 * std::cos(frame_id * 0.2), 5.0, 45.0);
  status_.loss_rate = Clamp(1.0 - status_.send_success_rate, 0.0, 0.35);
  status_.queue_length = Clamp(status_.queue_length + 0.05 * std::sin(frame_id * 0.5), 0.0, 3.0);
  status_.disconnected = (status_.vehicle_id == "vehicle_A" && frame_id == 5);
}

void VehiclePublisherNode::GenerateSyntheticLidar(int frame_id) {
  segmented_points_.clear();
  const int center_i = static_cast<int>(std::round(status_.x / kCellSizeMeters));
  const int center_j = static_cast<int>(std::round(status_.y / kCellSizeMeters));

  for (int di = -2; di <= 2; ++di) {
    for (int dj = -2; dj <= 2; ++dj) {
      CellId cell{center_i + di, center_j + dj};
      CellPointCloud cloud;
      cloud.cell = cell;
      const int base_points = 32 + static_cast<int>(10.0 / (1.0 + std::abs(di) + std::abs(dj)));
      const int points = base_points + (frame_id % 5) * 5;
      for (int k = 0; k < points; ++k) {
        cloud.points.push_back({
            CellCenterX(cell) + point_noise_(rng_),
            CellCenterY(cell) + point_noise_(rng_),
            0.2 * std::sin(k * 0.2),
        });
      }
      segmented_points_[cell] = std::move(cloud);
    }
  }
}

std::vector<RegionMeta> VehiclePublisherNode::BuildRegionMeta() const {
  std::vector<RegionMeta> metas;
  for (const auto& [cell, cloud] : segmented_points_) {
    RegionMeta meta;
    meta.cell = cell;
    meta.point_count = static_cast<int>(cloud.points.size());
    meta.bytes = EstimateBytes(cloud.points.size());
    for (const auto& p : cloud.points) {
      meta.centroid_x += p.x;
      meta.centroid_y += p.y;
    }
    meta.centroid_x /= std::max(1, meta.point_count);
    meta.centroid_y /= std::max(1, meta.point_count);
    meta.distance = Distance(status_.x, status_.y, meta.centroid_x, meta.centroid_y);
    meta.view_angle = AngleDifference(status_.heading_rad,
                                      std::atan2(meta.centroid_y - status_.y, meta.centroid_x - status_.x));
    metas.push_back(meta);
  }
  return metas;
}

int VehiclePublisherNode::EstimateMetaBytes(const VehicleTelemetry& telemetry) {
  return 96 + static_cast<int>(telemetry.regions.size() * 56);
}

std::string VehiclePublisherNode::MakeWindowId(const WindowGrant& grant) {
  return grant.vehicle_id + "_f" + std::to_string(grant.frame_id) + "_" + CellName(grant.anchor);
}

}  // namespace pcs
