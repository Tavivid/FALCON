#pragma once

#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

namespace pcs {

struct CellId {
  int i = 0;
  int j = 0;

  bool operator<(const CellId& other) const {
    return std::tie(i, j) < std::tie(other.i, other.j);
  }

  bool operator==(const CellId& other) const {
    return i == other.i && j == other.j;
  }
};

struct Point3D {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct CellPointCloud {
  CellId cell;
  std::vector<Point3D> points;
};

struct RegionMeta {
  CellId cell;
  int point_count = 0;
  int bytes = 0;
  double centroid_x = 0.0;
  double centroid_y = 0.0;
  double distance = 0.0;
  double view_angle = 0.0;
};

struct VehicleStatus {
  std::string vehicle_id;
  int64_t timestamp_ns = 0;
  double x = 0.0;
  double y = 0.0;
  double velocity_mps = 0.0;
  double heading_rad = 0.0;
  double send_success_rate = 1.0;
  double average_latency_ms = 0.0;
  double loss_rate = 0.0;
  double queue_length = 0.0;
  bool disconnected = false;
};

struct VehicleTelemetry {
  VehicleStatus status;
  std::vector<RegionMeta> regions;
};

struct WindowGrant {
  std::string vehicle_id;
  int frame_id = 0;
  int expires_frame = 0;
  CellId anchor;
  std::vector<CellId> cells;
  int rank = 0;
  std::string quality;
};

struct BrokerPointCloud {
  std::string source_vehicle_id;
  std::string window_id;
  CellId center_cell;
  std::vector<CellId> cells;
  int rank = 0;
  std::string quality;
  int frame_id = 0;
  std::vector<Point3D> points;
};

struct ReceiverRequest {
  std::string receiver_id;
  int frame_id = 0;
  std::vector<CellId> requested_cells;
  std::string quality = "high";
  int max_bytes = 12000;
};

struct Delivery {
  std::string receiver_id;
  int frame_id = 0;
  std::string strategy;
  std::vector<Point3D> points;
  int source_fragments = 0;
  int bytes = 0;
};

struct Candidate {
  std::string vehicle_id;
  CellId anchor;
  std::vector<CellId> window;
  double q = 0.0;
  double p = 0.0;
  double c = 0.0;
  double h = 0.0;
  double r = 0.0;
  double cost = 0.0;
  double score = 0.0;
  int rank = 0;
};

}  // namespace pcs
