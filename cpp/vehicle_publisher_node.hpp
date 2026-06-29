#pragma once

#include <map>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "jsonl_logger.hpp"
#include "types.hpp"

namespace pcs {

class VehiclePublisherNode {
 public:
  VehiclePublisherNode(std::string vehicle_id,
                       double x,
                       double y,
                       double velocity,
                       double heading,
                       double send_success_rate,
                       double latency_ms);

  VehicleTelemetry Tick(int frame_id);
  std::optional<BrokerPointCloud> PublishIfGranted(const WindowGrant& grant) const;
  const std::string& id() const;

 private:
  VehicleStatus status_;
  std::map<CellId, CellPointCloud> segmented_points_;
  mutable JsonlLogger logger_;
  std::mt19937 rng_;
  std::uniform_real_distribution<double> point_noise_;

  void Move(int frame_id);
  void GenerateSyntheticLidar(int frame_id);
  std::vector<RegionMeta> BuildRegionMeta() const;
  static int EstimateMetaBytes(const VehicleTelemetry& telemetry);
  static std::string MakeWindowId(const WindowGrant& grant);
};

}  // namespace pcs
