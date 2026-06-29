#pragma once

#include <map>
#include <string>
#include <vector>

#include "jsonl_logger.hpp"
#include "types.hpp"

namespace pcs {

class CoordinatorNode {
 public:
  CoordinatorNode();

  std::vector<WindowGrant> ComputeGrants(const std::vector<VehicleTelemetry>& telemetries, int frame_id);

 private:
  JsonlLogger logger_;
  std::map<std::string, CellId> previous_anchor_by_vehicle_;

  std::vector<Candidate> BuildCandidates(const VehicleTelemetry& telemetry,
                                         const std::vector<Candidate>& already_selected) const;
  double ObservationQuality(const RegionMeta& region) const;
  double PredictionScore(const VehicleStatus& status, CellId cell) const;
  double CommunicationScore(const VehicleStatus& status) const;
  double ContinuityScore(const std::string& vehicle_id, CellId cell) const;
  double OverlapPenalty(const std::vector<CellId>& window, const std::vector<Candidate>& selected) const;
  CellId FindOrCreateGroupAnchor(const Candidate& candidate,
                                 const std::map<CellId, std::vector<Candidate>>& windows) const;
};

}  // namespace pcs
