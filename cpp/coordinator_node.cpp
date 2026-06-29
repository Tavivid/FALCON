#include "coordinator_node.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "utils.hpp"

namespace pcs {

CoordinatorNode::CoordinatorNode() : logger_("coordinator") {}

std::vector<WindowGrant> CoordinatorNode::ComputeGrants(const std::vector<VehicleTelemetry>& telemetries,
                                                        int frame_id) {
  std::vector<Candidate> best_per_vehicle;
  for (const auto& telemetry : telemetries) {
    if (telemetry.status.disconnected) {
      continue;
    }
    std::vector<Candidate> candidates = BuildCandidates(telemetry, best_per_vehicle);
    if (candidates.empty()) {
      continue;
    }
    const auto best = std::max_element(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
      return a.score < b.score;
    });
    best_per_vehicle.push_back(*best);
  }

  std::map<CellId, std::vector<Candidate>> windows;
  for (const auto& candidate : best_per_vehicle) {
    CellId grouped_anchor = FindOrCreateGroupAnchor(candidate, windows);
    Candidate grouped = candidate;
    grouped.anchor = grouped_anchor;
    grouped.window = MakeWindow(grouped_anchor);
    windows[grouped_anchor].push_back(grouped);
  }

  std::vector<WindowGrant> grants;
  for (auto& [anchor, candidates] : windows) {
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
      if (std::fabs(a.score - b.score) > 1e-9) {
        return a.score > b.score;
      }
      return a.vehicle_id < b.vehicle_id;
    });
    for (std::size_t rank_index = 0; rank_index < candidates.size(); ++rank_index) {
      const int rank = static_cast<int>(rank_index + 1);
      WindowGrant grant;
      grant.vehicle_id = candidates[rank_index].vehicle_id;
      grant.frame_id = frame_id;
      grant.expires_frame = frame_id + kGrantTtlFrames;
      grant.anchor = anchor;
      grant.cells = MakeWindow(anchor);
      grant.rank = rank;
      grant.quality = RankQuality(rank);
      grants.push_back(grant);
      previous_anchor_by_vehicle_[grant.vehicle_id] = grant.anchor;

      logger_.Write("{\"event\":\"grant\",\"frame_id\":" + std::to_string(frame_id) +
                    ",\"vehicle_id\":\"" + grant.vehicle_id + "\",\"rank\":" +
                    std::to_string(grant.rank) + ",\"quality\":\"" + grant.quality +
                    "\",\"center_cell\":\"" + CellName(grant.anchor) + "\"}");
    }
  }
  return grants;
}

std::vector<Candidate> CoordinatorNode::BuildCandidates(const VehicleTelemetry& telemetry,
                                                        const std::vector<Candidate>& already_selected) const {
  std::vector<Candidate> candidates;
  for (const auto& region : telemetry.regions) {
    Candidate candidate;
    candidate.vehicle_id = telemetry.status.vehicle_id;
    candidate.anchor = region.cell;
    candidate.window = MakeWindow(region.cell);
    candidate.q = ObservationQuality(region);
    candidate.p = PredictionScore(telemetry.status, region.cell);
    candidate.c = CommunicationScore(telemetry.status);
    candidate.h = ContinuityScore(telemetry.status.vehicle_id, region.cell);
    candidate.r = OverlapPenalty(candidate.window, already_selected);
    candidate.cost = Clamp(region.bytes / 3200.0, 0.05, 1.0);
    candidate.score = 0.35 * candidate.q + 0.25 * candidate.p + 0.20 * candidate.c +
                      0.10 * candidate.h - 0.15 * candidate.r - 0.10 * candidate.cost;
    candidates.push_back(candidate);
  }
  return candidates;
}

double CoordinatorNode::ObservationQuality(const RegionMeta& region) const {
  const double point_score = Clamp(region.point_count / 70.0, 0.0, 1.0);
  const double distance_score = Clamp(1.0 / (1.0 + region.distance / 15.0), 0.0, 1.0);
  const double view_angle_score = Clamp(1.0 - region.view_angle / kPi, 0.0, 1.0);
  return 0.50 * point_score + 0.30 * distance_score + 0.20 * view_angle_score;
}

double CoordinatorNode::PredictionScore(const VehicleStatus& status, CellId cell) const {
  const double horizon_sec = 0.3;
  const double predicted_x = status.x + std::cos(status.heading_rad) * status.velocity_mps * horizon_sec;
  const double predicted_y = status.y + std::sin(status.heading_rad) * status.velocity_mps * horizon_sec;
  const double distance = Distance(predicted_x, predicted_y, CellCenterX(cell), CellCenterY(cell));
  return Clamp(1.0 / (1.0 + distance / 9.0), 0.0, 1.0);
}

double CoordinatorNode::CommunicationScore(const VehicleStatus& status) const {
  if (status.disconnected) {
    return 0.0;
  }
  return Clamp(status.send_success_rate * 1.15 - status.average_latency_ms / 120.0 -
                   status.loss_rate * 0.8 - status.queue_length * 0.06,
               0.0,
               1.2);
}

double CoordinatorNode::ContinuityScore(const std::string& vehicle_id, CellId cell) const {
  auto it = previous_anchor_by_vehicle_.find(vehicle_id);
  if (it == previous_anchor_by_vehicle_.end()) {
    return 0.5;
  }
  const double d = Distance(cell.i, cell.j, it->second.i, it->second.j);
  return 1.0 / (1.0 + d);
}

double CoordinatorNode::OverlapPenalty(const std::vector<CellId>& window,
                                       const std::vector<Candidate>& selected) const {
  double penalty = 0.0;
  for (const auto& candidate : selected) {
    penalty = std::max(penalty, WindowOverlap(window, candidate.window));
  }
  return penalty;
}

CellId CoordinatorNode::FindOrCreateGroupAnchor(
    const Candidate& candidate,
    const std::map<CellId, std::vector<Candidate>>& windows) const {
  for (const auto& [anchor, existing] : windows) {
    (void)existing;
    if (WindowOverlap(candidate.window, MakeWindow(anchor)) >= kGroupOverlapThreshold) {
      return anchor;
    }
  }
  return candidate.anchor;
}

}  // namespace pcs
