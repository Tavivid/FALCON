#include "pointcloud_sharing_system.hpp"

#include <algorithm>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "utils.hpp"

namespace pcs {

PointCloudSharingSystem::PointCloudSharingSystem() {
  vehicles_.emplace_back("vehicle_A", 2.0, 3.0, 6.0, 0.15, 0.93, 8.0);
  vehicles_.emplace_back("vehicle_B", 8.0, 4.0, 5.0, 0.35, 0.87, 12.0);
  vehicles_.emplace_back("vehicle_C", 6.0, 9.0, 4.5, -0.15, 0.91, 10.0);
  vehicles_.emplace_back("vehicle_D", 10.0, 8.0, 3.8, -0.35, 0.74, 22.0);
}

void PointCloudSharingSystem::Run(int frames) {
  for (int frame = 0; frame < frames; ++frame) {
    std::vector<VehicleTelemetry> telemetries;
    for (auto& vehicle : vehicles_) {
      telemetries.push_back(vehicle.Tick(frame));
    }

    std::vector<WindowGrant> grants = coordinator_.ComputeGrants(telemetries, frame);
    for (const auto& grant : grants) {
      auto publisher = std::find_if(vehicles_.begin(), vehicles_.end(), [&](const VehiclePublisherNode& node) {
        return node.id() == grant.vehicle_id;
      });
      if (publisher == vehicles_.end()) {
        continue;
      }
      std::optional<BrokerPointCloud> cloud = publisher->PublishIfGranted(grant);
      if (cloud.has_value()) {
        broker_.Receive(*cloud);
      }
    }

    const CellId request_center = grants.empty() ? CellId{0, 0} : grants.front().anchor;
    const std::string quality = frame % 3 == 0 ? "high" : (frame % 3 == 1 ? "medium" : "low");
    ReceiverRequest request = subscriber_.BuildRequest(frame, request_center, quality);
    Delivery delivery = broker_.ServeRequest(request);
    subscriber_.Receive(delivery);

    PrintFrameSummary(frame, grants, request, delivery);
  }
}

void PointCloudSharingSystem::PrintFrameSummary(int frame,
                                                const std::vector<WindowGrant>& grants,
                                                const ReceiverRequest& request,
                                                const Delivery& delivery) const {
  std::cout << "[frame " << frame << "] grants=" << grants.size()
            << " request=" << request.quality
            << " cells=" << request.requested_cells.size()
            << " delivery_points=" << delivery.points.size()
            << " bytes=" << delivery.bytes
            << " strategy=" << delivery.strategy << '\n';
  for (const auto& grant : grants) {
    std::cout << "  " << grant.vehicle_id << " " << CellName(grant.anchor)
              << " rank=" << grant.rank << " quality=" << grant.quality
              << " ttl_until=" << grant.expires_frame << '\n';
  }
}

}  // namespace pcs
