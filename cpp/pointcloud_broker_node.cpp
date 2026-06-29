#include "pointcloud_broker_node.hpp"

#include <algorithm>
#include <set>
#include <string>

#include "utils.hpp"

namespace pcs {

PointCloudBrokerNode::PointCloudBrokerNode() : logger_("broker") {}

void PointCloudBrokerNode::Receive(const BrokerPointCloud& cloud) {
  frame_store_[cloud.frame_id].push_back(cloud);
  while (frame_store_.size() > kFrameRetention) {
    frame_store_.erase(frame_store_.begin());
  }

  logger_.Write("{\"event\":\"receive_pointcloud\",\"frame_id\":" + std::to_string(cloud.frame_id) +
                ",\"vehicle_id\":\"" + cloud.source_vehicle_id + "\",\"rank\":" +
                std::to_string(cloud.rank) + ",\"quality\":\"" + cloud.quality +
                "\",\"points\":" + std::to_string(cloud.points.size()) + ",\"bytes\":" +
                std::to_string(EstimateBytes(cloud.points.size())) + "}");
}

Delivery PointCloudBrokerNode::ServeRequest(const ReceiverRequest& request) {
  const int64_t processing_start_ns = NowNs();
  std::vector<BrokerPointCloud> matching = FindMatchingFragments(request);
  std::sort(matching.begin(), matching.end(), [](const BrokerPointCloud& a, const BrokerPointCloud& b) {
    return a.rank < b.rank;
  });

  std::vector<BrokerPointCloud> selected = SelectByQuality(request.quality, matching);
  std::vector<Point3D> merged;
  for (const auto& fragment : selected) {
    merged.insert(merged.end(), fragment.points.begin(), fragment.points.end());
  }

  Delivery delivery;
  delivery.receiver_id = request.receiver_id;
  delivery.frame_id = request.frame_id;
  delivery.strategy = BuildStrategy(request.quality, selected);
  delivery.source_fragments = static_cast<int>(selected.size());
  delivery.points = ApplyBrokerDensityControl(request, merged);
  delivery.bytes = EstimateBytes(delivery.points.size());

  const int64_t processing_end_ns = NowNs();
  logger_.Write("{\"event\":\"deliver_pointcloud\",\"frame_id\":" + std::to_string(request.frame_id) +
                ",\"receiver_id\":\"" + request.receiver_id + "\",\"quality\":\"" + request.quality +
                "\",\"fragments\":" + std::to_string(delivery.source_fragments) +
                ",\"points\":" + std::to_string(delivery.points.size()) + ",\"bytes\":" +
                std::to_string(delivery.bytes) + ",\"processing_ns\":" +
                std::to_string(processing_end_ns - processing_start_ns) + "}");
  return delivery;
}

std::vector<BrokerPointCloud> PointCloudBrokerNode::FindMatchingFragments(const ReceiverRequest& request) const {
  std::set<CellId> requested(request.requested_cells.begin(), request.requested_cells.end());
  std::vector<BrokerPointCloud> matches;
  for (const auto& [frame_id, fragments] : frame_store_) {
    if (frame_id > request.frame_id) {
      continue;
    }
    for (const auto& fragment : fragments) {
      const bool intersects = std::any_of(fragment.cells.begin(), fragment.cells.end(), [&](const CellId& cell) {
        return requested.count(cell) > 0;
      });
      if (intersects) {
        matches.push_back(fragment);
      }
    }
  }
  return matches;
}

std::vector<BrokerPointCloud> PointCloudBrokerNode::SelectByQuality(
    const std::string& quality,
    const std::vector<BrokerPointCloud>& matching) const {
  std::vector<BrokerPointCloud> selected;
  if (quality == "high") {
    auto rank1 = std::find_if(matching.begin(), matching.end(), [](const BrokerPointCloud& cloud) {
      return cloud.rank == 1;
    });
    if (rank1 != matching.end()) {
      selected.push_back(*rank1);
      return selected;
    }
    auto rank2 = std::find_if(matching.begin(), matching.end(), [](const BrokerPointCloud& cloud) {
      return cloud.rank == 2;
    });
    if (rank2 != matching.end()) {
      selected.push_back(*rank2);
    }
    return selected;
  }

  for (const auto& cloud : matching) {
    if (quality == "medium" && cloud.rank <= 2) {
      selected.push_back(cloud);
    } else if (quality == "low" && cloud.rank <= 3) {
      selected.push_back(cloud);
    }
  }
  return selected;
}

std::string PointCloudBrokerNode::BuildStrategy(const std::string& quality,
                                                const std::vector<BrokerPointCloud>& selected) const {
  if (selected.empty()) {
    return "no-data";
  }
  if (quality == "high") {
    return selected.front().rank == 1 ? "rank-1-high" : "rank-2-high-fallback";
  }
  if (quality == "medium") {
    return "rank-1-2-merge";
  }
  return "wide-area-downsample";
}

std::vector<Point3D> PointCloudBrokerNode::ApplyBrokerDensityControl(
    const ReceiverRequest& request,
    const std::vector<Point3D>& points) const {
  if (points.empty()) {
    return points;
  }
  int nth = 1;
  if (request.quality == "low" || request.requested_cells.size() > 9) {
    nth = 3;
  } else if (request.quality == "medium") {
    nth = 2;
  }
  std::vector<Point3D> sampled = DownsampleEveryNth(points, nth);
  while (EstimateBytes(sampled.size()) > request.max_bytes && sampled.size() > 1) {
    sampled = DownsampleEveryNth(sampled, 2);
  }
  return sampled;
}

}  // namespace pcs
