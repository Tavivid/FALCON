#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "pointcloud_sharing_ros2/protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

namespace {

struct CloudFragment {
  int frame = 0;
  std::string vehicle_id;
  int rank = 0;
  std::string quality;
  pcs_ros2::CellId anchor;
  std::vector<pcs_ros2::CellId> cells;
  std::vector<pcs_ros2::Point3D> points;
};

class CoordinatorBrokerRos2 : public rclcpp::Node {
 public:
  CoordinatorBrokerRos2() : Node("coordinator_broker_ros2") {
    vehicle_ids_ = declare_parameter<std::vector<std::string>>(
        "vehicle_ids", std::vector<std::string>{"vehicle_A", "vehicle_B", "vehicle_C", "vehicle_D"});
    const int period_ms = declare_parameter<int>("period_ms", 100);

    const auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(3)).best_effort();

    status_sub_ = create_subscription<std_msgs::msg::String>(
        "/v2x/status", reliable_qos, [this](const std_msgs::msg::String& msg) {
          const pcs_ros2::Status status = pcs_ros2::ParseStatus(msg.data);
          statuses_[status.vehicle_id] = status;
        });

    region_sub_ = create_subscription<std_msgs::msg::String>(
        "/v2x/region_meta", reliable_qos, [this](const std_msgs::msg::String& msg) {
          const pcs_ros2::Region region = pcs_ros2::ParseRegion(msg.data);
          auto& regions = regions_[region.vehicle_id];
          if (!regions.empty() && regions.front().frame != region.frame) {
            regions.clear();
          }
          regions.push_back(region);
        });

    request_sub_ = create_subscription<std_msgs::msg::String>(
        "/v2x/request", reliable_qos, [this](const std_msgs::msg::String& msg) {
          ServeRequest(pcs_ros2::ParseRequest(msg.data));
        });

    shared_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/v2x/shared/pointcloud", cloud_qos);

    for (const auto& vehicle_id : vehicle_ids_) {
      grant_pubs_[vehicle_id] = create_publisher<std_msgs::msg::String>(
          "/v2x/coordinator/window_grant/" + vehicle_id, reliable_qos);

      high_cloud_subs_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
          "/v2x/raw/" + vehicle_id + "/high/pointcloud",
          cloud_qos,
          [this](const sensor_msgs::msg::PointCloud2& msg) { ReceiveCloud(msg); }));

      low_cloud_subs_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
          "/v2x/raw/" + vehicle_id + "/low/pointcloud",
          cloud_qos,
          [this](const sensor_msgs::msg::PointCloud2& msg) { ReceiveCloud(msg); }));
    }

    timer_ = create_wall_timer(std::chrono::milliseconds(period_ms), [this]() { ComputeAndPublishGrants(); });
  }

 private:
  std::vector<std::string> vehicle_ids_;
  int latest_grant_frame_ = 0;

  std::map<std::string, pcs_ros2::Status> statuses_;
  std::map<std::string, std::vector<pcs_ros2::Region>> regions_;
  std::map<std::string, pcs_ros2::CellId> previous_anchor_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> grant_pubs_;
  std::map<int, std::vector<CloudFragment>> frame_store_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr region_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> high_cloud_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> low_cloud_subs_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr shared_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  void ComputeAndPublishGrants() {
    struct Candidate {
      std::string vehicle_id;
      pcs_ros2::CellId anchor;
      double score = 0.0;
    };

    std::vector<Candidate> best_candidates;
    for (const auto& [vehicle_id, status] : statuses_) {
      auto region_it = regions_.find(vehicle_id);
      if (region_it == regions_.end() || region_it->second.empty()) {
        continue;
      }

      Candidate best;
      bool found = false;
      for (const auto& region : region_it->second) {
        const double point_score = pcs_ros2::Clamp(region.points / 70.0, 0.0, 1.0);
        const double distance_score = pcs_ros2::Clamp(1.0 / (1.0 + region.distance / 15.0), 0.0, 1.0);
        const double angle_score = pcs_ros2::Clamp(1.0 - region.view_angle / pcs_ros2::kPi, 0.0, 1.0);
        const double q = 0.5 * point_score + 0.3 * distance_score + 0.2 * angle_score;

        const double predicted_x = status.x + std::cos(status.heading) * status.velocity * 0.3;
        const double predicted_y = status.y + std::sin(status.heading) * status.velocity * 0.3;
        const double p = 1.0 / (1.0 + pcs_ros2::Distance(
            predicted_x, predicted_y, pcs_ros2::CellCenterX(region.cell), pcs_ros2::CellCenterY(region.cell)) / 9.0);
        const double c = pcs_ros2::Clamp(status.success * 1.15 - status.latency_ms / 120.0 -
                                             status.loss * 0.8 - status.queue * 0.06,
                                         0.0,
                                         1.2);
        double h = 0.5;
        auto prev_it = previous_anchor_.find(vehicle_id);
        if (prev_it != previous_anchor_.end()) {
          h = 1.0 / (1.0 + pcs_ros2::Distance(region.cell.i, region.cell.j, prev_it->second.i, prev_it->second.j));
        }
        const double cost = pcs_ros2::Clamp(region.bytes / 3200.0, 0.05, 1.0);
        const double score = 0.35 * q + 0.25 * p + 0.20 * c + 0.10 * h - 0.10 * cost;
        if (!found || score > best.score) {
          best = {vehicle_id, region.cell, score};
          found = true;
        }
      }
      if (found) {
        best_candidates.push_back(best);
      }
    }

    std::map<pcs_ros2::CellId, std::vector<Candidate>> groups;
    for (const auto& candidate : best_candidates) {
      pcs_ros2::CellId group_anchor = candidate.anchor;
      for (const auto& [anchor, existing] : groups) {
        (void)existing;
        if (pcs_ros2::Distance(candidate.anchor.i, candidate.anchor.j, anchor.i, anchor.j) <= 2.0) {
          group_anchor = anchor;
          break;
        }
      }
      groups[group_anchor].push_back({candidate.vehicle_id, group_anchor, candidate.score});
    }

    latest_grant_frame_ = 0;
    for (const auto& [_, status] : statuses_) {
      latest_grant_frame_ = std::max(latest_grant_frame_, status.frame);
    }

    for (auto& [anchor, candidates] : groups) {
      std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {
        return a.score > b.score;
      });

      for (std::size_t index = 0; index < candidates.size(); ++index) {
        const int rank = static_cast<int>(index + 1);
        pcs_ros2::Grant grant;
        grant.vehicle_id = candidates[index].vehicle_id;
        grant.frame = latest_grant_frame_;
        grant.expires = latest_grant_frame_ + pcs_ros2::kGrantTtlFrames;
        grant.anchor = anchor;
        grant.rank = rank;
        grant.quality = pcs_ros2::QualityForRank(rank);
        previous_anchor_[grant.vehicle_id] = anchor;

        auto pub_it = grant_pubs_.find(grant.vehicle_id);
        if (pub_it != grant_pubs_.end()) {
          std_msgs::msg::String msg;
          msg.data = pcs_ros2::PackGrant(grant);
          pub_it->second->publish(msg);
        }
      }
    }
  }

  void ReceiveCloud(const sensor_msgs::msg::PointCloud2& msg) {
    const auto kv = pcs_ros2::ParseKv(msg.header.frame_id);
    if (kv.count("vehicle") == 0 || kv.count("frame") == 0 || kv.count("rank") == 0 || kv.count("anchor") == 0) {
      return;
    }

    CloudFragment fragment;
    fragment.vehicle_id = kv.at("vehicle");
    fragment.frame = std::stoi(kv.at("frame"));
    fragment.rank = std::stoi(kv.at("rank"));
    fragment.quality = kv.count("quality") > 0 ? kv.at("quality") : "high";
    fragment.anchor = pcs_ros2::ParseCell(kv.at("anchor"));
    fragment.cells = pcs_ros2::MakeWindow(fragment.anchor);
    fragment.points = pcs_ros2::ReadPointCloud2(msg);

    frame_store_[fragment.frame].push_back(std::move(fragment));
    while (frame_store_.size() > 5) {
      frame_store_.erase(frame_store_.begin());
    }
  }

  void ServeRequest(const pcs_ros2::Request& request) {
    const std::vector<pcs_ros2::CellId> request_window = pcs_ros2::MakeWindow(request.center, request.radius);
    const std::set<pcs_ros2::CellId> requested_cells(request_window.begin(), request_window.end());

    std::vector<CloudFragment> matching;
    for (const auto& [frame, fragments] : frame_store_) {
      if (frame > request.frame) {
        continue;
      }
      for (const auto& fragment : fragments) {
        const bool intersects = std::any_of(fragment.cells.begin(), fragment.cells.end(), [&](const pcs_ros2::CellId& cell) {
          return requested_cells.count(cell) > 0;
        });
        if (intersects) {
          matching.push_back(fragment);
        }
      }
    }

    std::sort(matching.begin(), matching.end(), [](const CloudFragment& a, const CloudFragment& b) {
      return a.rank < b.rank;
    });

    std::vector<pcs_ros2::Point3D> merged;
    for (const auto& fragment : matching) {
      if (request.quality == "high" && fragment.rank > 2) {
        continue;
      }
      if (request.quality == "medium" && fragment.rank > 2) {
        continue;
      }
      if (request.quality == "high" && !merged.empty()) {
        break;
      }
      merged.insert(merged.end(), fragment.points.begin(), fragment.points.end());
    }

    if (request.quality == "medium") {
      merged = pcs_ros2::DownsampleEveryNth(merged, 2);
    } else if (request.quality == "low" || request.radius > 1) {
      merged = pcs_ros2::DownsampleEveryNth(merged, 3);
    }

    const std::string frame_id = "receiver=" + request.receiver_id +
                                 ";frame=" + std::to_string(request.frame) +
                                 ";quality=" + request.quality;
    shared_pub_->publish(pcs_ros2::MakePointCloud2(merged, frame_id, now()));
  }
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CoordinatorBrokerRos2>());
  rclcpp::shutdown();
  return 0;
}
