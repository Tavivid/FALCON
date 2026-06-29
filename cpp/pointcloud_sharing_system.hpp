#pragma once

#include <vector>

#include "coordinator_node.hpp"
#include "pointcloud_broker_node.hpp"
#include "vehicle_publisher_node.hpp"
#include "vehicle_subscriber_node.hpp"

namespace pcs {

class PointCloudSharingSystem {
 public:
  PointCloudSharingSystem();

  void Run(int frames);

 private:
  std::vector<VehiclePublisherNode> vehicles_;
  CoordinatorNode coordinator_;
  PointCloudBrokerNode broker_;
  VehicleSubscriberNode subscriber_{"receiver_1"};

  void PrintFrameSummary(int frame,
                         const std::vector<WindowGrant>& grants,
                         const ReceiverRequest& request,
                         const Delivery& delivery) const;
};

}  // namespace pcs
