#pragma once

#include <map>
#include <string>
#include <vector>

#include "jsonl_logger.hpp"
#include "types.hpp"

namespace pcs {

class PointCloudBrokerNode {
 public:
  PointCloudBrokerNode();

  void Receive(const BrokerPointCloud& cloud);
  Delivery ServeRequest(const ReceiverRequest& request);

 private:
  JsonlLogger logger_;
  std::map<int, std::vector<BrokerPointCloud>> frame_store_;

  std::vector<BrokerPointCloud> FindMatchingFragments(const ReceiverRequest& request) const;
  std::vector<BrokerPointCloud> SelectByQuality(const std::string& quality,
                                                const std::vector<BrokerPointCloud>& matching) const;
  std::string BuildStrategy(const std::string& quality, const std::vector<BrokerPointCloud>& selected) const;
  std::vector<Point3D> ApplyBrokerDensityControl(const ReceiverRequest& request,
                                                 const std::vector<Point3D>& points) const;
};

}  // namespace pcs
