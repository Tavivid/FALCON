#pragma once

#include <string>
#include <vector>

#include "jsonl_logger.hpp"
#include "types.hpp"

namespace pcs {

class VehicleSubscriberNode {
 public:
  explicit VehicleSubscriberNode(std::string receiver_id);

  ReceiverRequest BuildRequest(int frame_id, CellId center, std::string quality) const;
  void Receive(const Delivery& delivery);

 private:
  std::string receiver_id_;
  JsonlLogger logger_;

  static std::string PadFrame(int frame_id);
  static void SavePcd(const std::string& path, const std::vector<Point3D>& points);
};

}  // namespace pcs
