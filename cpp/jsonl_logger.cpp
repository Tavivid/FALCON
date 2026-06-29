#include "jsonl_logger.hpp"

#include <filesystem>

namespace pcs {

JsonlLogger::JsonlLogger(const std::string& node_name) {
  std::filesystem::create_directories("logs/" + node_name);
  path_ = "logs/" + node_name + "/simulation.jsonl";
  out_.open(path_, std::ios::out | std::ios::trunc);
}

void JsonlLogger::Write(const std::string& json) {
  if (out_) {
    out_ << json << '\n';
  }
}

const std::string& JsonlLogger::path() const {
  return path_;
}

}  // namespace pcs
