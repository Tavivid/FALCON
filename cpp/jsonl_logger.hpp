#pragma once

#include <fstream>
#include <string>

namespace pcs {

class JsonlLogger {
 public:
  explicit JsonlLogger(const std::string& node_name);

  void Write(const std::string& json);
  const std::string& path() const;

 private:
  std::string path_;
  std::ofstream out_;
};

}  // namespace pcs
