#include "utils.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <set>
#include <sstream>

namespace pcs {

double Clamp(double value, double lo, double hi) {
  return std::max(lo, std::min(hi, value));
}

double Distance(double x1, double y1, double x2, double y2) {
  const double dx = x1 - x2;
  const double dy = y1 - y2;
  return std::sqrt(dx * dx + dy * dy);
}

double AngleDifference(double a, double b) {
  double diff = std::fmod(std::fabs(a - b) + kPi, 2.0 * kPi) - kPi;
  return std::fabs(diff);
}

int64_t NowNs() {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

std::string CellName(const CellId& cell) {
  std::ostringstream oss;
  oss << "cell(" << cell.i << "," << cell.j << ")";
  return oss.str();
}

std::string RankQuality(int rank) {
  if (rank == 1 || rank == 2) {
    return "high";
  }
  if (rank == 3) {
    return "low";
  }
  return "meta";
}

std::vector<CellId> MakeWindow(CellId anchor, int radius) {
  std::vector<CellId> cells;
  for (int di = -radius; di <= radius; ++di) {
    for (int dj = -radius; dj <= radius; ++dj) {
      cells.push_back({anchor.i + di, anchor.j + dj});
    }
  }
  return cells;
}

double CellCenterX(CellId cell) {
  return cell.i * kCellSizeMeters;
}

double CellCenterY(CellId cell) {
  return cell.j * kCellSizeMeters;
}

int EstimateBytes(std::size_t point_count) {
  return static_cast<int>(point_count * sizeof(Point3D));
}

std::vector<Point3D> DownsampleEveryNth(const std::vector<Point3D>& points, int nth) {
  if (nth <= 1) {
    return points;
  }
  std::vector<Point3D> sampled;
  sampled.reserve(points.size() / nth + 1);
  for (std::size_t i = 0; i < points.size(); i += static_cast<std::size_t>(nth)) {
    sampled.push_back(points[i]);
  }
  return sampled;
}

double WindowOverlap(const std::vector<CellId>& a, const std::vector<CellId>& b) {
  std::set<CellId> sa(a.begin(), a.end());
  std::set<CellId> sb(b.begin(), b.end());
  int intersection = 0;
  for (const auto& cell : sa) {
    if (sb.count(cell) > 0) {
      ++intersection;
    }
  }
  const int uni = static_cast<int>(sa.size() + sb.size() - intersection);
  return uni == 0 ? 0.0 : static_cast<double>(intersection) / static_cast<double>(uni);
}

}  // namespace pcs
