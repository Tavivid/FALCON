#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "types.hpp"

namespace pcs {

constexpr double kPi = 3.14159265358979323846;
constexpr double kCellSizeMeters = 3.0;
constexpr double kGroupOverlapThreshold = 0.20;
constexpr int kWindowRadius = 1;
constexpr int kFrameRetention = 5;
constexpr int kGrantTtlFrames = 3;

double Clamp(double value, double lo, double hi);
double Distance(double x1, double y1, double x2, double y2);
double AngleDifference(double a, double b);
int64_t NowNs();

std::string CellName(const CellId& cell);
std::string RankQuality(int rank);
std::vector<CellId> MakeWindow(CellId anchor, int radius = kWindowRadius);
double CellCenterX(CellId cell);
double CellCenterY(CellId cell);
int EstimateBytes(std::size_t point_count);
std::vector<Point3D> DownsampleEveryNth(const std::vector<Point3D>& points, int nth);
double WindowOverlap(const std::vector<CellId>& a, const std::vector<CellId>& b);

}  // namespace pcs
