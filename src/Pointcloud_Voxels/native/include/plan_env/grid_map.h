#pragma once

// Snapshot occupancy adapter for the upstream EGO optimizer. No ROS 1 map,
// odometry, ray casting or fabricated world frame is used here.
#include <Eigen/Eigen>
#include <algorithm>
#include <cstdint>
#include <memory>
#include <vector>

class GridMap {
 public:
  using Ptr = std::shared_ptr<GridMap>;
  Eigen::Vector3d lower;
  Eigen::Vector3i dims;
  double resolution;
  std::vector<uint8_t> occupied;

  double getResolution() const { return resolution; }
  bool inside(const Eigen::Vector3i &i) const {
    return (i.array() >= 0).all() && (i.array() < dims.array()).all();
  }
  int address(const Eigen::Vector3i &i) const {
    return (i.x() * dims.y() + i.y()) * dims.z() + i.z();
  }
  Eigen::Vector3i index(const Eigen::Vector3d &p) const {
    return ((p - lower) / resolution).array().floor().cast<int>();
  }
  Eigen::Vector3i fromAddress(int a) const {
    return {a / (dims.y() * dims.z()), (a / dims.z()) % dims.y(), a % dims.z()};
  }
  Eigen::Vector3d center(const Eigen::Vector3i &i) const {
    return lower + (i.cast<double>().array() + 0.5).matrix() * resolution;
  }
  bool blocked(const Eigen::Vector3i &i) const {
    return !inside(i) || occupied[address(i)];
  }
  int getInflateOccupancy(const Eigen::Vector3d &p) const {
    if (!p.allFinite()) return 1;
    const Eigen::Vector3d relative = (p - lower) / resolution;
    if ((relative.array() < 0).any() || (relative.array() >= dims.cast<double>().array()).any()) return 1;
    return blocked(index(p));
  }
  bool boxClear(const Eigen::Vector3d &lo, const Eigen::Vector3d &hi) const {
    if (getInflateOccupancy(lo) || getInflateOccupancy(hi)) return false;
    auto a = index(lo), b = index(hi);
    for (int x = a.x(); x <= b.x(); ++x)
      for (int y = a.y(); y <= b.y(); ++y)
        for (int z = a.z(); z <= b.z(); ++z)
          if (blocked({x, y, z})) return false;
    return true;
  }
};
