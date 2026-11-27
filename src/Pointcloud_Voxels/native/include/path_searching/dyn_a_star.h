#pragma once

// Grid-aligned guide-search adapter implementing EGO's AStar interface.
// Used only to construct rebound directions; its polyline is never returned
// as an EGO trajectory. All allocations are bounded by the snapshot map.
#include <plan_env/grid_map.h>
#include <chrono>
#include <limits>
#include <queue>

class AStar {
 public:
  using Ptr = std::shared_ptr<AStar>;
  explicit AStar(GridMap::Ptr map) : map_(std::move(map)) {}
  bool AstarSearch(double, Eigen::Vector3d start, Eigen::Vector3d goal) {
    path_.clear();
    if (map_->getInflateOccupancy(start) || map_->getInflateOccupancy(goal)) return false;
    const auto si = map_->index(start), gi = map_->index(goal);
    const int sid = map_->address(si), gid = map_->address(gi);
    std::vector<double> cost(map_->occupied.size(), std::numeric_limits<double>::infinity());
    std::vector<int> parent(cost.size(), -1);
    struct Entry { double f, g; int id; };
    auto compare = [](const Entry &a, const Entry &b) { return a.f > b.f; };
    std::priority_queue<Entry, std::vector<Entry>, decltype(compare)> open(compare);
    cost[sid] = 0;
    open.push({(si - gi).cast<double>().norm(), 0.0, sid});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
    int iterations = 0;
    while (!open.empty()) {
      const auto item = open.top();
      open.pop();
      if (item.g != cost[item.id]) continue;
      if (item.id == gid) {
        for (int id = gid; id != -1; id = parent[id])
          path_.push_back(map_->center(map_->fromAddress(id)));
        std::reverse(path_.begin(), path_.end());
        // Include exact segment endpoints for the optimizer's intersections.
        path_.insert(path_.begin(), start);
        path_.push_back(goal);
        return true;
      }
      if (++iterations % 256 == 0 && std::chrono::steady_clock::now() > deadline) return false;
      const auto current = map_->fromAddress(item.id);
      for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
          for (int z = -1; z <= 1; ++z) {
            if (x == 0 && y == 0 && z == 0) continue;
            const Eigen::Vector3i next = current + Eigen::Vector3i(x, y, z);
            if (map_->blocked(next)) continue;
            // Conservative diagonal traversal: never cut an occupied corner.
            const Eigen::Vector3d a = map_->center(current), b = map_->center(next);
            if (!map_->boxClear(a.cwiseMin(b), a.cwiseMax(b))) continue;
            const int id = map_->address(next);
            const double g = item.g + std::sqrt(x*x + y*y + z*z);
            if (g >= cost[id]) continue;
            cost[id] = g;
            parent[id] = item.id;
            open.push({g + (next - gi).cast<double>().norm(), g, id});
          }
    }
    return false;
  }
  std::vector<Eigen::Vector3d> getPath() const { return path_; }

 private:
  GridMap::Ptr map_;
  std::vector<Eigen::Vector3d> path_;
};
