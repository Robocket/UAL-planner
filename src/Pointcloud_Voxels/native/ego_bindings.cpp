#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <bspline_opt/bspline_optimizer.h>
#include <array>
#include <stdexcept>

namespace py = pybind11;
using ego_planner::BsplineOptimizer;
using ego_planner::UniformBspline;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Bezier = std::array<Vector3d, 4>;

// Convex-hull subdivision checks every cubic span, including the final third.
// At the depth limit we reject an unresolved hull instead of assuming it free.
bool clearBezier(const GridMap &map, const Bezier &b, int depth = 0) {
  Vector3d lo = b[0], hi = b[0];
  for (const auto &p : b) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
  if (map.boxClear(lo, hi)) return true;
  if (map.getInflateOccupancy(b[0]) || map.getInflateOccupancy(b[3]) || depth >= 12) return false;
  const Vector3d a = (b[0]+b[1])/2, c = (b[1]+b[2])/2, d = (b[2]+b[3])/2;
  const Vector3d e = (a+c)/2, f = (c+d)/2, m = (e+f)/2;
  return clearBezier(map, {b[0], a, e, m}, depth+1) &&
         clearBezier(map, {m, f, d, b[3]}, depth+1);
}

py::object optimize(py::array_t<bool, py::array::c_style | py::array::forcecast> occupancy,
                    const Vector3d &lower, double resolution,
                    const Vector3d &start, const Vector3d &goal,
                    double max_velocity, double max_acceleration,
                    double control_point_distance, double clearance, double sample_period) {
  auto raw = occupancy.request();
  if (raw.ndim != 3 || raw.size < 1 || raw.size > 2000000 || !lower.allFinite() ||
      !start.allFinite() || !goal.allFinite()) throw std::invalid_argument("invalid EGO map or endpoints");
  for (double v : {resolution, max_velocity, max_acceleration, control_point_distance, clearance, sample_period})
    if (!std::isfinite(v) || v <= 0) throw std::invalid_argument("EGO parameters must be finite and positive");
  auto map = std::make_shared<GridMap>();
  map->lower = lower;
  map->resolution = resolution;
  for (int i = 0; i < 3; ++i) map->dims[i] = static_cast<int>(raw.shape[i]);
  const auto *data = static_cast<const bool *>(raw.ptr);
  map->occupied.assign(data, data + raw.size);
  if (map->getInflateOccupancy(start) || map->getInflateOccupancy(goal)) return py::none();

  const double distance = (goal-start).norm();
  const double requested_segments = std::ceil(distance / control_point_distance);
  if (!std::isfinite(requested_segments) || requested_segments > 250)
    throw std::invalid_argument("EGO trajectory exceeds 250 control-point intervals");
  const int segments = std::max(6, static_cast<int>(requested_segments));
  MatrixXd controls(3, segments + 5);
  // Triplicate endpoints enforce exact positions and zero start/end v and a.
  for (int i = 0; i < controls.cols(); ++i) {
    double u = std::clamp((i - 2.0) / segments, 0.0, 1.0);
    controls.col(i) = start + u * (goal-start);
  }
  double interval = std::max(control_point_distance / max_velocity * 1.5, 0.1);
  const double initial_duration = (controls.cols()-3) * interval;
  const double initial_samples = initial_duration / sample_period;
  if (!std::isfinite(initial_duration) || initial_duration > 2147483647.0 ||
      !std::isfinite(initial_samples) || initial_samples > 20000)
    throw std::invalid_argument("EGO initial duration exceeds the output sample budget");
  if (distance > 1e-9) {
    BsplineOptimizer optimizer;
    optimizer.setParam(max_velocity, max_acceleration, clearance);
    optimizer.setEnvironment(map);
    optimizer.a_star_ = std::make_shared<AStar>(map);
    optimizer.initControlPoints(controls, true);
    if (!optimizer.BsplineOptimizeTrajRebound(controls, interval)) return py::none();
  }
  if (!controls.allFinite()) return py::none();
  for (int i = 0; i + 3 < controls.cols(); ++i) {
    const Vector3d a = controls.col(i), b = controls.col(i+1), c = controls.col(i+2), d = controls.col(i+3);
    if (!clearBezier(*map, {(a+4*b+c)/6, (2*b+c)/3, (b+2*c)/3, (b+4*c+d)/6})) return py::none();
  }

  // Uniform time dilation preserves the collision-checked curve. Derivative
  // control hulls bound Euclidean speed and acceleration for the whole spline.
  double speed_bound = 0.0, acceleration_bound = 0.0;
  for (int i = 0; i+1 < controls.cols(); ++i)
    speed_bound = std::max(speed_bound, (controls.col(i+1)-controls.col(i)).norm()/interval);
  for (int i = 0; i+2 < controls.cols(); ++i)
    acceleration_bound = std::max(acceleration_bound,
      (controls.col(i+2)-2*controls.col(i+1)+controls.col(i)).norm()/(interval*interval));
  interval *= std::max({1.0, speed_bound/max_velocity, std::sqrt(acceleration_bound/max_acceleration)}) * 1.001;
  UniformBspline position(controls, 3, interval);
  auto velocity = position.getDerivative(), acceleration = velocity.getDerivative();
  const double duration = position.getTimeSum();
  const double requested_samples = std::ceil(duration/sample_period);
  if (!std::isfinite(duration) || duration > 2147483647.0 ||
      !std::isfinite(requested_samples) || requested_samples > 20000)
    throw std::invalid_argument("EGO trajectory exceeds 20000 samples");
  const int count = std::max(1, static_cast<int>(requested_samples)) + 1;
  MatrixXd points(count, 3), velocities(count, 3), accelerations(count, 3);
  Eigen::VectorXd times = Eigen::VectorXd::LinSpaced(count, 0.0, duration);
  for (int i = 0; i < count; ++i) {
    points.row(i) = position.evaluateDeBoorT(times[i]).transpose();
    velocities.row(i) = velocity.evaluateDeBoorT(times[i]).transpose();
    accelerations.row(i) = acceleration.evaluateDeBoorT(times[i]).transpose();
  }
  py::dict result;
  result["waypoints"] = points;
  result["velocities"] = velocities;
  result["accelerations"] = accelerations;
  result["time_from_start"] = times;
  result["control_points"] = controls.transpose().eval();
  result["knot_interval"] = interval;
  return std::move(result);
}

PYBIND11_MODULE(_ego_native, m) {
  m.doc() = "EGO-Planner rebound optimization on a bounded LiDAR snapshot";
  m.attr("upstream_commit") = "bfda51284c8c1b476043255a8145ef925a3778a5";
  m.def("optimize", &optimize);
}
