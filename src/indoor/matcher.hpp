#pragma once

#include "motion.hpp"
#include <Eigen/Cholesky>
#include <vector>

namespace indoor {
using Cloud = std::vector<Vec>;

class Matcher {
  struct Cell {
    double x = 0, y = 0;
    int count = 0;
  };
  static constexpr int width = 1024;
  std::vector<Cell> cells_{static_cast<size_t>(width * width)};
  bool seeded_ = false;

  static int index(double x, double y) {
    if (!(std::abs(x) < 40 && std::abs(y) < 40)) return -1;
    return int(12.5 * y + width / 2) * width + int(12.5 * x + width / 2);
  }

  // Fit a local line to occupied cell centroids. Reject corners and
  // isotropic neighborhoods using the covariance eigenvalue gap.
  bool normal(double x, double y, double &nx, double &ny, double &residual) const {
    const int center = index(x, y);
    if (center < 0) return false;
    double a = 0, b = 0, xx = 0, xy = 0, yy = 0;
    int n = 0;
    for (int i = -2; i <= 2; ++i) {
      for (int j = -2; j <= 2; ++j) {
        const Cell &cell = cells_[center + i * width + j];
        if (!cell.count) continue;
        const double dx = cell.x - x, dy = cell.y - y;
        if (dx * dx + dy * dy > 0.034) continue;
        a += dx;
        b += dy;
        xx += dx * dx;
        xy += dx * dy;
        yy += dy * dy;
        ++n;
      }
    }
    if (n < 3) return false;
    a /= n;
    b /= n;
    xx = xx / n - a * a;
    xy = xy / n - a * b;
    yy = yy / n - b * b;
    const double gap = std::hypot(xx - yy, 2 * xy);
    if (gap < 0.002 || gap < 0.83 * (xx + yy)) return false;
    const double angle = 0.5 * std::atan2(2 * xy, xx - yy);
    nx = -std::sin(angle);
    ny = std::cos(angle);
    residual = a * nx + b * ny;
    return std::abs(residual) <= 0.11;
  }

 public:
  // Input points are relative to the IMU but oriented in the raw world.
  // state = [world x, world y, yaw correction relative to this scan].
  int align(const Cloud &points, Vec &state, bool insert) {
    const Vec prior = state;
    const size_t stride = std::max<size_t>(1, points.size() / 1600);
    int matches = 0;
    for (int iter = 0; iter < 5 && seeded_; ++iter) {
      const double c = std::cos(state.z()), s = std::sin(state.z());
      Eigen::Matrix3d h = Vec(380, 380, 26000).asDiagonal();
      Vec b = h * (prior - state);
      matches = 0;
      for (size_t i = 0; i < points.size(); i += stride) {
        const Vec &p = points[i];
        const double u = c * p.x() - s * p.y(), v = s * p.x() + c * p.y();
        double nx, ny, r;
        if (!normal(state.x() + u, state.y() + v, nx, ny, r)) continue;
        const Vec j(nx, ny, ny * u - nx * v);
        const double weight = 1.0 / (1 + 800 * r * r);
        b.noalias() += weight * r * j;
        h.noalias() += weight * j * j.transpose();
        ++matches;
      }
      if (matches < 35) {
        state = prior;
        return matches;
      }
      const Vec step = h.ldlt().solve(b);
      state += step;
      if (step.squaredNorm() < 1e-8) break;
    }
    if (!state.allFinite() || (state - prior).head<2>().norm() > 0.10 ||
        std::abs(state.z() - prior.z()) > 0.035) {
      state = prior;
      return 0;
    }
    if ((!seeded_ || insert) && points.size() >= 35) {
      const double c = std::cos(state.z()), s = std::sin(state.z());
      for (size_t i = 0; i < points.size(); i += stride) {
        const auto &p = points[i];
        const double x = state.x() + c * p.x() - s * p.y();
        const double y = state.y() + s * p.x() + c * p.y();
        const int id = index(x, y);
        if (id < 0) continue;
        Cell &cell = cells_[id];
        if (cell.count >= 80) continue;
        ++cell.count;
        cell.x += (x - cell.x) / cell.count;
        cell.y += (y - cell.y) / cell.count;
        seeded_ = true;
      }
    }
    return matches;
  }
};
}  // namespace indoor
