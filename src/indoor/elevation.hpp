#pragma once

#include "matcher.hpp"
#include <cstdint>

namespace indoor {

// Store only previously observed heights. All thresholds are in metres.
class Elevation {
  struct Cell {
    float height = 0;
    int count = 0;
  };
  std::vector<Cell> floor_{800 * 800};
  double last_z_ = 0, height_ = 0;
  int frames_ = 0;

 public:
  // Flatten small tilt residuals on locally horizontal floors. Keep ramps.
  static Quat level(const Cloud &relative, double sensor_height) {
    Cloud near;
    for (const auto &d : relative) {
      const double r2 = d.head<2>().squaredNorm();
      if (r2 > 0.60 && r2 < 4.40 && std::abs(d.z() + sensor_height) < 0.14)
        near.push_back(d);
    }
    if (near.size() < 100) return Quat::Identity();
    Vec plane = Vec::Zero();
    for (int i = 0; i < 3; ++i) {
      Eigen::Matrix3d h = Eigen::Matrix3d::Zero();
      Vec b = Vec::Zero();
      for (const auto &p : near) {
        const Vec row(p.x(), p.y(), 1);
        h.noalias() += row * row.transpose();
        b += row * p.z();
      }
      if (h.determinant() < 1e-8) return Quat::Identity();
      plane = h.ldlt().solve(b);
      near.erase(std::remove_if(near.begin(), near.end(), [&](const Vec &p) {
        return std::abs(plane.dot(Vec(p.x(), p.y(), 1)) - p.z()) > (i ? 0.017 : 0.045);
      }), near.end());
      if (near.size() < 90) return Quat::Identity();
    }
    if (!plane.allFinite() || std::abs(plane.z() + sensor_height) > 0.055 ||
        plane.head<2>().norm() > 0.038) return Quat::Identity();
    return rotation(Vec(-plane.y(), plane.x(), 0));
  }

  double update(const Cloud &relative, const Vec &position, double raw_z, double sensor_height) {
    const double delta = std::max(-0.02, std::min(0.02, raw_z - last_z_));
    const double prior = frames_ ? height_ + delta : raw_z;
    last_z_ = raw_z;
    std::vector<std::pair<int, double>> observations;
    std::vector<double> estimates;
    for (const auto &p : relative) {
      const double r2 = p.head<2>().squaredNorm();
      if (r2 <= 0.42 || r2 >= 6.25 || p.z() < -sensor_height - 0.22 ||
          p.z() > -sensor_height + 0.29) continue;
      const double x = p.x() + position.x(), y = p.y() + position.y();
      if (std::abs(x) > 39.9 || std::abs(y) > 39.9) continue;
      const int id = (400 + int(std::round(10 * y))) * 800 + 400 + int(std::round(10 * x));
      const Cell &cell = floor_[id];
      observations.emplace_back(id, p.z());
      const double estimate = cell.height - p.z();
      if (cell.count && std::abs(estimate - prior) < 0.07) estimates.push_back(estimate);
    }
    height_ = prior;
    const bool matched = estimates.size() >= 70;
    if (matched) {
      auto median = estimates.begin() + estimates.size() / 2;
      std::nth_element(estimates.begin(), median, estimates.end());
      height_ = *median;
    }
    if (++frames_ <= 5 || matched) {
      for (const auto &obs : observations) {
        auto &cell = floor_[obs.first];
        const double z = obs.second + height_;
        if (cell.count < 12 && (!cell.count || std::abs(z - cell.height) < 0.04)) {
          cell.height += (z - cell.height) / (++cell.count);
        }
      }
    }
    return height_;
  }
};
}  // namespace indoor
