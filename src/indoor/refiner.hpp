#pragma once

#include "elevation.hpp"

namespace indoor {

struct Options {
  bool imu_prior = false;
  bool ground = false;
  double sensor_height = 0.41;
};

class Refiner {
  Options options_;
  Motion motion_;
  Matcher matcher_;
  Elevation elevation_;
  State last_, raw_;
  int frames_ = 0;

 public:
  explicit Refiner(Options options) : options_(options) {}

  bool imu(const Sample &s) { return motion_.push(s); }
  bool prediction(State &s) const { return motion_.prediction(s); }

  // The caller pairs raw pose and world cloud by exact scan-end stamp.
  // Apply the same rigid correction to both. No feedback into the upstream EKF.
  int correct(const State &raw, Cloud &points, State &out) {
    if (frames_ && raw.stamp <= raw_.stamp) return -1;
    for (auto &p : points) p -= raw.p;
    const Quat tilt = options_.ground ? Elevation::level(points, options_.sensor_height)
                                      : Quat::Identity();
    Cloud walls;
    for (auto &p : points) {
      p = tilt * p;
      const double d2 = p.head<2>().squaredNorm();
      if (p.z() > 0.025 && p.z() < 1.2 && d2 > 0.12 && d2 < 144)
        walls.push_back(p);
    }

    State propagated;
    bool use_imu = frames_ && options_.imu_prior && motion_.at(raw.stamp, propagated);
    const double dt = seconds(raw.stamp - raw_.stamp);
    out = raw;
    double angle = 0;
    if (frames_) {
      Vec delta = raw.p - raw_.p;
      if (use_imu) {
        // A moving start, tilt error or accelerometer bias can make integration
        // inconsistent even with perfect timestamps. Trust a plausible lidar
        // increment when the two disagree. A gross lidar jump is handled
        // separately so it cannot pull the local map across a doorway.
        const Vec imu_delta = propagated.p - last_.p;
        const double limit = 1.5 * dt;
        use_imu = imu_delta.head<2>().norm() < limit &&
                  ((imu_delta - delta).head<2>().norm() < 0.12 * dt ||
                   delta.head<2>().norm() > limit);
      }
      if (use_imu) {
        delta = planar_prior(delta, propagated.p - last_.p);
        angle = yaw(propagated.q) - yaw(tilt * raw.q);
      } else {
        angle = yaw(last_.q) - yaw(raw_.q);
      }
      out.p = last_.p + delta;
    }
    Vec state(out.p.x(), out.p.y(), std::atan2(std::sin(angle), std::cos(angle)));
    const int matches = matcher_.align(walls, state, frames_ % 3 == 0);
    if (use_imu && matches < 35 &&
        (raw.p - raw_.p).head<2>().norm() <= 1.5 * dt) {
      // Do not repeatedly integrate an unverified prior through a featureless
      // passage. Preserve accumulated correction while following raw motion.
      state.head<2>() = (last_.p + raw.p - raw_.p).head<2>();
      state.z() = yaw(last_.q) - yaw(raw_.q);
    }
    out.p.head<2>() = state.head<2>();
    const Quat heading = rotation(Vec(0, 0, state.z()));
    out.q = (heading * tilt * raw.q).normalized();
    for (auto &p : points) p = heading * p;
    if (options_.ground)
      out.p.z() = elevation_.update(points, out.p, raw.p.z(), options_.sensor_height);
    for (auto &p : points) p += out.p;

    if (frames_ && dt >= 0.05 && dt <= 0.25) {
      out.v = ((out.p - last_.p) / dt).cwiseMin(0.85).cwiseMax(-0.85);
      if (use_imu && matches >= 35) {
        // Reset velocity towards measured scan motion on every correction.
        // Weak matches always discard the open-loop velocity.
        const Vec residual = (out.p - propagated.p) / dt;
        out.v.head<2>() = (propagated.v + 0.45 * residual).head<2>()
                              .cwiseMin(0.85).cwiseMax(-0.85);
      }
    }
    motion_.reset(out);
    last_ = out;
    raw_ = raw;
    ++frames_;
    return matches;
  }
};
}  // namespace indoor
