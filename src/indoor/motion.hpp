#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>

namespace indoor {
using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
using Time = std::int64_t;  // Sensor time in nanoseconds.

inline double seconds(Time dt) { return static_cast<double>(dt) * 1e-9; }

inline double yaw(const Quat &q) {
  const Vec forward = q * Vec::UnitX();
  return std::atan2(forward.y(), forward.x());
}

inline Quat rotation(const Vec &vector) {
  const double angle = vector.norm();
  if (angle < 1e-12) return Quat::Identity();
  return Quat(Eigen::AngleAxisd(angle, vector / angle));
}

struct State {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Time stamp = 0;
  Vec p = Vec::Zero();
  Vec v = Vec::Zero();
  Quat q = Quat::Identity();
};

struct Sample {
  Time stamp;
  Vec accel, gyro;
};

inline void advance(State &s, const Sample &imu) {
  const double dt = seconds(imu.stamp - s.stamp);
  s.q = (s.q * rotation(imu.gyro * dt)).normalized();
  const Vec a = s.q * imu.accel - 9.81 * Vec::UnitZ();
  s.p += dt * s.v + (0.5 * dt * dt) * a;
  s.v += dt * a;
  s.stamp = imu.stamp;
}

// Replay the part of the IMU history after a delayed scan correction.
// Each sample describes the interval ending at its stamp. Never bridge gaps.
class Motion {
 public:
  static constexpr Time max_gap = 25000000;
  static constexpr Time horizon = 250000000;

  bool push(const Sample &sample) {
    if (!sample.accel.allFinite() || !sample.gyro.allFinite()) return false;
    if (!samples_.empty()) {
      const Time dt = sample.stamp - samples_.back().stamp;
      if (dt <= 0) return false;
      if (dt > max_gap) {
        samples_.clear();
        valid_ = false;
      }
    }
    samples_.push_back(sample);
    while (sample.stamp - samples_.front().stamp > 1000000000) samples_.pop_front();
    if (valid_ && sample.stamp > live_.stamp) {
      if (sample.stamp - anchor_.stamp > horizon) valid_ = false;
      else advance(live_, sample);
    }
    return true;
  }

  void reset(const State &pose) {
    anchor_ = live_ = pose;
    valid_ = !samples_.empty() && samples_.front().stamp <= pose.stamp &&
             samples_.back().stamp - pose.stamp <= horizon;
    if (!valid_) return;
    for (const auto &s : samples_) {
      if (s.stamp > live_.stamp) advance(live_, s);
    }
  }

  bool at(Time t, State &out) const {
    if (!valid_ || t <= anchor_.stamp || t > live_.stamp) return false;
    out = anchor_;
    for (auto sample : samples_) {
      if (sample.stamp <= anchor_.stamp) continue;
      sample.stamp = std::min(sample.stamp, t);
      advance(out, sample);
      if (sample.stamp == t) return true;
    }
    return false;
  }

  bool prediction(State &out) const {
    if (!valid_ || live_.stamp <= anchor_.stamp) return false;
    out = live_;
    return true;
  }

 private:
  std::deque<Sample> samples_;
  State anchor_, live_;
  bool valid_ = false;
};

// Keep full attitude propagation for the high rate prediction. Only use its
// planar motion for the optional experimental scan prior.
inline Vec planar_prior(const Vec &raw_delta, const Vec &inertial_delta) {
  const Vec error = raw_delta - inertial_delta;
  const double ratio = error.head<2>().norm() / 0.006;
  Vec result = inertial_delta + (0.18 / (1.0 + ratio * ratio)) * error;
  result.z() = raw_delta.z();
  return result;
}
}  // namespace indoor
