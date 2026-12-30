#include "refiner.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/int32.hpp>

#include <array>
#include <cstring>
#include <map>
#include <memory>
#include <stdexcept>

namespace indoor {
using Odom = nav_msgs::msg::Odometry;
using Imu = sensor_msgs::msg::Imu;
using Scan = sensor_msgs::msg::PointCloud2;

// FAST-LIO publishes native, little-endian FLOAT32 XYZ. Keep intensity,
// padding, field offsets and organized layout when correcting the cloud.
class XYZ {
  Scan &msg_;
  std::array<size_t, 3> offset_{};
 public:
  explicit XYZ(Scan &msg) : msg_(msg) {
    if (msg.is_bigendian || !msg.width || !msg.height ||
        size_t(msg.point_step) * msg.width > msg.row_step ||
        size_t(msg.row_step) * msg.height > msg.data.size())
      throw std::invalid_argument("Invalid registered cloud layout");
    for (size_t i = 0; i < 3; ++i) {
      const auto it = std::find_if(msg.fields.begin(), msg.fields.end(),
          [i](const auto &f) { return f.name == std::string(1, "xyz"[i]); });
      if (it == msg.fields.end() || it->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
          it->count != 1 || size_t(it->offset) + sizeof(float) > msg.point_step)
        throw std::invalid_argument("Expected FLOAT32 x, y and z");
      offset_[i] = it->offset;
    }
  }

  template<typename Callback>
  void each(Callback callback) {
    for (size_t row = 0; row < msg_.height; ++row) {
      for (size_t col = 0; col < msg_.width; ++col) {
        auto ptr = msg_.data.data() + row * msg_.row_step + col * msg_.point_step;
        Vec p;
        for (size_t j = 0; j < 3; ++j) {
          float v;
          std::memcpy(&v, ptr + offset_[j], sizeof(v));
          p[j] = v;
        }
        if (!p.allFinite()) continue;
        if (callback(p)) {
          for (size_t j = 0; j < 3; ++j) {
            const float v = static_cast<float>(p[j]);
            std::memcpy(ptr + offset_[j], &v, sizeof(v));
          }
        }
      }
    }
  }
};

class IndoorNode : public rclcpp::Node {
  struct Pair {
    Odom::ConstSharedPtr odom;
    Scan::SharedPtr scan;
  };
  std::map<Time, Pair> pending_;
  std::unique_ptr<Refiner> refiner_;
  Quat initial_ = Quat::Identity();
  std::string frame_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Scan>::SharedPtr scan_;
  rclcpp::Publisher<Odom>::SharedPtr corrected_, prediction_;
  rclcpp::Publisher<Scan>::SharedPtr cloud_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr matches_;

 public:
  IndoorNode() : Node("indoor_lio") {
    Options options;
    options.imu_prior = declare_parameter("use_imu_prior", false);
    options.ground = declare_parameter("use_ground", false);
    options.sensor_height = declare_parameter("imu_height", 0.41);
    if (!(options.sensor_height > 0 && options.sensor_height < 5))
      throw std::invalid_argument("imu_height must be in metres");
    frame_ = declare_parameter<std::string>("output_frame", "lio_local");
    if (declare_parameter("level_from_lidar", false)) {
      const auto r = declare_parameter<std::vector<double>>(
          "mapping.extrinsic_R", {1., 0., 0., 0., 1., 0., 0., 0., 1.});
      if (r.size() != 9) throw std::invalid_argument("Expected 9 extrinsic_R elements");
      const Eigen::Matrix3d m = Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(r.data());
      if (!m.allFinite() || !m.isUnitary(1e-4) || m.determinant() < 0)
        throw std::invalid_argument("Invalid lidar-to-IMU rotation");
      initial_ = Quat(m.transpose()).normalized();
    }
    refiner_.reset(new Refiner(options));
    corrected_ = create_publisher<Odom>("planar/odometry", 10);
    cloud_ = create_publisher<Scan>("planar/cloud", 5);
    prediction_ = create_publisher<Odom>("lio/imu_prediction", 20);
    matches_ = create_publisher<std_msgs::msg::Int32>("lio/matches", 10);
    const auto topic = declare_parameter<std::string>("common.imu_topic", "/imu/data");
    imu_ = create_subscription<Imu>(topic, rclcpp::SensorDataQoS().keep_last(200),
        [this](Imu::ConstSharedPtr msg) { on_imu(*msg); });
    odom_ = create_subscription<Odom>("Odometry", 20, [this](Odom::ConstSharedPtr msg) {
      const Time t = rclcpp::Time(msg->header.stamp).nanoseconds();
      pending_[t].odom = msg;
      pair(t);
    });
    scan_ = create_subscription<Scan>("cloud_registered", 10, [this](Scan::SharedPtr msg) {
      const Time t = rclcpp::Time(msg->header.stamp).nanoseconds();
      pending_[t].scan = msg;
      pair(t);
    });
  }

 private:
  Odom message(const State &state, const std::string &child) const {
    Odom msg;
    msg.header.stamp = rclcpp::Time(state.stamp);
    msg.header.frame_id = frame_;
    msg.child_frame_id = child;
    auto &p = msg.pose.pose.position;
    auto &q = msg.pose.pose.orientation;
    p.x = state.p.x();
    p.y = state.p.y();
    p.z = state.p.z();
    q.x = state.q.x();
    q.y = state.q.y();
    q.z = state.q.z();
    q.w = state.q.w();
    auto &v = msg.twist.twist.linear;
    const Vec local = state.q.conjugate() * state.v;
    v.x = local.x();
    v.y = local.y();
    v.z = local.z();
    return msg;
  }

  void on_imu(const Imu &imu) {
    const auto &a = imu.linear_acceleration;
    const auto &w = imu.angular_velocity;
    Sample s{rclcpp::Time(imu.header.stamp).nanoseconds(), Vec(a.x,a.y,a.z), Vec(w.x,w.y,w.z)};
    State predicted;
    if (refiner_->imu(s) && refiner_->prediction(predicted)) {
      auto msg = message(predicted, "imu_prediction");
      msg.twist.twist.angular = w;
      prediction_->publish(msg);
    }
  }

  void pair(Time t) {
    // Single-threaded callbacks. Never pair merely adjacent timestamps.
    while (pending_.size() > 16) pending_.erase(pending_.begin());
    const auto it = pending_.find(t);
    if (it == pending_.end() || !it->second.odom || !it->second.scan) return;
    Pair input = std::move(it->second);
    pending_.erase(it);
    auto &scan = *input.scan;
    if (input.odom->header.frame_id != scan.header.frame_id) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring inconsistent input frames");
      return;
    }
    const auto &p = input.odom->pose.pose.position;
    const auto &q = input.odom->pose.pose.orientation;
    State raw;
    raw.stamp = t;
    raw.p = initial_ * Vec(p.x,p.y,p.z);
    raw.q = initial_ * Quat(q.w,q.x,q.y,q.z);
    if (!raw.p.allFinite() || !raw.q.coeffs().allFinite() || raw.q.norm() < 1e-8) return;
    raw.q.normalize();
    try {
      XYZ xyz(scan);
      Cloud points;
      points.reserve(size_t(scan.width) * scan.height);
      xyz.each([&](Vec &point) {
        points.push_back(initial_ * point);
        return false;
      });
      if (points.empty()) return;
      State result;
      std_msgs::msg::Int32 count;
      count.data = refiner_->correct(raw, points, result);
      if (count.data < 0) return;
      size_t i = 0;
      xyz.each([&](Vec &point) {
        point = points[i++];
        return true;
      });
      scan.header.frame_id = frame_;
      corrected_->publish(message(result, "planar_body"));
      cloud_->publish(scan);
      matches_->publish(count);
    } catch (const std::invalid_argument &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }
  }
};
}  // namespace indoor

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<indoor::IndoorNode>());
  rclcpp::shutdown();
  return 0;
}
