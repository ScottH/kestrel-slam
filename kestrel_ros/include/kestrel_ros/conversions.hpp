// SPDX-License-Identifier: Apache-2.0
//
// Conversions between ROS messages and Kestrel's plain C++ types. Kept out of the node so they
// can be unit tested without a running ROS graph (test/test_conversions.cpp).
#pragma once

#include <gtsam/geometry/Pose3.h>

#include <array>
#include <builtin_interfaces/msg/time.hpp>
#include <cstdint>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <map>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "kestrel/config.hpp"
#include "kestrel/loop/loop_closer.hpp"
#include "kestrel/mapping/voxel_map.hpp"

namespace kestrel_ros {

/// Nanoseconds since the epoch. Kestrel's time is `ns * 1e-9`, exactly as the dataset readers
/// compute it, so a bag made from a dataset replays bit-identically.
int64_t stampNs(const builtin_interfaces::msg::Time& stamp);
/// Inverse of `stampNs(...) * 1e-9` (rounded to the nearest nanosecond).
builtin_interfaces::msg::Time toStamp(double t);

/// An 8-bit grayscale copy of the image (mono8 as is; mono16 scaled by 1/256; rgb/bgr(a)
/// converted). Empty on an unsupported encoding.
cv::Mat toMono8(const sensor_msgs::msg::Image& msg);

geometry_msgs::msg::Pose toPoseMsg(const gtsam::Pose3& T);
gtsam::Pose3 fromTransformMsg(const geometry_msgs::msg::Transform& t);
geometry_msgs::msg::TransformStamped toTransform(const builtin_interfaces::msg::Time& stamp,
                                                 const std::string& parent,
                                                 const std::string& child, const gtsam::Pose3& T);

/// Point cloud with x, y, z and one float field `field` (intensity, height, persistence, ...).
sensor_msgs::msg::PointCloud2 toCloud(const builtin_interfaces::msg::Time& stamp,
                                      const std::string& frame,
                                      const std::vector<std::pair<gtsam::Point3, float>>& points,
                                      const std::string& field);

/// Kestrel's 2-D grid (already in the ROS convention: −1 / 0 / 100, row-major, row = y).
nav_msgs::msg::OccupancyGrid toGrid(const builtin_interfaces::msg::Time& stamp,
                                    const std::string& frame, const kestrel::OccupancyGrid2D& grid);

/// Change events as cubes (green = appeared, red = disappeared) that fade out after 2 minutes.
/// `next_id` makes marker ids unique across calls.
visualization_msgs::msg::MarkerArray changeMarkers(const builtin_interfaces::msg::Time& stamp,
                                                   const std::string& frame,
                                                   const std::vector<kestrel::ChangeEvent>& events,
                                                   double voxel_size, uint64_t& next_id);

/// Pose graph: keyframes as spheres, loop closures as magenta lines.
visualization_msgs::msg::MarkerArray poseGraphMarkers(const builtin_interfaces::msg::Time& stamp,
                                                      const std::string& frame,
                                                      const std::map<int, gtsam::Point3>& keyframes,
                                                      const std::vector<kestrel::LoopEvent>& loops);

/// Pose covariance for nav_msgs/Odometry (row-major 6×6, [x y z roll pitch yaw]) of the BASE in
/// the parent frame's axes, from Kestrel's body-frame covariance in GTSAM's Pose3 tangent order
/// [rotation, translation] (T·Exp(ξ), ξ in the body frame). The perturbation is moved to the
/// base with the adjoint of base ← body, then rotated into the parent frame's axes.
std::array<double, 36> poseCovarianceToRos(const gtsam::Matrix& cov_body,
                                           const gtsam::Pose3& T_parent_body,
                                           const gtsam::Pose3& T_base_body);

/// Twist covariance (row-major 6×6, [vx vy vz wx wy wz] in the base frame) from the body-frame
/// velocity covariance (3×3) and angular-rate covariance (3×3).
std::array<double, 36> twistCovarianceToRos(const gtsam::Matrix& cov_v_body,
                                            const gtsam::Matrix& cov_w_body,
                                            const gtsam::Pose3& T_base_body);

/// Camera calibration from the driver's camera_info pair and the IMU → camera transforms (TF).
/// Raw (unrectified) images are assumed: K and D are used, R and P ignored. "equidistant" maps to
/// Kestrel's pinhole-equidistant model, "plumb_bob" / "rational_polynomial" (first 4–5
/// coefficients) to pinhole-radtan. Throws std::invalid_argument on an unusable camera_info.
kestrel::CameraConfig cameraFromInfo(const sensor_msgs::msg::CameraInfo& left,
                                     const sensor_msgs::msg::CameraInfo& right,
                                     const gtsam::Pose3& T_imu_left,
                                     const gtsam::Pose3& T_imu_right,
                                     const kestrel::CameraConfig& base);

/// Accepts only strictly increasing stamps and counts the rest. A camera never goes back in
/// time, so a repeated or older stamp means a second publisher on the topic: another bag replay
/// or the live driver on the same ROS domain. Such messages would make the odometry process
/// frames twice and out of order.
class MonotonicStamps {
 public:
  bool accept(int64_t ns) {
    if (last_ && ns <= *last_) {
      ++rejected_;
      return false;
    }
    last_ = ns;
    return true;
  }
  long rejected() const { return rejected_; }

 private:
  std::optional<int64_t> last_;
  long rejected_ = 0;
};

}  // namespace kestrel_ros
