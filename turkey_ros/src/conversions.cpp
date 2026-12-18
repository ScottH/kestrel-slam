// SPDX-License-Identifier: Apache-2.0
#include "turkey_ros/conversions.hpp"

#include <cmath>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <stdexcept>

namespace turkey_ros {

int64_t stampNs(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * 1'000'000'000LL + static_cast<int64_t>(stamp.nanosec);
}

builtin_interfaces::msg::Time toStamp(double t) {
  const auto ns = static_cast<int64_t>(std::llround(t * 1e9));
  builtin_interfaces::msg::Time s;
  s.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
  s.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
  return s;
}

cv::Mat toMono8(const sensor_msgs::msg::Image& msg) {
  const int h = static_cast<int>(msg.height), w = static_cast<int>(msg.width);
  if (h == 0 || w == 0) return {};
  auto* data = const_cast<uint8_t*>(msg.data.data());
  const auto step = static_cast<std::size_t>(msg.step);
  const std::string& e = msg.encoding;
  cv::Mat out;
  if (e == "mono8" || e == "8UC1") {
    cv::Mat(h, w, CV_8UC1, data, step).copyTo(out);
  } else if (e == "mono16" || e == "16UC1") {
    cv::Mat(h, w, CV_16UC1, data, step).convertTo(out, CV_8U, 1.0 / 256.0);
  } else if (e == "bgr8" || e == "rgb8") {
    cv::cvtColor(cv::Mat(h, w, CV_8UC3, data, step), out,
                 e == "bgr8" ? cv::COLOR_BGR2GRAY : cv::COLOR_RGB2GRAY);
  } else if (e == "bgra8" || e == "rgba8") {
    cv::cvtColor(cv::Mat(h, w, CV_8UC4, data, step), out,
                 e == "bgra8" ? cv::COLOR_BGRA2GRAY : cv::COLOR_RGBA2GRAY);
  }
  return out;
}

geometry_msgs::msg::Pose toPoseMsg(const gtsam::Pose3& T) {
  geometry_msgs::msg::Pose p;
  const gtsam::Quaternion q = T.rotation().toQuaternion();
  p.position.x = T.x();
  p.position.y = T.y();
  p.position.z = T.z();
  p.orientation.w = q.w();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  return p;
}

gtsam::Pose3 fromTransformMsg(const geometry_msgs::msg::Transform& t) {
  const auto& q = t.rotation;
  return gtsam::Pose3(gtsam::Rot3::Quaternion(q.w, q.x, q.y, q.z),
                      gtsam::Point3(t.translation.x, t.translation.y, t.translation.z));
}

geometry_msgs::msg::TransformStamped toTransform(const builtin_interfaces::msg::Time& stamp,
                                                 const std::string& parent,
                                                 const std::string& child, const gtsam::Pose3& T) {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = parent;
  tf.child_frame_id = child;
  const auto p = toPoseMsg(T);
  tf.transform.translation.x = p.position.x;
  tf.transform.translation.y = p.position.y;
  tf.transform.translation.z = p.position.z;
  tf.transform.rotation = p.orientation;
  return tf;
}

sensor_msgs::msg::PointCloud2 toCloud(const builtin_interfaces::msg::Time& stamp,
                                      const std::string& frame,
                                      const std::vector<std::pair<gtsam::Point3, float>>& points,
                                      const std::string& field) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = stamp;
  cloud.header.frame_id = frame;
  sensor_msgs::PointCloud2Modifier mod(cloud);
  mod.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                           sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                           sensor_msgs::msg::PointField::FLOAT32, field.c_str(), 1,
                           sensor_msgs::msg::PointField::FLOAT32);
  mod.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"),
      v(cloud, field);
  for (const auto& [p, value] : points) {
    *x = static_cast<float>(p.x());
    *y = static_cast<float>(p.y());
    *z = static_cast<float>(p.z());
    *v = value;
    ++x;
    ++y;
    ++z;
    ++v;
  }
  return cloud;
}

nav_msgs::msg::OccupancyGrid toGrid(const builtin_interfaces::msg::Time& stamp,
                                    const std::string& frame, const turkey::OccupancyGrid2D& grid) {
  nav_msgs::msg::OccupancyGrid g;
  g.header.stamp = stamp;
  g.header.frame_id = frame;
  g.info.map_load_time = stamp;
  g.info.resolution = static_cast<float>(grid.resolution);
  g.info.width = static_cast<uint32_t>(grid.width);
  g.info.height = static_cast<uint32_t>(grid.height);
  g.info.origin.position.x = grid.origin_x;
  g.info.origin.position.y = grid.origin_y;
  g.info.origin.position.z = grid.floor_z;
  g.info.origin.orientation.w = 1.0;
  g.data = grid.cells;
  return g;
}

visualization_msgs::msg::MarkerArray changeMarkers(const builtin_interfaces::msg::Time& stamp,
                                                   const std::string& frame,
                                                   const std::vector<turkey::ChangeEvent>& events,
                                                   double voxel_size, uint64_t& next_id) {
  visualization_msgs::msg::MarkerArray out;
  visualization_msgs::msg::Marker m[2];  // [0] appeared, [1] disappeared
  for (int k = 0; k < 2; ++k) {
    m[k].header.stamp = stamp;
    m[k].header.frame_id = frame;
    m[k].ns = k == 0 ? "appeared" : "disappeared";
    m[k].id = static_cast<int32_t>(next_id++ & 0x7fffffff);
    m[k].type = visualization_msgs::msg::Marker::CUBE_LIST;
    m[k].action = visualization_msgs::msg::Marker::ADD;
    m[k].pose.orientation.w = 1.0;
    m[k].scale.x = m[k].scale.y = m[k].scale.z = voxel_size;
    m[k].color.r = k == 0 ? 0.1f : 0.95f;
    m[k].color.g = k == 0 ? 0.85f : 0.15f;
    m[k].color.b = 0.15f;
    m[k].color.a = 0.9f;
    m[k].lifetime.sec = 120;
  }
  for (const auto& e : events) {
    geometry_msgs::msg::Point p;
    p.x = e.center.x();
    p.y = e.center.y();
    p.z = e.center.z();
    m[e.appeared ? 0 : 1].points.push_back(p);
  }
  for (auto& marker : m) {
    if (!marker.points.empty()) out.markers.push_back(marker);
  }
  return out;
}

visualization_msgs::msg::MarkerArray poseGraphMarkers(const builtin_interfaces::msg::Time& stamp,
                                                      const std::string& frame,
                                                      const std::map<int, gtsam::Point3>& keyframes,
                                                      const std::vector<turkey::LoopEvent>& loops) {
  auto point = [](const gtsam::Point3& p) {
    geometry_msgs::msg::Point q;
    q.x = p.x();
    q.y = p.y();
    q.z = p.z();
    return q;
  };
  visualization_msgs::msg::Marker nodes, edges;
  for (auto* m : {&nodes, &edges}) {
    m->header.stamp = stamp;
    m->header.frame_id = frame;
    m->action = visualization_msgs::msg::Marker::ADD;
    m->pose.orientation.w = 1.0;
    m->color.a = 1.0f;
  }
  nodes.ns = "keyframes";
  nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  nodes.scale.x = nodes.scale.y = nodes.scale.z = 0.04;
  nodes.color.r = 0.2f;
  nodes.color.g = 0.6f;
  nodes.color.b = 1.0f;
  for (const auto& [id, p] : keyframes) nodes.points.push_back(point(p));
  edges.ns = "loops";
  edges.type = visualization_msgs::msg::Marker::LINE_LIST;
  edges.scale.x = 0.02;
  edges.color.r = 1.0f;
  edges.color.g = 0.0f;
  edges.color.b = 1.0f;
  for (const auto& l : loops) {
    const auto a = keyframes.find(l.match_id), b = keyframes.find(l.query_id);
    if (a == keyframes.end() || b == keyframes.end()) continue;
    edges.points.push_back(point(a->second));
    edges.points.push_back(point(b->second));
  }
  visualization_msgs::msg::MarkerArray out;
  out.markers.push_back(nodes);
  if (!edges.points.empty()) out.markers.push_back(edges);
  return out;
}

namespace {

std::array<double, 36> toRowMajor(const gtsam::Matrix& M) {
  std::array<double, 36> out{};
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) out[static_cast<std::size_t>(6 * r + c)] = M(r, c);
  }
  return out;
}

}  // namespace

std::array<double, 36> poseCovarianceToRos(const gtsam::Matrix& cov_body,
                                           const gtsam::Pose3& T_parent_body,
                                           const gtsam::Pose3& T_base_body) {
  // ξ_base = Ad(T_base_body) ξ_body: T_body·Exp(ξ_body)·T_body_base = T_base·Exp(ξ_base).
  const gtsam::Matrix6 A = T_base_body.AdjointMap();
  const gtsam::Matrix6 cov_base = A * cov_body * A.transpose();
  // Base-frame [δθ, δp] → parent-frame axes, then reorder to ROS [position, rotation].
  const gtsam::Matrix3 R = (T_parent_body * T_base_body.inverse()).rotation().matrix();
  gtsam::Matrix6 M = gtsam::Matrix6::Zero();
  M.block<3, 3>(0, 3) = R;  // position ← δp
  M.block<3, 3>(3, 0) = R;  // rotation ← δθ
  return toRowMajor(M * cov_base * M.transpose());
}

std::array<double, 36> twistCovarianceToRos(const gtsam::Matrix& cov_v_body,
                                            const gtsam::Matrix& cov_w_body,
                                            const gtsam::Pose3& T_base_body) {
  const gtsam::Matrix3 R = T_base_body.rotation().matrix();
  gtsam::Matrix6 C = gtsam::Matrix6::Zero();
  C.topLeftCorner<3, 3>() = R * cov_v_body * R.transpose();
  C.bottomRightCorner<3, 3>() = R * cov_w_body * R.transpose();
  return toRowMajor(C);
}

namespace {

turkey::CameraIntrinsics intrinsicsFromInfo(const sensor_msgs::msg::CameraInfo& info,
                                            std::size_t n_dist) {
  if (info.k[0] <= 0.0 || info.k[4] <= 0.0) {
    throw std::invalid_argument("camera_info of frame '" + info.header.frame_id +
                                "' has no focal length (uncalibrated camera?)");
  }
  turkey::CameraIntrinsics c;
  c.fx = info.k[0];
  c.fy = info.k[4];
  c.cx = info.k[2];
  c.cy = info.k[5];
  c.distortion.assign(info.d.begin(), info.d.begin() + std::min(n_dist, info.d.size()));
  while (c.distortion.size() < 4) c.distortion.push_back(0.0);
  return c;
}

}  // namespace

turkey::CameraConfig cameraFromInfo(const sensor_msgs::msg::CameraInfo& left,
                                    const sensor_msgs::msg::CameraInfo& right,
                                    const gtsam::Pose3& T_imu_left, const gtsam::Pose3& T_imu_right,
                                    const turkey::CameraConfig& base) {
  if (left.width != right.width || left.height != right.height || left.width == 0) {
    throw std::invalid_argument("left and right camera_info sizes differ or are empty");
  }
  if (left.distortion_model != right.distortion_model) {
    throw std::invalid_argument("left and right camera_info use different distortion models");
  }
  turkey::CameraConfig c = base;
  const std::string& model = left.distortion_model;
  std::size_t n_dist = 0;
  if (model == "equidistant") {
    c.model = "pinhole-equidistant";
    n_dist = 4;
  } else if (model == "plumb_bob" || model == "rational_polynomial" || model.empty()) {
    c.model = "pinhole-radtan";
    n_dist = 5;  // k1 k2 p1 p2 k3 (the rational model's k4–k6 are not supported: ignored)
  } else {
    throw std::invalid_argument("unsupported camera_info distortion model '" + model + "'");
  }
  c.width = static_cast<int>(left.width);
  c.height = static_cast<int>(left.height);
  c.left = intrinsicsFromInfo(left, n_dist);
  c.right = intrinsicsFromInfo(right, n_dist);
  c.T_imu_left = T_imu_left.matrix();
  c.T_imu_right = T_imu_right.matrix();
  return c;
}

}  // namespace turkey_ros
