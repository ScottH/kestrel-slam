// SPDX-License-Identifier: Apache-2.0
//
// Unit tests of the ROS ↔ Kestrel conversions (no ROS graph needed).
#include <gtest/gtest.h>

#include <cmath>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "kestrel_ros/conversions.hpp"

using kestrel_ros::stampNs;
using kestrel_ros::toStamp;

namespace {

gtsam::Pose3 somePose() {
  return gtsam::Pose3(gtsam::Rot3::RzRyRx(0.3, -0.2, 1.1), gtsam::Point3(1.5, -2.0, 0.25));
}

}  // namespace

TEST(Conversions, StampsMatchTheDatasetReaderBitForBit) {
  // The dataset reader computes t = ns * 1e-9; the node must get the same double from a stamp.
  for (const int64_t ns : {1403636579763555584LL, 1520530307199447626LL, 0LL, 999999999LL}) {
    builtin_interfaces::msg::Time s;
    s.sec = static_cast<int32_t>(ns / 1000000000LL);
    s.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    EXPECT_EQ(stampNs(s), ns);
    const double t = static_cast<double>(stampNs(s)) * 1e-9;
    EXPECT_EQ(t, static_cast<double>(ns) * 1e-9);
    // And back, to the nearest representable nanosecond (doubles keep ~0.2 µs at 1.5e9 s).
    EXPECT_NEAR(static_cast<double>(stampNs(toStamp(t)) - ns), 0.0, 512.0);
  }
}

TEST(Conversions, Mono8IsCopiedExactlyAndOtherEncodingsConverted) {
  sensor_msgs::msg::Image img;
  img.height = 2;
  img.width = 3;
  img.encoding = "mono8";
  img.step = 4;  // padded rows
  img.data = {1, 2, 3, 99, 4, 5, 6, 99};
  cv::Mat m = kestrel_ros::toMono8(img);
  ASSERT_EQ(m.rows, 2);
  ASSERT_EQ(m.cols, 3);
  EXPECT_EQ(m.at<uint8_t>(1, 2), 6);
  img.data[0] = 200;  // a deep copy: the message may be freed after the callback
  EXPECT_EQ(m.at<uint8_t>(0, 0), 1);

  sensor_msgs::msg::Image bgr;
  bgr.height = 1;
  bgr.width = 1;
  bgr.encoding = "bgr8";
  bgr.step = 3;
  bgr.data = {100, 100, 100};
  EXPECT_EQ(kestrel_ros::toMono8(bgr).at<uint8_t>(0, 0), 100);

  sensor_msgs::msg::Image unknown = bgr;
  unknown.encoding = "yuv422";
  EXPECT_TRUE(kestrel_ros::toMono8(unknown).empty());
}

TEST(Conversions, PoseAndTransformRoundTrip) {
  const gtsam::Pose3 T = somePose();
  const auto tf = kestrel_ros::toTransform(toStamp(1.0), "odom", "base_link", T);
  EXPECT_EQ(tf.header.frame_id, "odom");
  EXPECT_EQ(tf.child_frame_id, "base_link");
  EXPECT_TRUE(kestrel_ros::fromTransformMsg(tf.transform).equals(T, 1e-12));
}

TEST(Conversions, CloudHasXyzAndTheNamedField) {
  const std::vector<std::pair<gtsam::Point3, float>> pts{{gtsam::Point3(1, 2, 3), 0.5f},
                                                         {gtsam::Point3(-1, 0, 4), 0.25f}};
  const auto cloud = kestrel_ros::toCloud(toStamp(2.0), "map", pts, "persistence");
  ASSERT_EQ(cloud.width * cloud.height, 2u);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), p(cloud, "persistence");
  EXPECT_FLOAT_EQ(*x, 1.0f);
  EXPECT_FLOAT_EQ(*p, 0.5f);
  ++x;
  ++p;
  EXPECT_FLOAT_EQ(*x, -1.0f);
  EXPECT_FLOAT_EQ(*p, 0.25f);
}

TEST(Conversions, GridKeepsTheRosConvention) {
  kestrel::OccupancyGrid2D g;
  g.resolution = 0.05;
  g.origin_x = -1.0;
  g.origin_y = 2.0;
  g.width = 3;
  g.height = 2;
  g.cells = {-1, 0, 100, 0, 0, -1};
  const auto msg = kestrel_ros::toGrid(toStamp(3.0), "map", g);
  EXPECT_EQ(msg.info.width, 3u);
  EXPECT_EQ(msg.info.height, 2u);
  EXPECT_FLOAT_EQ(msg.info.resolution, 0.05f);
  EXPECT_DOUBLE_EQ(msg.info.origin.position.x, -1.0);
  EXPECT_EQ(msg.data, g.cells);
}

TEST(Conversions, ChangeMarkersSplitAppearedAndDisappearedWithUniqueIds) {
  std::vector<kestrel::ChangeEvent> events(3);
  events[0].appeared = true;
  events[1].appeared = false;
  events[2].appeared = true;
  uint64_t id = 0;
  const auto a = kestrel_ros::changeMarkers(toStamp(4.0), "map", events, 0.05, id);
  ASSERT_EQ(a.markers.size(), 2u);
  EXPECT_EQ(a.markers[0].points.size(), 2u);  // appeared
  EXPECT_EQ(a.markers[1].points.size(), 1u);  // disappeared
  const auto b = kestrel_ros::changeMarkers(toStamp(5.0), "map", events, 0.05, id);
  EXPECT_NE(a.markers[0].id, b.markers[0].id);  // earlier markers stay until their lifetime ends
}

TEST(Conversions, CameraFromInfoTakesKAndDAndTheTfExtrinsics) {
  sensor_msgs::msg::CameraInfo l, r;
  for (auto* c : {&l, &r}) {
    c->width = 848;
    c->height = 480;
    c->distortion_model = "plumb_bob";
    c->k = {431.0, 0.0, 420.0, 0.0, 432.0, 241.0, 0.0, 0.0, 1.0};
    c->d = {0.01, -0.02, 0.001, 0.002, 0.0};
  }
  r.k[2] = 425.0;
  l.header.frame_id = "camera_left_ir_optical_frame";
  const gtsam::Pose3 T_l(gtsam::Rot3(), gtsam::Point3(-0.01, 0, 0));
  const gtsam::Pose3 T_r(gtsam::Rot3(), gtsam::Point3(0.085, 0, 0));
  const auto cam = kestrel_ros::cameraFromInfo(l, r, T_l, T_r, kestrel::CameraConfig{});
  EXPECT_EQ(cam.model, "pinhole-radtan");
  EXPECT_EQ(cam.width, 848);
  EXPECT_DOUBLE_EQ(cam.left.fx, 431.0);
  EXPECT_DOUBLE_EQ(cam.left.fy, 432.0);
  EXPECT_DOUBLE_EQ(cam.right.cx, 425.0);
  ASSERT_EQ(cam.left.distortion.size(), 5u);
  EXPECT_DOUBLE_EQ(cam.left.distortion[1], -0.02);
  EXPECT_NEAR(cam.T_imu_right(0, 3) - cam.T_imu_left(0, 3), 0.095, 1e-12);

  sensor_msgs::msg::CameraInfo fisheye_l = l, fisheye_r = r;
  fisheye_l.distortion_model = fisheye_r.distortion_model = "equidistant";
  fisheye_l.d = fisheye_r.d = {0.1, 0.2, 0.3, 0.4};
  EXPECT_EQ(kestrel_ros::cameraFromInfo(fisheye_l, fisheye_r, T_l, T_r, {}).model,
            "pinhole-equidistant");

  sensor_msgs::msg::CameraInfo uncalibrated = l;
  uncalibrated.k.fill(0.0);
  EXPECT_THROW(kestrel_ros::cameraFromInfo(uncalibrated, r, T_l, T_r, {}), std::invalid_argument);
  sensor_msgs::msg::CameraInfo other_size = r;
  other_size.width = 640;
  EXPECT_THROW(kestrel_ros::cameraFromInfo(l, other_size, T_l, T_r, {}), std::invalid_argument);
}
