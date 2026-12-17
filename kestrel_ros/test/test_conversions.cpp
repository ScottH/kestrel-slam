// SPDX-License-Identifier: Apache-2.0
//
// Unit tests of the ROS ↔ Kestrel conversions (no ROS graph needed).
#include <gtest/gtest.h>

#include <cmath>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "kestrel_ros/conversions.hpp"
#include "kestrel_ros/profile.hpp"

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

TEST(Conversions, PoseCovarianceGoesToRosOrderAndParentAxes) {
  // Body-frame covariance: 1 cm² along the body x axis (translation), 0.01 rad² about body z.
  gtsam::Matrix6 cov = gtsam::Matrix6::Identity() * 1e-12;
  cov(3, 3) = 1e-4;  // translation x (GTSAM order: rotation first)
  cov(2, 2) = 1e-2;  // rotation z
  // Identity extrinsics, body yawed 90° in the parent: body x = parent y.
  const gtsam::Pose3 T_parent_body(gtsam::Rot3::Yaw(M_PI / 2), gtsam::Point3(1, 2, 0));
  const auto ros = kestrel_ros::poseCovarianceToRos(cov, T_parent_body, gtsam::Pose3());
  auto at = [&ros](int r, int c) { return ros[static_cast<std::size_t>(6 * r + c)]; };
  EXPECT_NEAR(at(1, 1), 1e-4, 1e-12);  // y position ← body x
  EXPECT_NEAR(at(0, 0), 0.0, 1e-10);
  EXPECT_NEAR(at(5, 5), 1e-2, 1e-12);  // yaw stays yaw
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) EXPECT_NEAR(at(r, c), at(c, r), 1e-15);
  }
}

TEST(Conversions, PoseCovarianceMovesWithTheLeverArm) {
  // Yaw uncertainty of the body becomes lateral position uncertainty of a base 1 m behind it.
  gtsam::Matrix6 cov = gtsam::Matrix6::Identity() * 1e-12;
  cov(2, 2) = 1e-2;                                                       // yaw variance [rad²]
  const gtsam::Pose3 T_base_body(gtsam::Rot3(), gtsam::Point3(1, 0, 0));  // body 1 m ahead
  const auto ros = kestrel_ros::poseCovarianceToRos(cov, gtsam::Pose3(), T_base_body);
  EXPECT_NEAR(ros[6 * 1 + 1], 1e-2, 1e-6);  // y variance = (1 m)² · σ_yaw²
  EXPECT_NEAR(ros[6 * 5 + 5], 1e-2, 1e-12);
}

TEST(Conversions, TwistCovarianceRotatesIntoTheBaseFrame) {
  gtsam::Matrix3 cv = gtsam::Matrix3::Zero(), cw = gtsam::Matrix3::Identity() * 1e-6;
  cv(0, 0) = 4e-4;  // body x
  const gtsam::Pose3 T_base_body(gtsam::Rot3::Yaw(M_PI / 2), gtsam::Point3());
  const auto ros = kestrel_ros::twistCovarianceToRos(cv, cw, T_base_body);
  EXPECT_NEAR(ros[6 * 1 + 1], 4e-4, 1e-12);  // base y ← body x
  EXPECT_NEAR(ros[6 * 5 + 5], 1e-6, 1e-15);
}

TEST(Conversions, MonotonicStampsRejectRepeatsAndOlderStamps) {
  // Two replays of one bag on the same ROS domain: the second one's frames repeat or go back.
  kestrel_ros::MonotonicStamps s;
  EXPECT_TRUE(s.accept(100));
  EXPECT_TRUE(s.accept(200));
  EXPECT_FALSE(s.accept(200));  // duplicate
  EXPECT_FALSE(s.accept(150));  // older
  EXPECT_TRUE(s.accept(201));
  EXPECT_EQ(s.rejected(), 2);
}

TEST(Profile, SpreadGivesMedianP95AndMean) {
  std::vector<double> v;
  for (int i = 100; i >= 1; --i) v.push_back(i);  // unsorted on purpose
  const auto s = kestrel_ros::spread(v);
  EXPECT_DOUBLE_EQ(s.median, 50.0);  // index 0.5 * 99 = 49 → 50
  EXPECT_DOUBLE_EQ(s.p95, 95.0);     // index 0.95 * 99 = 94 → 95
  EXPECT_DOUBLE_EQ(s.mean, 50.5);
  const auto empty = kestrel_ros::spread({});
  EXPECT_EQ(empty.median, 0.0);
  EXPECT_EQ(empty.mean, 0.0);
  const std::string js = kestrel_ros::spreadJson({{"solve", {1.0, 2.0, 3.0}}}, "");
  EXPECT_NE(js.find("\"solve\": {\"median\": 2, \"p95\": 2, \"mean\": 2}"), std::string::npos)
      << js;
}
