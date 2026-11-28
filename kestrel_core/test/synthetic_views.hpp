// SPDX-License-Identifier: Apache-2.0
//
// synthetic_views.hpp — exact synthetic stereo images of textured planes (shared by the loop
// closure and multi-session map tests).
//
// A camera C seeing the plane n·X = d of a reference camera A images it through the
// plane-induced homography  H = K (R_CA + t_CA nᵀ / d) K⁻¹  (theory ch. 02), so the true
// relative pose of any rendered view is known exactly.

#pragma once

#include <gtsam/geometry/Pose3.h>

#include <opencv2/imgproc.hpp>

#include "kestrel/sensors/stereo_rig.hpp"

namespace kestrel::synthetic {

/// A texture with plenty of ORB corners: random filled rectangles and circles.
inline cv::Mat makeScene(int w, int h, unsigned seed) {
  cv::Mat img(h, w, CV_8UC1, cv::Scalar(128));
  cv::RNG rng(seed);
  for (int i = 0; i < 400; ++i) {
    const cv::Point c(rng.uniform(0, w), rng.uniform(0, h));
    const int s = rng.uniform(4, 30);
    const cv::Scalar col(rng.uniform(0, 255));
    if (i % 2) {
      cv::rectangle(img, c, c + cv::Point(s, rng.uniform(4, 30)), col, cv::FILLED);
    } else {
      cv::circle(img, c, s / 2, col, cv::FILLED);
    }
  }
  cv::GaussianBlur(img, img, cv::Size(3, 3), 0);
  return img;
}

/// Renders what camera C sees, given the texture as seen by camera A (plane z = depth in A).
inline cv::Mat render(const cv::Mat& texture_A, const StereoRig& rig, const gtsam::Pose3& T_A_C,
                      double depth) {
  const auto& K = *rig.calibration();
  const cv::Matx33d Km(K.fx(), 0, K.px(), 0, K.fy(), K.py(), 0, 0, 1);
  const gtsam::Pose3 T_C_A = T_A_C.inverse();
  const gtsam::Matrix3 R = T_C_A.rotation().matrix();
  const gtsam::Vector3 t = T_C_A.translation();
  cv::Matx33d M;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) M(r, c) = R(r, c) + (c == 2 ? t(r) / depth : 0.0);
  }
  const cv::Matx33d H = Km * M * Km.inv();
  cv::Mat out;
  cv::warpPerspective(texture_A, out, cv::Mat(H), texture_A.size(), cv::INTER_LINEAR,
                      cv::BORDER_CONSTANT, cv::Scalar(128));
  return out;
}

struct StereoView {
  cv::Mat left, right;
};

/// Left/right images of the plane for a rig whose left camera sits at T_A_L.
inline StereoView view(const cv::Mat& texture, const StereoRig& rig, const gtsam::Pose3& T_A_L,
                       double depth) {
  const gtsam::Pose3 T_L_R(gtsam::Rot3(), gtsam::Point3(rig.baseline(), 0, 0));
  return {render(texture, rig, T_A_L, depth), render(texture, rig, T_A_L * T_L_R, depth)};
}

}  // namespace kestrel::synthetic
