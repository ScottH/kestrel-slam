// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include "kestrel/frontend/corner_detector.hpp"

namespace {

cv::Mat texturedImage(int rows = 480, int cols = 848) {
  cv::Mat noise(rows, cols, CV_8UC1);
  cv::RNG rng(7);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 256);
  cv::Mat img;
  cv::GaussianBlur(noise, img, cv::Size(7, 7), 2.0);
  return img;
}

cv::Mat partialMask(const cv::Mat& img) {
  cv::Mat mask(img.size(), CV_8UC1, cv::Scalar(0));
  cv::rectangle(mask, cv::Rect(8, 8, img.cols - 16, img.rows - 16), cv::Scalar(255), cv::FILLED);
  cv::RNG rng(3);
  for (int i = 0; i < 150; ++i) {
    cv::circle(mask, cv::Point(rng.uniform(0, img.cols), rng.uniform(0, img.rows)), 25,
               cv::Scalar(0), cv::FILLED);
  }
  return mask;
}

}  // namespace

TEST(CornerDetector, OnePieceEqualsOpenCv) {
  const cv::Mat img = texturedImage(), mask = partialMask(img);
  std::vector<cv::Point2f> expected;
  cv::goodFeaturesToTrack(img, expected, 60, 0.01, 25, mask);
  const auto got = kestrel::detectCorners(img, 60, 0.01, 25, mask, /*strip_rows=*/0);
  ASSERT_EQ(got.size(), expected.size());
  for (std::size_t i = 0; i < got.size(); ++i) EXPECT_EQ(got[i], expected[i]) << i;
}

TEST(CornerDetector, StripResponseMatchesFullImageToRounding) {
  const cv::Mat img = texturedImage();
  cv::Mat full, strips;
  cv::cornerMinEigenVal(img, full, 3, 3);
  for (int rows : {16, 64, 100, 479}) {
    kestrel::minEigenResponse(img, &strips, rows);
    double max_val = 0, max_diff = 0;
    cv::minMaxLoc(full, nullptr, &max_val);
    cv::minMaxLoc(cv::abs(full - strips), nullptr, &max_diff);
    EXPECT_LT(max_diff, 1e-6 * max_val) << rows << " rows";
  }
}

TEST(CornerDetector, StripsFindTheSameCorners) {
  const cv::Mat img = texturedImage(), mask = partialMask(img);
  std::vector<cv::Point2f> expected;
  cv::goodFeaturesToTrack(img, expected, 60, 0.01, 25, mask);
  const auto got = kestrel::detectCorners(img, 60, 0.01, 25, mask);
  ASSERT_EQ(got.size(), expected.size());
  int same = 0;
  for (const auto& p : got) {
    same += std::find(expected.begin(), expected.end(), p) != expected.end();
  }
  // Float rounding may swap corners of (nearly) equal response; almost all must agree.
  EXPECT_GE(same, static_cast<int>(0.95 * static_cast<double>(expected.size())));
}

TEST(CornerDetector, RespectsMaskAndMinimumDistance) {
  const cv::Mat img = texturedImage(), mask = partialMask(img);
  const auto got = kestrel::detectCorners(img, 200, 0.01, 25, mask);
  ASSERT_FALSE(got.empty());
  for (std::size_t i = 0; i < got.size(); ++i) {
    EXPECT_NE(mask.at<uchar>(cv::Point(got[i])), 0);
    for (std::size_t j = 0; j < i; ++j) EXPECT_GE(cv::norm(got[i] - got[j]), 25.0 - 1e-6);
  }
  EXPECT_TRUE(kestrel::detectCorners(cv::Mat(480, 848, CV_8UC1, cv::Scalar(9)), 50, 0.01, 25)
                  .empty());  // flat image: no corners
}
