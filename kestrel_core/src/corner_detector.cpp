// SPDX-License-Identifier: Apache-2.0
//
// The selection below follows OpenCV 4.6's goodFeaturesToTrack (modules/imgproc/src/
// featureselect.cpp, Apache-2.0) step by step, so the corners are the same for the same response.

#include "kestrel/frontend/corner_detector.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace kestrel {

namespace {

// Rows of context a strip needs on each side: the 3×3 Sobel and the 3×3 box filter reach one
// row each.
constexpr int kOverlapRows = 2;

/// The response strip by strip; returns its maximum inside `mask` (all of it if empty), taken
/// while each strip is still in cache.
double responseAndMax(const cv::Mat& image, const cv::Mat& mask, int strip_rows,
                      cv::Mat* response) {
  CV_Assert(image.type() == CV_8UC1);
  const int rows = image.rows;
  double max_val = 0;
  if (strip_rows <= 0 || strip_rows >= rows) {
    cv::cornerMinEigenVal(image, *response, 3, 3);
    cv::minMaxLoc(*response, nullptr, &max_val, nullptr, nullptr, mask);
    return max_val;
  }
  response->create(image.size(), CV_32FC1);
  cv::Mat strip_response;
  bool any = false;
  for (int r0 = 0; r0 < rows; r0 += strip_rows) {
    const int r1 = std::min(rows, r0 + strip_rows);
    const int a = std::max(0, r0 - kOverlapRows), b = std::min(rows, r1 + kOverlapRows);
    // A strip that starts or ends at the image border sees the same border as the full image;
    // elsewhere the overlap rows make its kept rows independent of the strip edges.
    cv::Mat strip = image.rowRange(a, b).clone();  // own buffer: filters must not look outside
    cv::cornerMinEigenVal(strip, strip_response, 3, 3);
    cv::Mat kept = response->rowRange(r0, r1);
    strip_response.rowRange(r0 - a, r0 - a + (r1 - r0)).copyTo(kept);
    const cv::Mat strip_mask = mask.empty() ? cv::Mat() : mask.rowRange(r0, r1);
    if (!strip_mask.empty() && cv::countNonZero(strip_mask) == 0) continue;
    double strip_max = 0;
    cv::minMaxLoc(kept, nullptr, &strip_max, nullptr, nullptr, strip_mask);
    max_val = any ? std::max(max_val, strip_max) : strip_max;
    any = true;
  }
  return max_val;
}

}  // namespace

void minEigenResponse(const cv::Mat& image, cv::Mat* response, int strip_rows) {
  responseAndMax(image, cv::Mat(), strip_rows, response);
}

std::vector<cv::Point2f> detectCorners(const cv::Mat& image, int max_corners, double quality_level,
                                       double min_distance, const cv::Mat& mask, int strip_rows) {
  CV_Assert(mask.empty() || (mask.type() == CV_8UC1 && mask.size() == image.size()));
  cv::Mat eig;
  const double max_val = responseAndMax(image, mask, strip_rows, &eig);
  const float threshold = static_cast<float>(max_val * quality_level);

  // Local maxima above the threshold inside the mask, excluding the outermost pixel ring. OpenCV
  // thresholds (to zero), dilates (3×3) and keeps v != 0 && v == dilated: for v > threshold ≥ 0
  // that is exactly "no neighbour is larger", tested here in one pass.
  std::vector<const float*> candidates;
  for (int y = 1; y < image.rows - 1; ++y) {
    const float* up = eig.ptr<float>(y - 1);
    const float* e = eig.ptr<float>(y);
    const float* down = eig.ptr<float>(y + 1);
    const uchar* m = mask.empty() ? nullptr : mask.ptr<uchar>(y);
    for (int x = 1; x < image.cols - 1; ++x) {
      const float v = e[x];
      if (!(v > threshold) || (m && !m[x])) continue;
      if (e[x - 1] > v || e[x + 1] > v || up[x - 1] > v || up[x] > v || up[x + 1] > v ||
          down[x - 1] > v || down[x] > v || down[x + 1] > v) {
        continue;
      }
      candidates.push_back(e + x);
    }
  }
  std::vector<cv::Point2f> corners;
  if (candidates.empty()) return corners;
  // Strongest first; equal responses by address (as OpenCV's greaterThanPtr).
  std::sort(candidates.begin(), candidates.end(), [](const float* a, const float* b) {
    return (*a > *b) ? true : (*a < *b) ? false : (a > b);
  });

  const auto position = [&eig](const float* p) {
    const auto ofs = reinterpret_cast<const uchar*>(p) - eig.ptr();
    const int y = static_cast<int>(ofs / static_cast<std::ptrdiff_t>(eig.step));
    const int x = static_cast<int>((ofs - y * static_cast<std::ptrdiff_t>(eig.step)) /
                                   static_cast<std::ptrdiff_t>(sizeof(float)));
    return cv::Point(x, y);
  };
  if (min_distance < 1) {
    for (const float* c : candidates) {
      corners.emplace_back(position(c));
      if (max_corners > 0 && static_cast<int>(corners.size()) == max_corners) break;
    }
    return corners;
  }
  // Greedy minimum distance on a grid of min_distance cells.
  const int cell = cvRound(min_distance);
  const int grid_w = (image.cols + cell - 1) / cell, grid_h = (image.rows + cell - 1) / cell;
  std::vector<std::vector<cv::Point2f>> grid(static_cast<std::size_t>(grid_w * grid_h));
  const double min_d2 = min_distance * min_distance;
  for (const float* c : candidates) {
    const cv::Point p = position(c);
    const int xc = p.x / cell, yc = p.y / cell;
    bool good = true;
    for (int yy = std::max(0, yc - 1); good && yy <= std::min(grid_h - 1, yc + 1); ++yy) {
      for (int xx = std::max(0, xc - 1); good && xx <= std::min(grid_w - 1, xc + 1); ++xx) {
        for (const auto& q : grid[static_cast<std::size_t>(yy * grid_w + xx)]) {
          const float dx = static_cast<float>(p.x) - q.x, dy = static_cast<float>(p.y) - q.y;
          if (dx * dx + dy * dy < min_d2) {
            good = false;
            break;
          }
        }
      }
    }
    if (!good) continue;
    grid[static_cast<std::size_t>(yc * grid_w + xc)].emplace_back(p);
    corners.emplace_back(p);
    if (max_corners > 0 && static_cast<int>(corners.size()) == max_corners) break;
  }
  return corners;
}

}  // namespace kestrel
