// SPDX-License-Identifier: Apache-2.0
//
// kestrel/frontend/corner_detector.hpp — Shi–Tomasi corners, cache-friendly.
//
// cv::goodFeaturesToTrack computes the min-eigenvalue response over the whole image at once. At
// 848×480 its intermediate float images (~5 MB) overflow a laptop's L3 cache and the response
// takes ~11 ms, against ~2.5 ms at 848×240 (docs/performance.md). detectCorners computes the same
// response in horizontal strips that stay in cache (each strip overlaps its neighbours by the
// filters' reach, so the values match to float rounding, ~1e-8 of the maximum), then selects
// corners exactly as OpenCV 4.6's goodFeaturesToTrack does.
#pragma once

#include <opencv2/core.hpp>
#include <vector>

namespace kestrel {

/// Drop-in for cv::goodFeaturesToTrack(image, corners, max_corners, quality_level, min_distance,
/// mask) with blockSize 3, gradientSize 3 and no Harris. `strip_rows` ≤ 0 or ≥ the image height
/// computes the response in one piece (then the result equals OpenCV's exactly).
std::vector<cv::Point2f> detectCorners(const cv::Mat& image, int max_corners, double quality_level,
                                       double min_distance, const cv::Mat& mask = cv::Mat(),
                                       int strip_rows = 64);

/// The min-eigenvalue response (cv::cornerMinEigenVal, blockSize 3, ksize 3), strip by strip.
void minEigenResponse(const cv::Mat& image, cv::Mat* response, int strip_rows = 64);

}  // namespace kestrel
