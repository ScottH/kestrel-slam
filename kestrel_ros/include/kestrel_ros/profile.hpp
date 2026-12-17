// SPDX-License-Identifier: Apache-2.0
// Per-stage timing of the node (M10 profiling): where a frame's time goes.
//
// The node records one FrameTiming per processed frame (front end, smoother, the rest of the
// SLAM system, publishing) and the loop closer one KeyframeTiming per keyframe. At the end of a
// run both are written as CSV next to the results, and summarized (median / p95 / mean per stage)
// in node_stats.json. Stages are wall-clock milliseconds on the thread that ran them.
#pragma once

#include <algorithm>
#include <cstddef>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace kestrel_ros {

struct FrameTiming {
  double t = 0.0;  ///< frame time (s)
  bool keyframe = false;
  int queued = 0;  ///< frames waiting behind this one when it was taken
  double preprocess = 0, track = 0, detect = 0, stereo = 0;  ///< front end (FrontendStats)
  double frontend = 0;                                       ///< front-end total
  double solve = 0;                                          ///< smoother update (keyframes)
  double estimator = 0;  ///< the estimator's whole turn (solve + bookkeeping)
  /// Front end + estimator + inline loop closure. With estimator.pipelined the estimator runs
  /// beside the next frame's front end, so the stages overlap (see `worker` in node_stats.json).
  double slam = 0;
  double publish = 0;  ///< odometry, TF, status, images (and covariance request)
  double total = 0;    ///< slam + publish: the frame's compute time
};

/// Median, 95th percentile and mean of `values` ({0, 0, 0} when empty).
struct Spread {
  double median = 0, p95 = 0, mean = 0;
};

inline Spread spread(std::vector<double> values) {
  Spread s;
  if (values.empty()) return s;
  std::sort(values.begin(), values.end());
  const auto at = [&values](double p) {
    return values[static_cast<std::size_t>(p * static_cast<double>(values.size() - 1))];
  };
  s.median = at(0.5);
  s.p95 = at(0.95);
  double sum = 0;
  for (double v : values) sum += v;
  s.mean = sum / static_cast<double>(values.size());
  return s;
}

/// `{"name": {"median": .., "p95": .., "mean": ..}, ...}` for each (name, values) pair.
inline std::string spreadJson(
    const std::vector<std::pair<std::string, std::vector<double>>>& stages,
    const std::string& indent) {
  std::ostringstream js;
  js << "{";
  for (std::size_t i = 0; i < stages.size(); ++i) {
    const Spread s = spread(stages[i].second);
    js << (i ? "," : "") << "\n"
       << indent << "  \"" << stages[i].first << "\": {\"median\": " << s.median
       << ", \"p95\": " << s.p95 << ", \"mean\": " << s.mean << "}";
  }
  js << "\n" << indent << "}";
  return js.str();
}

}  // namespace kestrel_ros
