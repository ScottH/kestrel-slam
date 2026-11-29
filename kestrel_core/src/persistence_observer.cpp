// SPDX-License-Identifier: Apache-2.0
//
// Persistence observations from revisits. See kestrel/mapping/persistence_observer.hpp.

#include "kestrel/mapping/persistence_observer.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

namespace kestrel {
namespace {

constexpr int kMaxHamming = 64;  ///< same as loop verification: farther is never a match
constexpr float kBorderPx = 5.0f;

}  // namespace

PointStates PointStates::fresh(const KeyframeFeatures& features, double t, double lifetime_s) {
  PointStates s;
  s.filters.assign(features.points.size(), PersistenceFilter(t, lifetime_s));
  s.pruned.assign(features.points.size(), 0);
  for (const auto& p : features.points) s.with_depth += hasDepth(p);
  return s;
}

PersistenceStats& PersistenceStats::operator+=(const PersistenceStats& o) {
  keyframes_checked += o.keyframes_checked;
  detected += o.detected;
  missed += o.missed;
  seen_through += o.seen_through;
  occluded += o.occluded;
  no_depth += o.no_depth;
  pruned += o.pruned;
  return *this;
}

PersistenceObserver::PersistenceObserver(const MappingConfig& config,
                                         std::shared_ptr<const StereoRig> rig)
    : config_(config), rig_(std::move(rig)) {}

cv::Mat PersistenceObserver::disparity(const cv::Mat& left_raw, const cv::Mat& right_raw) const {
  if (left_raw.empty() || right_raw.empty()) return cv::Mat();
  const cv::Mat left = rig_->rectifyLeftImage(left_raw), right = rig_->rectifyRightImage(right_raw);
  // Semi-global matching (3-way, the fast variant): far denser than block matching, which left
  // holes exactly where it mattered (points over holes only get weaker, descriptor-only evidence).
  const int block = 5;
  auto sgbm = cv::StereoSGBM::create(/*minDisparity=*/0, /*numDisparities=*/64, block,
                                     8 * block * block, 32 * block * block, /*disp12MaxDiff=*/1,
                                     /*preFilterCap=*/31, /*uniquenessRatio=*/10,
                                     /*speckleWindowSize=*/100, /*speckleRange=*/2,
                                     cv::StereoSGBM::MODE_SGBM_3WAY);
  cv::Mat raw16, out;
  sgbm->compute(left, right, raw16);
  raw16.convertTo(out, CV_32F, 1.0 / 16.0);  // fixed point ×16 → pixels; invalid become ≤ 0
  return out;
}

float PersistenceObserver::disparityAt(const cv::Mat& disparity, float u, float v) const {
  const int cu = static_cast<int>(std::lround(u)), cv_ = static_cast<int>(std::lround(v));
  float values[9];
  int n = 0;
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int x = cu + dx, y = cv_ + dy;
      if (x < 0 || y < 0 || x >= disparity.cols || y >= disparity.rows) continue;
      const float d = disparity.at<float>(y, x);
      if (d > 0.5f) values[n++] = d;
    }
  }
  if (n < 3) return 0.0f;  // too few valid neighbours: treat as no depth
  std::nth_element(values, values + n / 2, values + n);
  return values[n / 2];
}

void PersistenceObserver::observe(double t, const gtsam::Pose3& T_map_query,
                                  const KeyframeFeatures& query, const cv::Mat& query_left_raw,
                                  const cv::Mat& query_disparity, const gtsam::Pose3& T_map_mapkf,
                                  KeyframeFeatures* mapkf, PointStates* states,
                                  PersistenceStats* stats) const {
  const auto& K = *rig_->calibration();
  const double fb = K.fx() * K.baseline();
  const gtsam::Pose3& T_B_C = rig_->bodyToRectifiedLeft();
  const gtsam::Pose3 T_map_cq = T_map_query * T_B_C, T_map_cm = T_map_mapkf * T_B_C;
  const gtsam::Pose3 T_cq_cm = T_map_cq.between(T_map_cm);
  const gtsam::Point3 cq = T_map_cq.translation(), cm = T_map_cm.translation();
  const double max_view = config_.persistence_max_view_change_deg * M_PI / 180.0;
  const double w = query_disparity.empty() ? 2 * K.px() : query_disparity.cols;
  const double h = query_disparity.empty() ? 2 * K.py() : query_disparity.rows;

  // Query keypoints on a coarse grid, for "is there a matching descriptor nearby?".
  const float r = static_cast<float>(config_.persistence_match_radius_px);
  const int cell = std::max(8, static_cast<int>(std::ceil(r)));
  const int gw = static_cast<int>(w) / cell + 1, gh = static_cast<int>(h) / cell + 1;
  std::vector<std::vector<int>> grid(static_cast<std::size_t>(gw * gh));
  for (int k = 0; k < static_cast<int>(query.rectified.size()); ++k) {
    const auto& p = query.rectified[k];
    const int gx = static_cast<int>(p.x) / cell, gy = static_cast<int>(p.y) / cell;
    if (gx >= 0 && gy >= 0 && gx < gw && gy < gh) grid[gy * gw + gx].push_back(k);
  }
  auto matchesNearby = [&](float u, float v, const cv::Mat& descriptor) {
    const int gx = static_cast<int>(u) / cell, gy = static_cast<int>(v) / cell;
    for (int y = std::max(0, gy - 1); y <= std::min(gh - 1, gy + 1); ++y) {
      for (int x = std::max(0, gx - 1); x <= std::min(gw - 1, gx + 1); ++x) {
        for (const int k : grid[y * gw + x]) {
          const auto& p = query.rectified[k];
          if ((p.x - u) * (p.x - u) + (p.y - v) * (p.y - v) > r * r) continue;
          if (cv::norm(descriptor, query.descriptors.row(k), cv::NORM_HAMMING) <= kMaxHamming) {
            return true;
          }
        }
      }
    }
    return false;
  };

  ++stats->keyframes_checked;
  // In-plane rotation of the image between M and Q (camera roll), for the keypoint orientation:
  // M's x axis seen in Q.
  const gtsam::Matrix3 R_qm = T_cq_cm.rotation().matrix();
  const float roll_deg = static_cast<float>(std::atan2(R_qm(1, 0), R_qm(0, 0)) * 180.0 / M_PI);
  const bool guided = !query_left_raw.empty() && mapkf->angles.size() == mapkf->points.size();

  struct Pending {
    std::size_t j;
    double p_miss;
    cv::Point2f uv;  // rectified pixel in Q
    int octave;
    float angle;
  };
  std::vector<Pending> pending;
  for (std::size_t j = 0; j < mapkf->points.size(); ++j) {
    const cv::Point3f& pc = mapkf->points[j];
    if (!hasDepth(pc) || states->pruned[j]) continue;
    if (t - states->filters[j].lastTime() < config_.persistence_min_interval_s) continue;

    // 1. Should Q see it?
    const gtsam::Point3 p_cm(pc.x, pc.y, pc.z);
    const gtsam::Point3 p_cq = T_cq_cm.transformFrom(p_cm);
    if (p_cq.z() < 0.2 || p_cq.z() > 15.0) continue;
    const float u = static_cast<float>(K.fx() * p_cq.x() / p_cq.z() + K.px());
    const float v = static_cast<float>(K.fy() * p_cq.y() / p_cq.z() + K.py());
    if (u < kBorderPx || v < kBorderPx || u > w - kBorderPx || v > h - kBorderPx) continue;
    const gtsam::Point3 p_map = T_map_cm.transformFrom(p_cm);
    const gtsam::Point3 ray_m = p_map - cm, ray_q = p_map - cq;
    const double ratio = ray_q.norm() / ray_m.norm();
    const double view =
        std::acos(std::clamp(ray_m.dot(ray_q) / (ray_m.norm() * ray_q.norm()), -1.0, 1.0));
    if (view > max_view || ratio < 0.5 || ratio > 2.0) continue;

    // 2. What is at that pixel now?
    const double z_hat = p_cq.z();
    const float d = query_disparity.empty() ? 0.0f : disparityAt(query_disparity, u, v);
    double p_miss = config_.persistence_miss_probability;
    if (d > 0.0f) {
      const double z = fb / d;
      const double tol = 3.0 * config_.persistence_disparity_sigma_px * z_hat * z_hat / fb + 0.05;
      if (z < z_hat - tol) {
        ++stats->occluded;  // something in front: no evidence either way
        continue;
      }
      if (z > z_hat + tol) {  // the surface where the point was is gone
        ++stats->seen_through;
        // Decided (missed), with its own, much smaller "missed although present" probability.
        pending.push_back({j, -config_.persistence_miss_probability_seen_through, {u, v}, 0, 0.0f});
        continue;
      }
    } else {
      ++stats->no_depth;
      p_miss = config_.persistence_miss_probability_no_depth;
    }
    // Scale: one ORB octave per factor 1.2 of distance change.
    const int octave =
        guided ? std::clamp(static_cast<int>(std::lround(mapkf->octaves[j] +
                                                         std::log(1.0 / ratio) / std::log(1.2))),
                            0, 7)
               : 0;
    pending.push_back({j, p_miss, {u, v}, octave, guided ? mapkf->angles[j] + roll_deg : 0.0f});
  }

  // Guided descriptors at the predicted positions (raw image of Q), one ORB call for all.
  std::vector<int> match(pending.size(), -1);  // -1 no descriptor, 0 no match, 1 match
  if (guided) {
    std::vector<cv::Point2f> rect;
    std::vector<std::size_t> index;
    for (std::size_t i = 0; i < pending.size(); ++i) {
      if (pending[i].p_miss < 0) continue;  // seen through: no descriptor needed
      rect.push_back(pending[i].uv);
      index.push_back(i);
    }
    const auto raw = rig_->unrectifyLeft(rect);
    // The prediction is good to a pixel or two (pose and point errors), and a binary descriptor
    // changes noticeably over that distance, so the best of the predicted position and four
    // neighbours 2 px away is used.
    static const cv::Point2f kOffsets[] = {{0, 0}, {2, 0}, {-2, 0}, {0, 2}, {0, -2}};
    std::vector<cv::KeyPoint> kps;
    for (std::size_t n = 0; n < raw.size(); ++n) {
      const Pending& pd = pending[index[n]];
      for (const auto& o : kOffsets) {
        kps.emplace_back(raw[n] + o, 31.0f * std::pow(1.2f, static_cast<float>(pd.octave)),
                         pd.angle, 0.0f, pd.octave, static_cast<int>(index[n]));
      }
    }
    if (!kps.empty()) {
      cv::Mat desc;
      cv::ORB::create()->compute(query_left_raw, kps, desc);  // may drop keypoints at the border
      std::vector<int> best(pending.size(), 256);
      for (int n = 0; n < static_cast<int>(kps.size()); ++n) {
        const std::size_t i = static_cast<std::size_t>(kps[n].class_id);
        const int dist = static_cast<int>(cv::norm(
            desc.row(n), mapkf->descriptors.row(static_cast<int>(pending[i].j)), cv::NORM_HAMMING));
        best[i] = std::min(best[i], dist);
        match[i] = best[i] <= kMaxHamming ? 1 : 0;
      }
    }
  }

  // 3. Update, and prune when the point has most likely gone.
  for (std::size_t i = 0; i < pending.size(); ++i) {
    const Pending& pd = pending[i];
    bool detected = false;
    double p_miss = -pd.p_miss;  // seen through (encoded as a negative probability)
    if (pd.p_miss >= 0) {
      p_miss = pd.p_miss;
      if (guided) {
        if (match[i] < 0) continue;  // no descriptor (image border): no observation
        // ... or Q's own detector found it nearby (cheap, and catches larger position errors).
        detected = match[i] == 1 ||
                   matchesNearby(pd.uv.x, pd.uv.y, mapkf->descriptors.row(static_cast<int>(pd.j)));
      } else {
        detected = matchesNearby(pd.uv.x, pd.uv.y, mapkf->descriptors.row(static_cast<int>(pd.j)));
      }
      ++(detected ? stats->detected : stats->missed);
    }
    PersistenceFilter& filter = states->filters[pd.j];
    filter.update(detected, t, p_miss, config_.persistence_false_alarm_probability);
    if (filter.posterior(t) < config_.persistence_prune_threshold) {
      states->pruned[pd.j] = 1;
      ++states->pruned_count;
      ++stats->pruned;
      mapkf->points[pd.j] = cv::Point3f(std::nanf(""), std::nanf(""), std::nanf(""));
    }
  }
}

}  // namespace kestrel
