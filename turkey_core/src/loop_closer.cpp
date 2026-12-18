// SPDX-License-Identifier: Apache-2.0
//
// Loop closure: description, proposal, verification, pose graph. See turkey/loop/loop_closer.hpp.

#include "turkey/loop/loop_closer.hpp"

#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/PinholePose.h>
#include <gtsam/geometry/StereoPoint2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <optional>
#include <sstream>
#include <stdexcept>

#include "turkey/common/logging.hpp"

namespace turkey {
namespace {

gtsam::Key K(int id) {
  return gtsam::Symbol('k', static_cast<std::uint64_t>(id));
}

/// Descriptors farther apart than this (Hamming bits of 256) are never considered a match.
constexpr int kMaxHamming = 64;
/// Only one accepted loop per this many keyframes: consecutive keyframes re-detect the same loop.
constexpr int kMinKeyframesBetweenLoops = 5;

/// The loop's predicted 1σ, as √ of the mean variance of its translation / rotation axes.
void setSigmas(LoopEvent* e, const gtsam::noiseModel::Base& noise) {
  const auto* g = dynamic_cast<const gtsam::noiseModel::Gaussian*>(&noise);
  if (!g) return;
  const gtsam::Vector s = g->sigmas();
  e->sigma_rot = std::sqrt((s.head<3>().squaredNorm()) / 3.0);
  e->sigma_trans = std::sqrt((s.tail<3>().squaredNorm()) / 3.0);
}

}  // namespace

LoopCloser::LoopCloser(const LoopClosureConfig& config, std::shared_ptr<const StereoRig> rig,
                       std::unique_ptr<PlaceRecognizer> recognizer, const MappingConfig& mapping)
    : config_(config),
      mapping_(mapping),
      rig_(std::move(rig)),
      observer_(std::make_unique<PersistenceObserver>(mapping, rig_)),
      recognizer_(std::move(recognizer)) {
  if (mapping_.voxel_enable) voxels_ = std::make_unique<VoxelMap>(mapping_);
  gtsam::ISAM2Params params;
  params.relinearizeThreshold = 0.01;
  params.relinearizeSkip = 1;
  isam_ = std::make_unique<gtsam::ISAM2>(params);
  if (!recognizer_) TLOG_WARN("loop closure: no vocabulary — loop detection disabled");
  if (!config_.synchronous) worker_ = std::thread([this] { workerLoop(); });
  if (!config_.synchronous && voxels_) voxel_worker_ = std::thread([this] { voxelLoop(); });
}

LoopCloser::~LoopCloser() {
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stop_ = true;
  }
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();  // first: it feeds the voxel thread
  {
    std::lock_guard<std::mutex> lock(voxel_queue_mutex_);
    voxel_stop_ = true;
  }
  voxel_cv_.notify_all();
  if (voxel_worker_.joinable()) voxel_worker_.join();
}

// ------------------------------------------------------------------------------------------------
// Threading
// ------------------------------------------------------------------------------------------------

void LoopCloser::addKeyframe(KeyframeInput keyframe) {
  if (config_.synchronous) {
    process(std::move(keyframe));
    return;
  }
  // The caller may reuse its image buffers; keep our own copies.
  keyframe.left = keyframe.left.clone();
  keyframe.right = keyframe.right.clone();
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    queue_.push_back(std::move(keyframe));
  }
  queue_cv_.notify_one();
}

void LoopCloser::workerLoop() {
  for (;;) {
    KeyframeInput kf;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_cv_.wait(lock, [this] { return stop_ || !queue_.empty(); });
      if (stop_ && queue_.empty()) return;
      kf = std::move(queue_.front());
      queue_.pop_front();
      busy_ = true;
    }
    process(std::move(kf));
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      busy_ = false;
    }
    idle_cv_.notify_all();
  }
}

void LoopCloser::waitUntilIdle() {
  if (config_.synchronous) return;
  {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    idle_cv_.wait(lock, [this] { return queue_.empty() && !busy_; });
  }
  // Then every queued scan integrated (a sliced rebuild may still be running: it does not hold
  // anything up, and finalizeVoxels() finishes it).
  std::unique_lock<std::mutex> lock(voxel_queue_mutex_);
  voxel_idle_cv_.wait(lock, [this] { return voxel_queue_.empty() && !voxel_busy_; });
}

void LoopCloser::voxelLoop() {
  bool rebuilding = false;
  for (;;) {
    std::optional<VoxelJob> job;
    {
      std::unique_lock<std::mutex> lock(voxel_queue_mutex_);
      // Nothing to integrate: advance a sliced rebuild, one scan at a time, or sleep.
      if (!rebuilding) {
        voxel_cv_.wait(lock, [this] { return voxel_stop_ || !voxel_queue_.empty(); });
      }
      if (voxel_stop_ && voxel_queue_.empty()) return;
      if (!voxel_queue_.empty()) {
        job = std::move(voxel_queue_.front());
        voxel_queue_.pop_front();
        voxel_busy_ = true;  // (rebuild steps while idle do not count: nothing waits for them)
      }
    }
    using Clock = std::chrono::steady_clock;
    if (job) {
      KeyframeTiming timing;
      timing.t = job->t;
      timing.id = job->id;
      const auto t0 = Clock::now();
      cv::Mat disparity;
      bool computed = false;
      integrateScan(job->id, job->t, [&]() {
        if (!computed) {
          const auto d0 = Clock::now();
          disparity = observer_->disparity(job->left, job->right);
          timing.disparity = std::chrono::duration<double, std::milli>(Clock::now() - d0).count();
          computed = true;
        }
        return disparity;
      });
      timing.voxels =
          std::chrono::duration<double, std::milli>(Clock::now() - t0).count() - timing.disparity;
      const auto r0 = Clock::now();
      stepVoxelRebuild();  // as inline: rebuild progress at least one scan per integrated scan
      timing.rebuild = std::chrono::duration<double, std::milli>(Clock::now() - r0).count();
      std::lock_guard<std::mutex> lock(state_mutex_);
      voxel_timings_[job->id] = timing;
    } else {
      const auto r0 = Clock::now();
      stepVoxelRebuild();
      std::lock_guard<std::mutex> lock(state_mutex_);
      voxel_idle_rebuild_ms_ += std::chrono::duration<double, std::milli>(Clock::now() - r0).count();
    }
    {
      std::lock_guard<std::mutex> lock(voxel_mutex_);
      rebuilding = voxels_->rebuilding();
    }
    {
      std::lock_guard<std::mutex> lock(voxel_queue_mutex_);
      voxel_busy_ = false;
    }
    voxel_idle_cv_.notify_all();
  }
}

gtsam::Pose3 LoopCloser::mapFromOdom() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return T_map_odom_;
}

std::vector<LoopEvent> LoopCloser::loops() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return loops_;
}

std::vector<std::tuple<int, double, gtsam::Pose3>> LoopCloser::keyframePoses(
    bool include_map) const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  std::vector<std::tuple<int, double, gtsam::Pose3>> out;
  out.reserve(optimized_.size());
  for (const auto& [id, pose] : optimized_) {
    if (include_map || id / kSessionIdStride == session_) out.emplace_back(id, times_.at(id), pose);
  }
  return out;
}

bool LoopCloser::relocalized() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return !map_loaded_ || relocalized_;
}

double LoopCloser::relocalizationTime() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return relocalization_t_;
}

// ------------------------------------------------------------------------------------------------
// Maps across sessions (M6)
// ------------------------------------------------------------------------------------------------

void LoopCloser::loadMap(const KeyframeMap& map, bool fixed) {
  if (!records_.empty()) throw std::logic_error("LoopCloser::loadMap: call before any keyframe");
  const auto& K_rig = *rig_->calibration();
  if (std::abs(map.fx - K_rig.fx()) > 1.0 || std::abs(map.baseline - K_rig.baseline()) > 1e-3) {
    TLOG_WARN("map: recorded with fx " << map.fx << ", baseline " << map.baseline
                                       << "; this camera has fx " << K_rig.fx() << ", baseline "
                                       << K_rig.baseline() << " — relocalization may suffer");
  }
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  int max_session = -1;
  for (const auto& k : map.keyframes) {
    Record r{k.id, k.session, k.t, k.T_map_body, KeyframeFeatures{}, PointStates{}};
    r.features.rectified = k.keypoints;
    r.features.descriptors = k.descriptors;
    r.features.points = k.points;
    r.features.angles = k.angles;
    r.features.octaves = k.octaves;
    for (const auto& p : k.points) r.features.with_depth += hasDepth(p);
    r.states = PointStates::fresh(r.features, k.t, mapping_.persistence_expected_lifetime_s);
    if (k.persistence.rows == static_cast<int>(k.points.size())) {  // saved evidence (v2 maps)
      for (int j = 0; j < k.persistence.rows; ++j) {
        r.states.filters[j] = PersistenceFilter::fromState(
            k.t, k.persistence.at<double>(j, 0), k.persistence.at<double>(j, 1),
            k.persistence.at<double>(j, 2), mapping_.persistence_expected_lifetime_s);
      }
    }
    r.stale = k.stale;
    r.changed = k.changed;
    if (recognizer_ && !k.descriptors.empty() && !k.stale) recognizer_->add(k.id, k.descriptors);
    values.insert(K(k.id), k.T_map_body);
    // A fixed map: every keyframe is pinned. Otherwise only the first one fixes the gauge.
    if (fixed || records_.empty()) {
      graph.addPrior(K(k.id), k.T_map_body,
                     gtsam::noiseModel::Isotropic::Sigma(6, fixed ? 1e-4 : 1e-6));
    }
    records_.emplace(k.id, std::move(r));
    max_session = std::max(max_session, k.session);
    std::lock_guard<std::mutex> lock(state_mutex_);
    optimized_[k.id] = k.T_map_body;
    times_[k.id] = k.t;
  }
  for (const auto& e : map.edges) {
    if (!values.exists(K(e.from)) || !values.exists(K(e.to))) continue;
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        K(e.from), K(e.to), e.T_from_to, gtsam::noiseModel::Diagonal::Sigmas(e.sigmas));
    edges_.push_back(e);
  }
  if (!values.empty()) isam_->update(graph, values);
  countPoints();
  map_loaded_ = true;
  loaded_ = map;
  loaded_.keyframes.clear();
  loaded_.edges.clear();
  for (const auto& s : map.sessions) max_session = std::max(max_session, s.index);
  session_ = max_session + 1;
  id_offset_ = session_ * kSessionIdStride;
  TLOG_INFO("map: " << map.keyframes.size() << " keyframes, " << map.edges.size() << " edges, "
                    << map.sessions.size() << " session(s) loaded" << (fixed ? " (fixed)" : "")
                    << "; this is session " << session_);
}

KeyframeMap LoopCloser::exportMap(const std::string& session_name) const {
  if (frozen()) throw std::runtime_error("localization only: the map is frozen, nothing to save");
  KeyframeMap map;
  map.sessions = loaded_.sessions;
  map.vocabulary = loaded_.vocabulary;
  const auto& K_rig = *rig_->calibration();
  map.fx = K_rig.fx();
  map.fy = K_rig.fy();
  map.cx = K_rig.px();
  map.cy = K_rig.py();
  map.baseline = K_rig.baseline();
  std::lock_guard<std::mutex> lock(state_mutex_);
  MapSession current{session_, session_name, 0.0, 0};
  current.points_pruned = persistence_stats_.pruned;
  // Culling (M7): keyframes in id order (older sessions first); a keyframe that repeats the view
  // of an already kept one, over an unchanged area, keeps only its pose.
  const gtsam::Rot3 R_B_C = rig_->bodyToRectifiedLeft().rotation();
  const double cull_angle = mapping_.cull_angle_deg * M_PI / 180.0;
  std::vector<std::pair<gtsam::Point3, gtsam::Point3>> kept;  // camera centre, optical axis
  for (const auto& [id, r] : records_) {
    const auto pose = optimized_.find(id);
    if (pose == optimized_.end()) continue;  // not in the graph (session not relocalized)
    MapKeyframe k;
    k.id = id;
    k.session = r.session;
    k.t = r.t;
    k.T_map_body = pose->second;
    k.stale = r.stale;
    k.changed = r.changed;
    if (r.session == session_) {
      if (current.keyframes++ == 0) current.t_start = r.t;
    }
    const gtsam::Point3 centre = pose->second.translation();
    const gtsam::Point3 axis = (pose->second.rotation() * R_B_C).rotate(gtsam::Point3(0, 0, 1));
    bool culled = false;
    if (mapping_.cull_distance_m > 0 && !r.changed && !r.stale) {
      for (const auto& [c, a] : kept) {
        if ((c - centre).norm() < mapping_.cull_distance_m &&
            std::acos(std::clamp(a.dot(axis), -1.0, 1.0)) < cull_angle) {
          culled = true;
          break;
        }
      }
    }
    if (culled) {
      current.keyframes_culled += r.session == session_;
    } else if (!r.stale) {
      kept.emplace_back(centre, axis);
      // Write only the points that survive, with their filter state.
      std::vector<double> state;
      for (std::size_t j = 0; j < r.features.points.size(); ++j) {
        if (!r.states.pruned.empty() && r.states.pruned[j]) continue;
        k.keypoints.push_back(r.features.rectified[j]);
        k.points.push_back(r.features.points[j]);
        k.descriptors.push_back(r.features.descriptors.row(static_cast<int>(j)));
        if (j < r.features.angles.size()) {
          k.angles.push_back(r.features.angles[j]);
          k.octaves.push_back(r.features.octaves[j]);
        }
        const PersistenceFilter& f = r.states.filters[j];
        state.insert(state.end(), {f.lastTime(), f.logLambda(), f.logPartialEvidence()});
        if (r.session == session_ && hasDepth(r.features.points[j])) ++current.points_added;
      }
      if (!state.empty())
        k.persistence =
            cv::Mat(static_cast<int>(state.size() / 3), 3, CV_64F, state.data()).clone();
    }
    map.keyframes.push_back(std::move(k));
  }
  if (current.keyframes > 0) map.sessions.push_back(current);
  map.edges = edges_;
  return map;
}

void LoopCloser::tryRelocalize(const Record& query, int match_id, double score) {
  const Record& match = records_.at(match_id);
  gtsam::Pose3 T_mc_qc;
  gtsam::Matrix6 cov;
  const int inliers = verify(match.features, query.features, &T_mc_qc, &cov);
  if (inliers < config_.min_inliers) return;
  const gtsam::Pose3& T_B_C = rig_->bodyToRectifiedLeft();
  const gtsam::Pose3 T_mb_qb = T_B_C * T_mc_qc * T_B_C.inverse();
  gtsam::Pose3 T_map_match;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    T_map_match = optimized_.at(match_id);
  }
  // Where this match says the session's odometry frame sits in the map.
  const Hypothesis h{query.id,
                     match_id,
                     inliers,
                     query.t,
                     score,
                     T_mb_qb,
                     T_map_match * T_mb_qb * query.T_odom_body.inverse(),
                     cov};
  // Forget hypotheses older than 10 s: the odometry between them would carry too much drift.
  while (!hypotheses_.empty() && h.t - hypotheses_.front().t > 10.0) hypotheses_.pop_front();
  std::optional<Hypothesis> agreeing;  // a copy: hypotheses_ is cleared below
  for (const auto& o : hypotheses_) {
    const gtsam::Pose3 d = o.T_map_odom.between(h.T_map_odom);
    if (h.t - o.t >= config_.reloc_min_separation_s &&
        d.translation().norm() < config_.reloc_agreement_m &&
        gtsam::Rot3::Logmap(d.rotation()).norm() * 180.0 / M_PI < config_.reloc_agreement_deg) {
      agreeing = o;
      break;
    }
  }
  if (!agreeing) {
    TLOG_DEBUG("relocalization hypothesis: keyframe " << query.id << " ↔ map " << match_id << ", "
                                                      << inliers << " inliers");
    hypotheses_.push_back(h);
    return;
  }

  // Two independent matches agree: insert the session into the map's pose graph, already
  // transformed by the agreed map ← odom, with its odometry edges and the two loop edges.
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  for (const auto& [id, r] : records_) {
    if (r.session == session_) {
      values.insert(K(id), h.T_map_odom * r.T_odom_body);
      addAttitude(&graph, id, r.T_odom_body);
    }
  }
  for (const auto& e : pending_) {
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        K(e.from), K(e.to), e.T_from_to, gtsam::noiseModel::Diagonal::Sigmas(e.sigmas));
    edges_.push_back(e);
  }
  pending_.clear();
  std::vector<LoopEvent> events;
  const Hypothesis& first = *agreeing;
  for (const Hypothesis* x : {&first, &h}) {
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        K(x->match_id), K(x->query_id), x->T_match_query,
        loopNoise(x->covariance, x->T_match_query.translation().norm()));
    edges_.push_back(
        MapEdge{x->match_id, x->query_id, x->T_match_query,
                loopNoise(x->covariance, x->T_match_query.translation().norm())->sigmas(), true});
    events.push_back(LoopEvent{x->query_id, x->match_id, records_.at(x->query_id).t,
                               records_.at(x->match_id).t, x->T_match_query, x->inliers, x->score});
    setSigmas(&events.back(), *loopNoise(x->covariance, x->T_match_query.translation().norm()));
  }
  isam_->update(graph, values);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    relocalized_ = true;
    relocalization_t_ = query.t;
    last_verified_t_ = query.t;
    for (auto& e : events) loops_.push_back(e);
  }
  hypotheses_.clear();
  optimize(5);
  TLOG_INFO("relocalized at t=" << query.t << ": keyframes " << agreeing->query_id << ", "
                                << h.query_id << " ↔ map " << agreeing->match_id << ", "
                                << h.match_id << " (" << h.inliers << " inliers); map ← odom "
                                << T_map_odom_.translation().transpose());
}

// ------------------------------------------------------------------------------------------------
// 1. Description: ORB + stereo depth
// ------------------------------------------------------------------------------------------------

KeyframeFeatures LoopCloser::describe(const cv::Mat& left, const cv::Mat& right) const {
  KeyframeFeatures out;
  if (left.empty()) return out;  // e.g. pose-graph-only use (tests)
  auto orb = cv::ORB::create(config_.orb_features);
  std::vector<cv::KeyPoint> kl, kr;
  cv::Mat dl, dr;
  orb->detectAndCompute(left, cv::noArray(), kl, dl);
  if (kl.empty()) return out;
  if (!right.empty()) orb->detectAndCompute(right, cv::noArray(), kr, dr);

  std::vector<cv::Point2f> pl, pr;
  for (const auto& k : kl) pl.push_back(k.pt);
  for (const auto& k : kr) pr.push_back(k.pt);
  // ORB keypoints sit on the pixel grid of their pyramid level. Sub-pixel refinement matters:
  // with only ~14 px of disparity at 3 m, half a pixel is ~4 % of depth (theory ch. 02).
  const cv::TermCriteria subpix(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.01);
  cv::cornerSubPix(left, pl, cv::Size(3, 3), cv::Size(-1, -1), subpix);
  out.rectified = rig_->rectifyLeft(pl);
  out.descriptors = dl;
  for (const auto& k : kl) {
    out.angles.push_back(k.angle);
    out.octaves.push_back(k.octave);
  }
  out.points.assign(kl.size(), cv::Point3f(std::numeric_limits<float>::quiet_NaN(),
                                           std::numeric_limits<float>::quiet_NaN(),
                                           std::numeric_limits<float>::quiet_NaN()));
  if (kr.empty()) return out;
  const auto rr = rig_->rectifyRight(pr);

  // Rectified stereo: a match lies on (almost) the same row. Bucket right keypoints by row.
  std::map<int, std::vector<int>> rows;
  for (std::size_t j = 0; j < rr.size(); ++j)
    rows[static_cast<int>(std::lround(rr[j].y))].push_back(static_cast<int>(j));
  const double max_disparity = rig_->focalLength() * rig_->baseline() / 0.2;
  std::vector<int> match_left;           // left keypoint index of each stereo match
  std::vector<cv::Point2f> match_right;  // matched right keypoint (raw pixels)
  for (std::size_t i = 0; i < out.rectified.size(); ++i) {
    const cv::Point2f& p = out.rectified[i];
    int best = -1, best_d = kMaxHamming + 1, second_d = 256;
    const int row = static_cast<int>(std::lround(p.y));
    for (int r = row - 2; r <= row + 2; ++r) {
      const auto it = rows.find(r);
      if (it == rows.end()) continue;
      for (const int j : it->second) {
        const double disparity = p.x - rr[j].x;
        if (disparity <= 0.5 || disparity > max_disparity || std::abs(rr[j].y - p.y) > 2.0)
          continue;
        const int d =
            static_cast<int>(cv::norm(dl.row(static_cast<int>(i)), dr.row(j), cv::NORM_HAMMING));
        if (d < best_d) {
          second_d = best_d;
          best_d = d;
          best = j;
        } else if (d < second_d) {
          second_d = d;
        }
      }
    }
    if (best < 0 || best_d > 50 || best_d > config_.ratio_test * second_d) continue;
    match_left.push_back(static_cast<int>(i));
    match_right.push_back(pr[best]);
  }
  if (match_left.empty()) return out;

  // Refine each stereo match to sub-pixel accuracy with Lucas–Kanade, starting from the matched
  // right keypoint. A refinement that moves more than 2 px means the descriptor match was wrong.
  std::vector<cv::Point2f> from, to = match_right;
  for (const int i : match_left) from.push_back(pl[i]);
  std::vector<uchar> status;
  std::vector<float> err;
  cv::calcOpticalFlowPyrLK(left, right, from, to, status, err, cv::Size(11, 11), 1, subpix,
                           cv::OPTFLOW_USE_INITIAL_FLOW);
  const auto to_rect = rig_->rectifyRight(to);
  for (std::size_t m = 0; m < match_left.size(); ++m) {
    if (!status[m] || cv::norm(to[m] - match_right[m]) > 2.0) continue;
    const cv::Point2f& p = out.rectified[match_left[m]];
    if (std::abs(to_rect[m].y - p.y) > 1.0) continue;  // must stay on the epipolar row
    const auto X =
        rig_->triangulate(gtsam::StereoPoint2(p.x, to_rect[m].x, 0.5 * (p.y + to_rect[m].y)));
    if (!X || X->z() < 0.2 || X->z() > 20.0) continue;
    out.points[match_left[m]] = cv::Point3f(static_cast<float>(X->x()), static_cast<float>(X->y()),
                                            static_cast<float>(X->z()));
    ++out.with_depth;
  }
  return out;
}

// ------------------------------------------------------------------------------------------------
// 4. Geometric verification: descriptor matching + PnP-RANSAC
// ------------------------------------------------------------------------------------------------

int LoopCloser::verify(const KeyframeFeatures& match, const KeyframeFeatures& query,
                       gtsam::Pose3* T_matchcam_querycam, gtsam::Matrix6* covariance) const {
  if (match.with_depth < config_.min_inliers || query.descriptors.empty()) return 0;
  // Candidate side: only keypoints with a 3D position can anchor PnP.
  std::vector<int> index;
  cv::Mat train;
  for (std::size_t i = 0; i < match.points.size(); ++i) {
    if (!hasDepth(match.points[i])) continue;
    index.push_back(static_cast<int>(i));
    train.push_back(match.descriptors.row(static_cast<int>(i)));
  }
  cv::BFMatcher matcher(cv::NORM_HAMMING);
  std::vector<std::vector<cv::DMatch>> knn;
  matcher.knnMatch(query.descriptors, train, knn, 2);
  std::vector<cv::Point3f> object;
  std::vector<cv::Point2f> image;
  for (const auto& m : knn) {
    if (m.empty() || m[0].distance > kMaxHamming) continue;
    if (m.size() > 1 && m[0].distance > config_.ratio_test * m[1].distance) continue;
    object.push_back(match.points[index[m[0].trainIdx]]);
    image.push_back(query.rectified[m[0].queryIdx]);
  }
  if (static_cast<int>(object.size()) < config_.min_inliers) return 0;

  const auto& Kc = *rig_->calibration();
  const cv::Mat Kmat =
      (cv::Mat_<double>(3, 3) << Kc.fx(), 0, Kc.px(), 0, Kc.fy(), Kc.py(), 0, 0, 1);
  cv::Mat rvec, tvec;
  std::vector<int> inliers;
  const bool ok = cv::solvePnPRansac(object, image, Kmat, cv::noArray(), rvec, tvec, false, 200,
                                     static_cast<float>(config_.pnp_reprojection_px), 0.99, inliers,
                                     cv::SOLVEPNP_EPNP);
  if (!ok || static_cast<int>(inliers.size()) < config_.min_inliers) return 0;
  // Refine on the inliers (Levenberg–Marquardt from the EPnP solution).
  std::vector<cv::Point3f> obj_in;
  std::vector<cv::Point2f> img_in;
  for (const int i : inliers) {
    obj_in.push_back(object[i]);
    img_in.push_back(image[i]);
  }
  cv::solvePnP(obj_in, img_in, Kmat, cv::noArray(), rvec, tvec, true, cv::SOLVEPNP_ITERATIVE);

  // OpenCV returns the transform taking match-camera points into the query camera.
  cv::Mat Rcv;
  cv::Rodrigues(rvec, Rcv);
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  cv::cv2eigen(Rcv, R);
  cv::cv2eigen(tvec, t);
  const gtsam::Pose3 T_query_match{gtsam::Rot3(R), gtsam::Point3(t)};
  *T_matchcam_querycam = T_query_match.inverse();
  if (covariance) {
    // Information of the query camera's pose from every inlier: reprojection Jacobian J (2×6,
    // GTSAM tangent, query camera frame) weighted by W = (σ_px² I + J_p Σ_p J_pᵀ)⁻¹, where Σ_p is
    // the stereo depth uncertainty of the 3D point along its ray (σ_z = z² σ_d / (f b)).
    const gtsam::PinholePose<gtsam::Cal3_S2> camera(
        *T_matchcam_querycam,
        boost::make_shared<gtsam::Cal3_S2>(Kc.fx(), Kc.fy(), 0.0, Kc.px(), Kc.py()));
    const double fb = Kc.fx() * Kc.baseline();
    const double s_px2 = config_.loop_pixel_sigma * config_.loop_pixel_sigma;
    gtsam::Matrix6 H = gtsam::Matrix6::Zero();
    for (const auto& p : obj_in) {
      const gtsam::Point3 P(p.x, p.y, p.z);
      gtsam::Matrix26 Jx;
      gtsam::Matrix23 Jp;
      try {
        camera.project(P, Jx, Jp);
      } catch (const gtsam::CheiralityException&) {
        continue;
      }
      const double sz = P.z() * P.z() * config_.loop_disparity_sigma / fb;
      const gtsam::Vector3 ray = P / P.z();
      const gtsam::Matrix2 S = s_px2 * gtsam::Matrix2::Identity() +
                               Jp * (sz * sz * ray * ray.transpose()) * Jp.transpose();
      H += Jx.transpose() * S.inverse() * Jx;
    }
    // Camera frame → body frame: T_mb_qb = T_B_C · T_mc_qc · T_C_B, so a right perturbation ξ of
    // the camera pose is Ad(T_B_C) ξ of the body pose.
    const gtsam::Matrix6 Ad = rig_->bodyToRectifiedLeft().AdjointMap();
    *covariance = Ad * H.inverse() * Ad.transpose();
  }
  return static_cast<int>(inliers.size());
}

gtsam::SharedNoiseModel LoopCloser::loopNoise(const std::optional<gtsam::Matrix6>& cov,
                                              double length_m) const {
  if (!config_.loop_covariance_from_pnp || !cov || !cov->allFinite()) {
    return gtsam::noiseModel::Diagonal::Sigmas(
        (gtsam::Vector6() << gtsam::Vector3::Constant(config_.loop_sigma_rot),
         gtsam::Vector3::Constant(config_.loop_sigma_trans))
            .finished());
  }
  gtsam::Matrix6 C = *cov;
  const double fr = config_.loop_sigma_floor_rot;
  const double ft2 = config_.loop_sigma_floor_trans * config_.loop_sigma_floor_trans +
                     std::pow(config_.loop_sigma_per_meter * length_m, 2);
  C.diagonal() += (gtsam::Vector6() << fr * fr, fr * fr, fr * fr, ft2, ft2, ft2).finished();
  return gtsam::noiseModel::Gaussian::Covariance(0.5 * (C + C.transpose()));
}

void LoopCloser::addAttitude(gtsam::NonlinearFactorGraph* graph, int id,
                             const gtsam::Pose3& T_odom_body) const {
  if (config_.attitude_sigma <= 0) return;
  // Up, as the VIO sees it in the body frame; the map frame is gravity-aligned (its z is up).
  const gtsam::Unit3 up_body(T_odom_body.rotation().unrotate(gtsam::Point3(0, 0, 1)));
  graph->emplace_shared<gtsam::Pose3AttitudeFactor>(
      K(id), gtsam::Unit3(0, 0, 1), gtsam::noiseModel::Isotropic::Sigma(2, config_.attitude_sigma),
      up_body);
}

// ------------------------------------------------------------------------------------------------
// 5. Pose graph
// ------------------------------------------------------------------------------------------------

MapEdge LoopCloser::odometryEdge(const Record& from, const Record& to) const {
  const double scale = std::sqrt(static_cast<double>(std::max(1, to.odometry_span)));
  const gtsam::Vector6 sigmas =
      (gtsam::Vector6() << gtsam::Vector3::Constant(config_.odometry_sigma_rot * scale),
       gtsam::Vector3::Constant(config_.odometry_sigma_trans * scale))
          .finished();
  return MapEdge{from.id, to.id, from.T_odom_body.between(to.T_odom_body), sigmas, false};
}

void LoopCloser::addOdometryNode(const Record& r) {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values values;
  if (last_id_ < 0 || records_.at(last_id_).session != r.session) {
    // The first keyframe anchors the map frame (= odometry frame at the start).
    graph.addPrior(K(r.id), r.T_odom_body, gtsam::noiseModel::Isotropic::Sigma(6, 1e-6));
    values.insert(K(r.id), r.T_odom_body);
  } else {
    const Record& prev = records_.at(last_id_);
    const gtsam::Pose3 relative = prev.T_odom_body.between(r.T_odom_body);
    const MapEdge edge = odometryEdge(prev, r);
    graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        K(last_id_), K(r.id), relative, gtsam::noiseModel::Diagonal::Sigmas(edge.sigmas));
    edges_.push_back(edge);
    addAttitude(&graph, r.id, r.T_odom_body);
    // Initial guess: chain the relative motion onto the previous OPTIMIZED pose.
    gtsam::Pose3 prev_map;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      prev_map = optimized_.at(last_id_);
    }
    values.insert(K(r.id), prev_map * relative);
  }
  isam_->update(graph, values);
}

bool LoopCloser::addLoopConstraint(int match_id, int query_id, const gtsam::Pose3& T_match_query,
                                   gtsam::SharedNoiseModel noise) {
  if (!noise) noise = loopNoise(std::nullopt);
  gtsam::NonlinearFactorGraph graph;
  // Plain Gaussian on purpose. A robust kernel (Cauchy/Huber) here would treat a GENUINE loop
  // after a long drift — residual of many sigmas — as an outlier and ignore it: exactly the loops
  // that matter most (found by test_loop_closure: 0.77 m of drift stayed uncorrected). Wrong or
  // imprecise loops are caught by verification and by the consistency check below instead.
  graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(K(match_id), K(query_id), T_match_query,
                                                           noise);
  const gtsam::ISAM2Result result = isam_->update(graph, gtsam::Values());
  // The map file keeps per-axis sigmas (a reloaded map uses this diagonal approximation).
  edges_.push_back(MapEdge{match_id, query_id, T_match_query, noise->sigmas(), true});
  optimize(5);  // a loop can move many poses: let iSAM2 relinearize a few times

  // Consistency check: AFTER optimization, a correct loop agrees with the odometry and with the
  // other loops, so little of its error is left. A loop that still disagrees strongly is wrong or
  // imprecise (seen on TUM-VI: right place, but 0.2–0.4 m off, often from distant points) and is
  // removed again. Checking after — not before — optimizing keeps genuine loops that correct a
  // large drift: their pre-optimization error is large, their post-optimization error is not.
  const double chi2 = 2.0 * graph.at(0)->error(isam_->calculateEstimate());
  if (chi2 <= config_.loop_max_chi2) return true;
  edges_.pop_back();
  gtsam::FactorIndices remove;
  remove.push_back(result.newFactorsIndices.at(0));
  isam_->update(gtsam::NonlinearFactorGraph(), gtsam::Values(), remove);
  optimize(5);
  TLOG_INFO("loop " << match_id << " ↔ " << query_id << " rejected by the pose graph: chi² " << chi2
                    << " > " << config_.loop_max_chi2 << " after optimization");
  return false;
}

void LoopCloser::optimize(int iterations) {
  for (int i = 0; i < iterations; ++i) isam_->update();
  const gtsam::Values estimate = isam_->calculateEstimate();
  std::lock_guard<std::mutex> lock(state_mutex_);
  for (const auto& [id, record] : records_) {
    if (estimate.exists(K(id))) optimized_[id] = estimate.at<gtsam::Pose3>(K(id));
  }
  if (last_id_ >= 0 && optimized_.count(last_id_)) {
    T_map_odom_ = optimized_.at(last_id_) * records_.at(last_id_).T_odom_body.inverse();
  }
}

// ------------------------------------------------------------------------------------------------
// Per-keyframe pipeline (steps 1–5)
// ------------------------------------------------------------------------------------------------

std::vector<LoopCloser::KeyframeTiming> LoopCloser::keyframeTimings() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  std::vector<KeyframeTiming> out = timings_;
  for (auto& kt : out) {  // the voxel thread's share (threaded mode)
    const auto v = voxel_timings_.find(kt.id);
    if (v == voxel_timings_.end()) continue;
    kt.disparity += v->second.disparity;
    kt.voxels += v->second.voxels;
    kt.rebuild += v->second.rebuild;
  }
  return out;
}

std::string LoopCloser::voxelTimingJson() const {
  if (!voxels_) return "{}";
  std::lock_guard<std::mutex> lock(voxel_mutex_);
  const auto& tt = voxels_->totalTiming();
  std::ostringstream o;
  o << "{\"scans\": " << voxels_->scans() << ", \"rays_s\": " << tt.rays_ms / 1000
    << ", \"update_s\": " << tt.update_ms / 1000 << ", \"changes_s\": " << tt.changes_ms / 1000
    << ", \"maintenance_s\": " << tt.maintenance_ms / 1000 << ", \"endpoints\": " << tt.endpoints
    << ", \"free_cells\": " << tt.free_cells << "}";
  return o.str();
}

double LoopCloser::voxelIdleRebuildSeconds() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return voxel_idle_rebuild_ms_ / 1000.0;
}

void LoopCloser::process(KeyframeInput kf) {
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  auto mark = start;
  const auto lap = [&mark]() {  // milliseconds since the previous lap
    const auto now = Clock::now();
    const double ms = std::chrono::duration<double, std::milli>(now - mark).count();
    mark = now;
    return ms;
  };
  KeyframeTiming timing;
  timing.t = kf.t;
  const int id = id_offset_ + kf.id;
  timing.id = id;
  Record record{id, session_, kf.t, kf.T_odom_body, describe(kf.left, kf.right), PointStates{}};
  record.odometry_span = kf.odometry_span;
  timing.describe = lap();
  record.states =
      PointStates::fresh(record.features, kf.t, mapping_.persistence_expected_lifetime_s);
  const bool first_of_session = last_id_ < 0 || records_.at(last_id_).session != session_;
  if (inGraph()) {
    addOdometryNode(record);
  } else if (!first_of_session) {
    pending_.push_back(odometryEdge(records_.at(last_id_), record));  // joins at relocalization
  }
  records_.emplace(id, record);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    times_[id] = kf.t;
  }
  const int previous_id = first_of_session ? -1 : last_id_;
  last_id_ = id;
  optimize(0);
  timing.graph = lap();
  detectLoop(records_.at(id), previous_id);
  timing.detect = lap();
  // Persistence and the voxel map both need Q's dense disparity: compute it at most once.
  cv::Mat disparity;
  bool computed = false;
  const std::function<cv::Mat()> lazy = [&]() {
    if (!computed) {
      const auto t0 = Clock::now();
      disparity = observer_->disparity(kf.left, kf.right);
      timing.disparity = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
      computed = true;
    }
    return disparity;
  };
  updatePersistence(id, kf.left, lazy);
  timing.persistence = lap() - timing.disparity;  // whichever stage asks first pays for it
  const bool scan_due = voxels_ && inGraph() && !frozen() && voxelScanDue(kf.t, kf.T_odom_body);
  if (voxel_worker_.joinable()) {
    // Threaded: the voxel thread integrates it (and computes its own disparity).
    if (scan_due) {
      {
        std::lock_guard<std::mutex> lock(voxel_queue_mutex_);
        voxel_queue_.push_back({id, kf.t, kf.left, kf.right});
      }
      voxel_cv_.notify_one();
    }
    lap();
  } else {
    const double disparity_before_voxels = timing.disparity;
    if (scan_due) integrateScan(id, kf.t, lazy);
    timing.voxels = lap() - (timing.disparity - disparity_before_voxels);
    stepVoxelRebuild();
    timing.rebuild = lap();
  }
  refreshMapPoints(kf.t);
  countPoints();
  timing.map_points = lap();
  timing.total = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  std::lock_guard<std::mutex> lock(state_mutex_);
  timings_.push_back(timing);
}

// ------------------------------------------------------------------------------------------------
// Dense voxel map (M8)
// ------------------------------------------------------------------------------------------------

bool LoopCloser::voxelScanDue(double t, const gtsam::Pose3& T_odom_body) {
  const double dt = t - last_voxel_t_;
  if (dt < mapping_.voxel_period_s) return false;
  // By motion: a scan from (nearly) the same viewpoint adds little but costs a full integration.
  const bool by_motion = mapping_.voxel_min_distance_m > 0 || mapping_.voxel_min_angle_deg > 0;
  if (by_motion && last_voxel_pose_ && dt < mapping_.voxel_max_interval_s - 1e-6) {
    const gtsam::Pose3 delta = last_voxel_pose_->between(T_odom_body);
    const bool moved =
        (mapping_.voxel_min_distance_m > 0 &&
         delta.translation().norm() >= mapping_.voxel_min_distance_m) ||
        (mapping_.voxel_min_angle_deg > 0 &&
         delta.rotation().axisAngle().second >= mapping_.voxel_min_angle_deg * M_PI / 180.0);
    if (!moved) return false;
  }
  last_voxel_t_ = t;
  last_voxel_pose_ = T_odom_body;
  return true;
}

void LoopCloser::integrateScan(int id, double t, const std::function<cv::Mat()>& disparity) {
  gtsam::Pose3 T_map_body;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    T_map_body = optimized_.at(id);
  }
  const cv::Mat d = disparity();
  if (d.empty()) return;
  const auto cloud = VoxelMap::cloudFromDisparity(d, *rig_, mapping_.voxel_depth_step);
  {
    std::lock_guard<std::mutex> lock(voxel_mutex_);
    const auto events = voxels_->integrate(t, T_map_body * rig_->bodyToRectifiedLeft(), cloud, id);
    events_.insert(events_.end(), events.begin(), events.end());
    integration_ms_.push_back(voxels_->lastIntegrationMs());
  }
  maybeRebuildVoxels(t, false);
}

void LoopCloser::maybeRebuildVoxels(double t, bool force) {
  if (!voxels_ || frozen()) return;
  {
    std::lock_guard<std::mutex> lock(voxel_mutex_);  // (finalizeVoxels() may call from outside)
    if (!force && t - last_rebuild_check_t_ < 5.0) return;
    last_rebuild_check_t_ = t;
  }
  std::vector<std::pair<int, gtsam::Pose3>> poses;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (const auto& [id, pose] : optimized_)
      poses.emplace_back(id, pose * rig_->bodyToRectifiedLeft());
  }
  std::lock_guard<std::mutex> lock(voxel_mutex_);
  const double max_t = mapping_.voxel_rebuild_translation_m;
  const double max_r = mapping_.voxel_rebuild_rotation_deg * M_PI / 180.0;
  const bool slicing = mapping_.voxel_rebuild_scans_per_keyframe > 0;
  double dt = 0, dr = 0;
  bool stale = false;
  if (voxels_->rebuilding()) {
    // A sliced rebuild is running. Still at the current poses: let it continue (or, at the end
    // of a run, finish its remaining scans now). A newer loop correction moved them on: restart
    // at the new poses rather than finish a map that would need rebuilding again.
    voxels_->rebuildTargetChange(poses, &dt, &dr);
    stale = dt >= max_t || dr >= max_r;
    if (!stale && !force) return;
    if (!stale) {
      voxels_->rebuildStep(std::numeric_limits<int>::max());
      ++rebuilds_;
      TLOG_INFO("voxel map rebuilt (" << voxels_->scans() << " scans), finished at the end");
    } else if (!force && slicing) {
      voxels_->beginRebuild(poses);
      rebuild_started_ = std::chrono::steady_clock::now();
      TLOG_INFO("voxel map: restarting the rebuild of " << voxels_->scans()
                                                         << " scans (newer correction, " << dt
                                                         << " m)");
      return;
    }
  }
  voxels_->poseChange(poses, &dt, &dr);
  if (!stale && dt < max_t && dr < max_r) return;
  // Loop corrections moved keyframes since they were integrated: walls would double. Re-integrate
  // every scan at its corrected pose (theory ch. 10 §8): sliced over the next keyframes
  // (stepVoxelRebuild), or at once at the end of a run / when slicing is off.
  if (!force && slicing) {
    voxels_->beginRebuild(poses);
    rebuild_started_ = std::chrono::steady_clock::now();
    TLOG_INFO("voxel map: rebuilding "
              << voxels_->scans() << " scans in the background (correction up to " << dt << " m)");
    return;
  }
  const auto t0 = std::chrono::steady_clock::now();
  voxels_->rebuild(poses);
  ++rebuilds_;
  last_rebuild_s_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  TLOG_INFO("voxel map rebuilt ("
            << voxels_->scans() << " scans, correction up to " << dt << " m) in "
            << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count()
            << " s");
}

void LoopCloser::stepVoxelRebuild() {
  if (!voxels_) return;
  std::lock_guard<std::mutex> lock(voxel_mutex_);
  if (!voxels_->rebuilding()) return;
  if (voxels_->rebuildStep(mapping_.voxel_rebuild_scans_per_keyframe)) {
    ++rebuilds_;
    last_rebuild_s_ =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - rebuild_started_).count();
    TLOG_INFO("voxel map rebuilt (" << voxels_->scans() << " scans), sliced over "
                                    << last_rebuild_s_ << " s");
  }
}

void LoopCloser::finalizeVoxels() {
  maybeRebuildVoxels(0.0, true);
}

LoopCloser::VoxelSnapshot LoopCloser::voxelSnapshot() {
  VoxelSnapshot s;
  if (!voxels_) return s;
  std::lock_guard<std::mutex> lock(voxel_mutex_);
  s.occupied = voxels_->occupiedVoxels();
  s.grid = voxels_->projectGrid();
  s.events.swap(events_);
  s.voxel_size = voxels_->resolution();
  s.integration_ms = voxels_->lastIntegrationMs();
  s.scans = voxels_->scans();
  s.appeared = voxels_->appeared();
  s.disappeared = voxels_->disappeared();
  s.rebuilds = rebuilds_;
  s.timing = voxels_->lastTiming();
  s.timing_total = voxels_->totalTiming();
  s.tracked_voxels = voxels_->trackedVoxels();
  s.stored_points = voxels_->storedPoints();
  s.tree_bytes = voxels_->treeBytes();
  s.last_rebuild_s = last_rebuild_s_;
  s.integration_history_ms = integration_ms_;
  return s;
}

void LoopCloser::saveVoxels(const std::string& path) const {
  if (!voxels_) return;
  std::lock_guard<std::mutex> lock(voxel_mutex_);
  voxels_->save(path);
}

void LoopCloser::loadVoxels(const std::string& path) {
  if (!voxels_) return;
  std::lock_guard<std::mutex> lock(voxel_mutex_);
  voxels_->load(path);
}

void LoopCloser::refreshMapPoints(double t) {
  if (t - last_points_t_ < 2.0) return;  // visualization only: every ~2 s is plenty
  last_points_t_ = t;
  std::vector<MapPoint> pts;
  const gtsam::Pose3& T_B_C = rig_->bodyToRectifiedLeft();
  std::lock_guard<std::mutex> lock(state_mutex_);
  for (const auto& [id, r] : records_) {
    const auto pose = optimized_.find(id);
    if (pose == optimized_.end() || r.stale) continue;
    if (frozen() && r.session == session_) continue;  // the frozen map only
    const gtsam::Pose3 T_map_cam = pose->second * T_B_C;
    for (std::size_t j = 0; j < r.features.points.size(); j += 2) {  // every 2nd: plenty to see
      const auto& p = r.features.points[j];
      if (!hasDepth(p)) continue;
      pts.push_back({T_map_cam.transformFrom(gtsam::Point3(p.x, p.y, p.z)),
                     static_cast<float>(r.states.filters[j].posterior(t))});
    }
  }
  map_points_.swap(pts);
}

std::vector<LoopCloser::MapPoint> LoopCloser::mapPoints() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return map_points_;
}

std::optional<std::unordered_set<int>> LoopCloser::localCandidates(int id) {
  if (config_.local_search_radius_m <= 0) return std::nullopt;
  if (++queries_since_global_ >= config_.local_search_global_every) {
    queries_since_global_ = 0;
    return std::nullopt;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  const auto query = optimized_.find(id);
  if (query == optimized_.end()) return std::nullopt;
  const gtsam::Rot3& R_B_C = rig_->bodyToRectifiedLeft().rotation();
  const auto axis = [&R_B_C](const gtsam::Pose3& T) {
    return (T.rotation() * R_B_C).rotate(gtsam::Point3(0, 0, 1));
  };
  const gtsam::Point3 c_q = query->second.translation();
  const gtsam::Point3 a_q = axis(query->second);
  const double r2 = config_.local_search_radius_m * config_.local_search_radius_m;
  const double min_cos = std::cos(config_.local_search_max_angle_deg * M_PI / 180.0);
  std::unordered_set<int> near;
  for (const auto& [other, T] : optimized_) {
    if (other == id || (T.translation() - c_q).squaredNorm() > r2) continue;
    if (axis(T).dot(a_q) < min_cos) continue;
    near.insert(other);
  }
  return near;
}

void LoopCloser::detectLoop(const Record& record, int previous_id) {
  const int id = record.id;

  if (!recognizer_ || record.features.descriptors.empty()) return;
  recognizer_->add(id, record.features.descriptors);
  if (previous_id < 0) return;

  // 2. Propose: best keyframe not in this session's recent past (before relocalization: only
  // keyframes of the loaded map), score normalized by the query's own neighbour.
  const double recent_cut = record.t - config_.exclude_recent_s;
  const bool relocalizing = !inGraph();
  // Once in the map, only keyframes near where the pose graph puts us (local search), except
  // for a periodic global query.
  const auto local = relocalizing ? std::nullopt : localCandidates(id);
  const auto candidates = recognizer_->query(
      record.features.descriptors, 1, [this, recent_cut, relocalizing, &local](int other) {
        if (local && !local->count(other)) return true;
        const Record& r = records_.at(other);
        // (Localization only, too: loops within the session correct its drift where it leaves
        // the map; its keyframes never join the saved map.)
        return r.session == session_ && (relocalizing || r.t > recent_cut);
      });
  const double neighbour = recognizer_->score(id, previous_id);
  if (candidates.empty() || neighbour < 0.01) {
    consistent_count_ = 0;
    return;
  }
  const PlaceCandidate& best = candidates.front();
  const double normalized = best.score / neighbour;
  if (normalized < config_.min_bow_score) {
    consistent_count_ = 0;
    last_candidate_ = -1;
    return;
  }
  // Not yet in the map: relocalization instead of loop closure (geometric agreement of two
  // matches replaces temporal consistency).
  if (relocalizing) {
    tryRelocalize(record, best.id, normalized);
    return;
  }
  // 3. Temporal consistency: the same place (± a few keyframes) for consecutive queries.
  consistent_count_ = (last_candidate_ >= 0 && std::abs(best.id - last_candidate_) <= 5)
                          ? consistent_count_ + 1
                          : 1;
  last_candidate_ = best.id;
  if (consistent_count_ < config_.temporal_consistency) return;
  if (!loops_.empty() && id - loops_.back().query_id < kMinKeyframesBetweenLoops) return;

  // 4. Verify geometrically.
  const Record& match = records_.at(best.id);
  gtsam::Pose3 T_mc_qc;
  gtsam::Matrix6 loop_cov;
  const int inliers = verify(match.features, record.features, &T_mc_qc, &loop_cov);
  if (inliers < config_.min_inliers) {
    TLOG_DEBUG("loop candidate " << best.id << " → " << id << " rejected (" << inliers
                                 << " PnP inliers)");
    return;
  }
  // Camera-to-camera → body-to-body: T_mb_qb = T_B_C · T_mc_qc · T_C_B.
  const gtsam::Pose3& T_B_C = rig_->bodyToRectifiedLeft();
  const gtsam::Pose3 T_mb_qb = T_B_C * T_mc_qc * T_B_C.inverse();

  // 5. Pose graph.
  const auto loop_noise = loopNoise(loop_cov, T_mb_qb.translation().norm());
  if (config_.loop_covariance_from_pnp && config_.loop_max_sigma_trans > 0) {
    LoopEvent probe;
    setSigmas(&probe, *loop_noise);
    if (probe.sigma_trans > config_.loop_max_sigma_trans) {
      TLOG_DEBUG("loop " << best.id << " → " << id << " too uncertain (σ " << probe.sigma_trans
                         << " m): not used");
      return;
    }
  }
  if (!addLoopConstraint(best.id, id, T_mb_qb, loop_noise)) {
    consistent_count_ = 0;
    return;
  }
  LoopEvent event{id, best.id, record.t, match.t, T_mb_qb, inliers, normalized};
  setSigmas(&event, *loop_noise);
  last_verified_t_ = record.t;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    loops_.push_back(event);
  }
  TLOG_INFO("loop closed: keyframe " << id << " (t=" << record.t << ") ↔ " << best.id
                                     << " (t=" << match.t << "), " << inliers << " inliers, score "
                                     << normalized << ", correction "
                                     << T_map_odom_.translation().norm() << " m");
  consistent_count_ = 0;
}

// ------------------------------------------------------------------------------------------------
// Lifelong mapping (M7): persistence of map points
// ------------------------------------------------------------------------------------------------

void LoopCloser::updatePersistence(int id, const cv::Mat& left,
                                   const std::function<cv::Mat()>& disparity_of) {
  if (!mapping_.persistence_enable || !inGraph() || frozen()) return;
  Record& q = records_.at(id);
  // A pose error looks exactly like a changed world: only observe shortly after the pose was
  // verified against the map (theory ch. 09 §8).
  if (last_verified_t_ < 0 || q.t - last_verified_t_ > mapping_.persistence_max_unverified_s)
    return;
  // Each point accepts one update per persistence_min_interval_s anyway: observing at every
  // keyframe (10 Hz) would compute disparity and descriptors for nothing.
  if (q.t - last_persistence_t_ < mapping_.persistence_period_s) return;
  last_persistence_t_ = q.t;

  const gtsam::Rot3 R_B_C = rig_->bodyToRectifiedLeft().rotation();
  const double max_angle = mapping_.persistence_max_angle_deg * M_PI / 180.0;
  gtsam::Pose3 T_map_q;
  std::vector<std::tuple<double, int, gtsam::Pose3>> near;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    T_map_q = optimized_.at(id);
    const gtsam::Point3 axis_q = (T_map_q.rotation() * R_B_C).rotate(gtsam::Point3(0, 0, 1));
    for (const auto& [rid, pose] : optimized_) {
      if (rid == id) continue;
      const Record& r = records_.at(rid);
      if (r.stale || r.states.with_depth == 0) continue;
      if (r.session == session_ && r.t > q.t - config_.exclude_recent_s) continue;  // too recent
      const double dist = (pose.translation() - T_map_q.translation()).norm();
      if (dist > mapping_.persistence_max_distance_m) continue;
      const gtsam::Point3 axis = (pose.rotation() * R_B_C).rotate(gtsam::Point3(0, 0, 1));
      if (std::acos(std::clamp(axis.dot(axis_q), -1.0, 1.0)) > max_angle) continue;
      near.emplace_back(dist, rid, pose);
    }
  }
  if (near.empty()) return;
  const std::size_t k = std::min<std::size_t>(near.size(), mapping_.persistence_neighbors);
  std::partial_sort(near.begin(), near.begin() + static_cast<long>(k), near.end(),
                    [](const auto& a, const auto& b) { return std::get<0>(a) < std::get<0>(b); });
  const cv::Mat disparity = disparity_of();

  PersistenceStats stats;
  for (std::size_t i = 0; i < k; ++i) {
    const int rid = std::get<1>(near[i]);
    Record& m = records_.at(rid);
    observer_->observe(q.t, T_map_q, q.features, left, disparity, std::get<2>(near[i]), &m.features,
                       &m.states, &stats);
    if (m.states.pruned_count > mapping_.stale_keyframe_fraction * m.states.with_depth) {
      m.stale = true;  // its scene has mostly gone: no longer a place to recognize
      if (recognizer_) recognizer_->remove(rid);
      TLOG_DEBUG("map: keyframe " << rid << " is stale (" << m.states.pruned_count << " of "
                                  << m.states.with_depth << " points pruned)");
    }
  }
  if (stats.observations() >= 20) {
    q.changed =
        stats.missed + stats.seen_through > mapping_.changed_fraction * stats.observations();
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  persistence_stats_ += stats;
}

PersistenceStats LoopCloser::persistenceStats() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return persistence_stats_;
}

void LoopCloser::countPoints() {
  int alive = 0, pruned = 0;
  for (const auto& [id, r] : records_) {  // records_ belongs to the processing thread
    pruned += r.states.pruned_count;
    alive += r.states.with_depth - r.states.pruned_count;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  points_alive_ = alive;
  points_pruned_ = pruned;
}

void LoopCloser::pointCounts(int* alive, int* pruned) const {
  // Counted by the processing thread after each keyframe: records_ must not be read from here
  // (other threads, e.g. the node's map publisher, call this while keyframes are processed).
  std::lock_guard<std::mutex> lock(state_mutex_);
  *alive = points_alive_;
  *pruned = points_pruned_;
}

}  // namespace turkey
