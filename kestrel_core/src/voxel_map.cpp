// SPDX-License-Identifier: Apache-2.0
//
// Dense occupancy with change detection on OctoMap. See kestrel/mapping/voxel_map.hpp.

#include "kestrel/mapping/voxel_map.hpp"

#include <octomap/OcTree.h>

#ifdef __GLIBC__
#include <malloc.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <future>
#include <limits>
#include <map>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace kestrel {
namespace {

double logit(double p) {
  return std::log(p / (1.0 - p));
}

enum State : uint8_t { kUnknown = 0, kFree = 1, kOccupied = 2 };

}  // namespace

struct VoxelMap::Track {
  State state = kUnknown;                                        ///< confirmed
  State candidate = kUnknown;                                    ///< what the log-odds says now
  double since = 0.0;                                            ///< when the candidate started
  int scans = 0;                                                 ///< scans the candidate has held
  double changed_at = -std::numeric_limits<double>::infinity();  ///< last confirmed transition
  double pending_since = -1.0;  ///< ≥ 0: confirmed free, "disappeared" not reported yet
  double touched = 0.0;         ///< last scan that touched it
};

struct VoxelMap::Tracks {
  std::unordered_map<octomap::OcTreeKey, Track, octomap::OcTreeKey::KeyHash> map;
};

VoxelMap::VoxelMap(const MappingConfig& config)
    : config_(config),
      tree_(std::make_unique<octomap::OcTree>(config.voxel_size_m)),
      tracks_(std::make_unique<Tracks>()) {
  tree_->setProbHit(config.voxel_hit_probability);
  tree_->setProbMiss(config.voxel_miss_probability);
  tree_->setClampingThresMin(config.voxel_clamp_min);
  tree_->setClampingThresMax(config.voxel_clamp_max);
}

VoxelMap::~VoxelMap() = default;

std::vector<cv::Point3f> VoxelMap::cloudFromDisparity(const cv::Mat& disparity,
                                                      const StereoRig& rig, int step) {
  std::vector<cv::Point3f> out;
  if (disparity.empty()) return out;
  const auto& K = *rig.calibration();
  const double fb = K.fx() * K.baseline();
  for (int v = step; v < disparity.rows - step; v += step) {
    const float* row = disparity.ptr<float>(v);
    for (int u = step; u < disparity.cols - step; u += step) {
      const float d = row[u];
      if (d <= 0.5f) continue;
      // Flying pixels: at a depth discontinuity stereo returns depths in between the two
      // surfaces, which would create obstacles in mid-air. Require agreement with neighbours.
      const float l = row[u - step], r = row[u + step];
      const float up = disparity.at<float>(v - step, u), dn = disparity.at<float>(v + step, u);
      if (std::abs(l - d) > 1.0f || std::abs(r - d) > 1.0f || std::abs(up - d) > 1.0f ||
          std::abs(dn - d) > 1.0f) {
        continue;
      }
      const double z = fb / d;
      if (z < 0.3) continue;
      out.emplace_back(static_cast<float>((u - K.px()) * z / K.fx()),
                       static_cast<float>((v - K.py()) * z / K.fy()), static_cast<float>(z));
    }
  }
  return out;
}

std::vector<cv::Point3f> VoxelMap::reduceCloud(const std::vector<cv::Point3f>& points,
                                               double cell) {
  std::unordered_set<int64_t> seen;
  seen.reserve(points.size());
  std::vector<cv::Point3f> out;
  out.reserve(points.size() / 2);
  const double inv = 1.0 / cell;
  for (const auto& p : points) {
    // 21 bits per axis: ±1 M cells, far beyond any depth range at centimetre cells.
    const auto q = [inv](float v) {
      return static_cast<int64_t>(std::floor(v * inv)) & ((int64_t{1} << 21) - 1);
    };
    const int64_t key = (q(p.x) << 42) | (q(p.y) << 21) | q(p.z);
    if (seen.insert(key).second) out.push_back(p);
  }
  return out;
}

std::vector<ChangeEvent> VoxelMap::integrate(double t, const gtsam::Pose3& T_map_cam,
                                             const std::vector<cv::Point3f>& points_cam,
                                             int scan_id) {
  const auto t0 = std::chrono::steady_clock::now();
  auto reduced = reduceCloud(points_cam, 0.5 * config_.voxel_size_m);
  auto events = apply(t, T_map_cam, reduced, true);
  timing_.points = points_cam.size();
  const auto t1 = std::chrono::steady_clock::now();
  if (++scans_since_maintenance_ >= 10) {
    maintain();
    // Exploration state seen too rarely to confirm (a voxel crossed by one or two rays at the
    // edge of the view) would stay forever: after 30 s untouched it is dropped, and the voxel's
    // class stands. Only UNKNOWN → x tracks: real changes are few and keep theirs.
    auto& tracks = tracks_->map;
    for (auto it = tracks.begin(); it != tracks.end();) {
      const bool stale = it->second.state == kUnknown && it->second.pending_since < 0 &&
                         t - it->second.touched > 30.0;
      it = stale ? tracks.erase(it) : std::next(it);
    }
  }
  timing_.maintenance_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
  if (scan_id >= 0) {
    Scan s{scan_id, T_map_cam, {}};
    s.points_mm.reserve(reduced.size());
    for (const auto& p : reduced) {
      // Scale points beyond ±32 m back along their ray (direction preserved).
      const float m = std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)});
      const float k = m > 32.0f ? 32.0f / m : 1.0f;
      s.points_mm.emplace_back(static_cast<int16_t>(std::lround(p.x * k * 1000.0f)),
                               static_cast<int16_t>(std::lround(p.y * k * 1000.0f)),
                               static_cast<int16_t>(std::lround(p.z * k * 1000.0f)));
    }
    scans_.push_back(std::move(s));
  }
  last_ms_ =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  total_.rays_ms += timing_.rays_ms;
  total_.update_ms += timing_.update_ms;
  total_.changes_ms += timing_.changes_ms;
  total_.maintenance_ms += timing_.maintenance_ms;
  total_.points += timing_.points;
  total_.endpoints += timing_.endpoints;
  total_.free_cells += timing_.free_cells;
  return events;
}

std::vector<cv::Point3f> VoxelMap::Scan::points() const {
  std::vector<cv::Point3f> out;
  out.reserve(points_mm.size());
  for (const auto& p : points_mm) out.emplace_back(p[0] * 1e-3f, p[1] * 1e-3f, p[2] * 1e-3f);
  return out;
}

void VoxelMap::maintain() {
  tree_->updateInnerOccupancy();
  tree_->prune();
  scans_since_maintenance_ = 0;
#ifdef __GLIBC__
  // Each scan allocates and frees large temporary key sets (~285 k keys on EuRoC's machine
  // hall) between long-lived octree nodes; glibc then keeps the freed memory instead of
  // returning it (measured on MH_04: 511 MB live, 899 MB freed but kept, RSS 1.56 GB).
  // malloc_trim() gives free pages back to the OS, also from the middle of the heap.
  malloc_trim(0);
#endif
}

std::size_t VoxelMap::trackedVoxels() const {
  return tracks_->map.size();
}

std::size_t VoxelMap::storedPoints() const {
  std::size_t n = 0;
  for (const auto& s : scans_) n += s.points_mm.size();
  return n;
}

std::size_t VoxelMap::treeNodes() const {
  return tree_->size();
}

std::size_t VoxelMap::treeBytes() const {
  return tree_->memoryUsage();
}

std::vector<ChangeEvent> VoxelMap::apply(double t, const gtsam::Pose3& T_map_cam,
                                         const std::vector<cv::Point3f>& points_cam, bool events) {
  // Points into the map frame; OctoMap casts rays from the camera centre.
  octomap::Pointcloud cloud;
  cloud.reserve(points_cam.size());
  for (const auto& p : points_cam) {
    const gtsam::Point3 q = T_map_cam.transformFrom(gtsam::Point3(p.x, p.y, p.z));
    cloud.push_back(static_cast<float>(q.x()), static_cast<float>(q.y()),
                    static_cast<float>(q.z()));
  }
  const gtsam::Point3 o = T_map_cam.translation();
  const octomap::point3d origin(static_cast<float>(o.x()), static_cast<float>(o.y()),
                                static_cast<float>(o.z()));
  // Which voxels did this scan see free, and which occupied? OctoMap's computeUpdate() answers
  // that, but with two refinements it lacks, the key sets are built here from its primitives:
  //  * DISCRETE: endpoints falling into the same voxel are merged and one ray is cast per
  //    endpoint voxel (as computeDiscreteUpdate does): on real depth images — smooth surfaces,
  //    many pixels per voxel far away — that removes most of the ray casting;
  //  * the FREE part of each ray stops `kFreeMarginVoxels` short of its endpoint. A ray that
  //    grazes a surface (the floor far away) otherwise passes through the surface voxels next to
  //    where it ends and "confirms" them free; seen head-on later they "appear" — a false change.
  //  * Beyond max_integration_range_m a ray only clears space up to the limit (stereo depth error
  //    grows with z²) and inserts no endpoint.
  const auto t_start = std::chrono::steady_clock::now();
  constexpr double kFreeMarginVoxels = 2.0;
  const double res = config_.voxel_size_m, max_range = config_.max_integration_range_m;
  octomap::KeySet endpoints;
  for (const auto& p : cloud) {
    octomap::OcTreeKey key;
    if (tree_->coordToKeyChecked(p, key)) endpoints.insert(key);
  }
  // Ray casting is read-only on the tree and independent per endpoint: it runs on up to
  // kRayChunks threads (it was over half of the integration time on EuRoC's machine hall: ~12 k
  // rays crossing ~285 k free voxels per scan). Each thread takes a contiguous SECTOR of
  // azimuth around the camera: rays of different sectors share voxels only near the camera, so
  // the per-thread key sets barely overlap and merging them costs little (interleaved chunks
  // overlapped almost completely, and merging made it slower than one thread). The chunk count is
  // FIXED and the keys are sorted, so results do not depend on the core count.
  std::vector<std::pair<float, octomap::OcTreeKey>> by_angle;
  by_angle.reserve(endpoints.size());
  for (const auto& key : endpoints) {
    const octomap::point3d d = tree_->keyToCoord(key) - origin;
    by_angle.emplace_back(std::atan2(d.y(), d.x()), key);
  }
  std::sort(by_angle.begin(), by_angle.end(), [](const auto& a, const auto& b) {
    if (a.first != b.first) return a.first < b.first;
    return a.second[0] != b.second[0]   ? a.second[0] < b.second[0]
           : a.second[1] != b.second[1] ? a.second[1] < b.second[1]
                                        : a.second[2] < b.second[2];
  });
  auto pack = [](const octomap::OcTreeKey& k) {
    return (static_cast<uint64_t>(k[0]) << 32) | (static_cast<uint64_t>(k[1]) << 16) | k[2];
  };
  auto cast = [&](std::size_t c) {
    std::vector<uint64_t>& free_keys = ray_free_[c];
    std::vector<uint64_t>& occupied_keys = ray_occupied_[c];
    free_keys.clear();
    occupied_keys.clear();
    octomap::KeyRay ray;
    const std::size_t begin = by_angle.size() * c / kRayChunks;
    const std::size_t end_i = by_angle.size() * (c + 1) / kRayChunks;
    for (std::size_t i = begin; i < end_i; ++i) {
      const octomap::OcTreeKey& key = by_angle[i].second;
      const octomap::point3d end = tree_->keyToCoord(key);
      octomap::point3d dir = end - origin;
      const double range = dir.norm();
      if (range < 1e-6) continue;
      dir /= static_cast<float>(range);
      const bool inside = range <= max_range;
      if (inside) occupied_keys.push_back(pack(key));
      const double free_to = inside ? range - kFreeMarginVoxels * res : max_range;
      if (free_to <= 0) continue;
      if (tree_->computeRayKeys(origin, origin + dir * static_cast<float>(free_to), ray)) {
        for (const auto& k : ray) free_keys.push_back(pack(k));
      }
    }
    std::sort(free_keys.begin(), free_keys.end());
    free_keys.erase(std::unique(free_keys.begin(), free_keys.end()), free_keys.end());
    std::sort(occupied_keys.begin(), occupied_keys.end());
    occupied_keys.erase(std::unique(occupied_keys.begin(), occupied_keys.end()),
                        occupied_keys.end());
  };
  {
    std::vector<std::future<void>> jobs;
    for (std::size_t c = 1; c < kRayChunks; ++c)
      jobs.push_back(std::async(std::launch::async, cast, c));
    cast(0);
    for (auto& j : jobs) j.get();
  }
  // Merge the sorted chunks (sectors barely overlap, so this is close to linear), then a hit
  // wins over a pass: free = free − occupied.
  auto merge = [](std::vector<uint64_t>* parts, std::vector<uint64_t>* out) {
    out->clear();
    for (std::size_t c = 0; c < kRayChunks; ++c) {
      const auto mid = static_cast<std::ptrdiff_t>(out->size());
      out->insert(out->end(), parts[c].begin(), parts[c].end());
      std::inplace_merge(out->begin(), out->begin() + mid, out->end());
    }
    out->erase(std::unique(out->begin(), out->end()), out->end());
  };
  merge(ray_occupied_, &merged_occupied_);
  merge(ray_free_, &merged_free_);
  {
    auto keep = merged_free_.begin();
    auto occ = merged_occupied_.begin();
    for (auto it = merged_free_.begin(); it != merged_free_.end(); ++it) {
      while (occ != merged_occupied_.end() && *occ < *it) ++occ;
      if (occ != merged_occupied_.end() && *occ == *it) continue;
      *keep++ = *it;
    }
    merged_free_.erase(keep, merged_free_.end());
  }
  auto unpack = [](uint64_t v) {
    return octomap::OcTreeKey(static_cast<octomap::key_type>(v >> 32),
                              static_cast<octomap::key_type>((v >> 16) & 0xffff),
                              static_cast<octomap::key_type>(v & 0xffff));
  };
  std::vector<octomap::OcTreeKey> free_cells, occupied_cells;
  free_cells.reserve(merged_free_.size());
  occupied_cells.reserve(merged_occupied_.size());
  for (const uint64_t v : merged_free_) free_cells.push_back(unpack(v));
  for (const uint64_t v : merged_occupied_) occupied_cells.push_back(unpack(v));
  timing_.endpoints = endpoints.size();
  timing_.free_cells = free_cells.size();
  const auto t_rays = std::chrono::steady_clock::now();

  // The class of every touched voxel BEFORE this scan changes it. A voxel without change state
  // ("track") is steady: its confirmed state is its class (from a loaded map: the previous
  // session's, so changes across sessions are detected too).
  const double l_occ = logit(config_.voxel_occupied_threshold);
  const double l_free = logit(config_.voxel_free_threshold);
  auto& tracks = tracks_->map;
  auto classOf = [&](double l) { return l > l_occ ? kOccupied : (l < l_free ? kFree : kUnknown); };
  // One descent per voxel: find its LEAF (full depth), read the class it had, update it in place
  // with OctoMap's own clamped update, read the class it has now. A voxel that is new, or inside
  // a pruned block, goes through updateNode(), which creates / expands the nodes. (Three tree
  // walks per voxel before: classify, update, classify; ~166 k free voxels per scan.) Inner nodes
  // are refreshed every few scans (maintain()), not here: all queries read leaves, and the
  // refresh walks the whole tree, so per scan it grew with the map.
  const unsigned depth = tree_->getTreeDepth();
  auto leaf = [&](const octomap::OcTreeKey& key) -> octomap::OcTreeNode* {
    octomap::OcTreeNode* node = tree_->getRoot();
    for (int d = static_cast<int>(depth) - 1; node && d >= 0; --d) {
      const unsigned child = octomap::computeChildIdx(key, d);
      if (!tree_->nodeChildExists(node, child)) return nullptr;  // new, or a pruned block
      node = tree_->getNodeChild(node, child);
    }
    return node;
  };
  const float l_hit = tree_->getProbHitLog(), l_miss = tree_->getProbMissLog();
  struct Touch {
    octomap::OcTreeKey key;
    State before, now;
  };
  std::vector<Touch> touched;
  touched.reserve(free_cells.size() + occupied_cells.size());
  for (const auto* set : {&free_cells, &occupied_cells}) {
    const bool hit = set == &occupied_cells;
    for (const auto& key : *set) {
      octomap::OcTreeNode* node = leaf(key);
      State before;
      if (node) {
        before = classOf(node->getLogOdds());
        tree_->updateNodeLogOdds(node, hit ? l_hit : l_miss);  // clamped
      } else {
        const octomap::OcTreeNode* old = tree_->search(key);  // a pruned block, or nothing
        before = old ? classOf(old->getLogOdds()) : kUnknown;
        node = tree_->updateNode(key, hit, true);
      }
      touched.push_back({key, before, classOf(node->getLogOdds())});
    }
  }
  const auto t_update = std::chrono::steady_clock::now();

  // Hysteresis + dwell on every voxel this scan touched. Not during a rebuild (events = false):
  // nothing changed in the world, and re-applying every scan at once (dwell can never pass)
  // would create change state for millions of voxels — on MH_04 that churn left ~650 MB of
  // freed-but-held heap after each rebuild.
  std::vector<ChangeEvent> out;
  std::vector<octomap::OcTreeKey> settled;
  if (!events) touched.clear();
  for (const auto& [key, before, now] : touched) {
    {
      auto found = tracks.find(key);
      if (found == tracks.end()) {
        if (now == before) continue;  // steady: nothing to track
        // Its class changes: from now on it needs state; the confirmed state is the class it had.
        Track tr;
        tr.state = tr.candidate = before;
        found = tracks.emplace(key, tr).first;
      }
      Track& tr = found->second;
      tr.touched = t;
      if (now == kUnknown || now == tr.state) {
        tr.candidate = tr.state;  // back in (or never left) the confirmed state's band
        // Steady again: drop the state once the octree's class says the same thing. Occupied
        // voxels keep it 30 s, until they count as an ESTABLISHED surface (nearSurface()).
        if (now == tr.state && tr.pending_since < 0 &&
            (tr.state != kOccupied || t - tr.changed_at > 30.0)) {
          settled.push_back(key);
        }
        continue;
      }
      if (now != tr.candidate) {
        tr.candidate = now;
        tr.since = t;
        tr.scans = 1;
      } else {
        ++tr.scans;
      }
      if (t - tr.since < config_.change_dwell_s || tr.scans < 3) continue;
      if (events && tr.state != kUnknown) {  // UNKNOWN → anything is exploration, not change
        if (now == kOccupied) {
          // Appeared — unless an ESTABLISHED surface was right here: then the surface only
          // looks shifted (depth noise, a few cm of pose error between sessions).
          if (!nearSurface(key, t, true)) {
            const octomap::point3d c = tree_->keyToCoord(key);
            out.push_back({t, gtsam::Point3(c.x(), c.y(), c.z()), true});
            ++appeared_;
          }
        } else {
          tr.pending_since = t;  // decided below, once its neighbourhood is empty
        }
      }
      tr.state = now;
      tr.changed_at = t;
      if (now == kOccupied) tr.pending_since = -1.0;
    }
  }
  for (const auto& key : settled) tracks.erase(key);
  // Disappeared: only once no occupied voxel is left within the neighbourhood. A removed object
  // empties it within seconds; a surface that just jitters never does (and expires).
  if (events) {
    for (auto it = pending_.begin(); it != pending_.end();) {
      const auto found = tracks.find(*it);
      if (found == tracks.end()) {
        it = pending_.erase(it);
        continue;
      }
      Track& tr = found->second;
      if (tr.pending_since < 0 || tr.state != kFree || t - tr.pending_since > 30.0) {
        tr.pending_since = -1.0;
        it = pending_.erase(it);
      } else if (!nearSurface(*it, t, false)) {
        const octomap::point3d c = tree_->keyToCoord(*it);
        out.push_back({t, gtsam::Point3(c.x(), c.y(), c.z()), false});
        ++disappeared_;
        tr.pending_since = -1.0;
        it = pending_.erase(it);
      } else {
        ++it;
      }
    }
    for (const auto* set : {&free_cells, &occupied_cells}) {
      for (const auto& key : *set) {
        const auto it = tracks.find(key);
        if (it != tracks.end() && it->second.pending_since == t) pending_.insert(key);
      }
    }
  }
  const auto t_end = std::chrono::steady_clock::now();
  timing_.rays_ms = std::chrono::duration<double, std::milli>(t_rays - t_start).count();
  timing_.update_ms = std::chrono::duration<double, std::milli>(t_update - t_rays).count();
  timing_.changes_ms = std::chrono::duration<double, std::milli>(t_end - t_update).count();
  return out;
}

bool VoxelMap::nearSurface(const octomap::OcTreeKey& key, double t, bool established) const {
  // Any confirmed-occupied voxel within change_neighborhood_m (other than this one)? For
  // "appeared", only ESTABLISHED ones count: occupied for longer than 30 s, so the other voxels
  // of an object appearing together do not hide each other.
  const int n = static_cast<int>(std::ceil(config_.change_neighborhood_m / config_.voxel_size_m));
  const auto& tracks = tracks_->map;
  for (int dx = -n; dx <= n; ++dx) {
    for (int dy = -n; dy <= n; ++dy) {
      for (int dz = -n; dz <= n; ++dz) {
        if (dx == 0 && dy == 0 && dz == 0) continue;
        octomap::OcTreeKey k = key;
        k[0] = static_cast<octomap::key_type>(k[0] + dx);
        k[1] = static_cast<octomap::key_type>(k[1] + dy);
        k[2] = static_cast<octomap::key_type>(k[2] + dz);
        const auto it = tracks.find(k);
        if (it == tracks.end()) {
          // Untracked: steady, its state is the octree's class; occupied ones are established.
          const octomap::OcTreeNode* node = tree_->search(k);
          if (node && node->getLogOdds() > logit(config_.voxel_occupied_threshold)) return true;
          continue;
        }
        if (it->second.state != kOccupied) continue;
        if (!established || t - it->second.changed_at > 30.0) return true;
      }
    }
  }
  return false;
}

void VoxelMap::poseChange(const std::vector<std::pair<int, gtsam::Pose3>>& poses,
                          double* translation, double* rotation) const {
  std::unordered_map<int, gtsam::Pose3> now(poses.begin(), poses.end());
  *translation = *rotation = 0.0;
  for (const auto& s : scans_) {
    const auto it = now.find(s.id);
    if (it == now.end()) continue;
    const gtsam::Pose3 d = s.T_map_cam.between(it->second);
    *translation = std::max(*translation, d.translation().norm());
    *rotation = std::max(*rotation, gtsam::Rot3::Logmap(d.rotation()).norm());
  }
}

void VoxelMap::rebuild(const std::vector<std::pair<int, gtsam::Pose3>>& poses) {
  beginRebuild(poses);
  rebuildStep(std::numeric_limits<int>::max());
}

void VoxelMap::beginRebuild(const std::vector<std::pair<int, gtsam::Pose3>>& poses) {
  next_ = std::make_unique<octomap::OcTree>(config_.voxel_size_m);
  next_->setProbHit(config_.voxel_hit_probability);
  next_->setProbMiss(config_.voxel_miss_probability);
  next_->setClampingThresMin(config_.voxel_clamp_min);
  next_->setClampingThresMax(config_.voxel_clamp_max);
  next_pos_ = 0;
  next_poses_ = std::unordered_map<int, gtsam::Pose3>(poses.begin(), poses.end());
}

bool VoxelMap::rebuildStep(int max_scans) {
  if (!next_) return false;
  const Timing timing = timing_;  // apply() records its timing; a rebuild step is not a scan
  for (int k = 0; k < max_scans && next_pos_ < scans_.size(); ++k, ++next_pos_) {
    Scan& s = scans_[next_pos_];
    const auto it = next_poses_.find(s.id);
    if (it != next_poses_.end()) s.T_map_cam = it->second;
    std::swap(tree_, next_);  // apply() writes tree_: point it at the new map for this scan
    apply(0.0, s.T_map_cam, s.points(), false);
    std::swap(tree_, next_);
  }
  timing_ = timing;
  if (next_pos_ < scans_.size()) return false;
  // Caught up: the new map replaces the old one. Confirmed states = what it says (nothing
  // changed in the world), so every voxel is steady: no change state at all.
  // The old map can hold millions of nodes; freeing them took seconds on EuRoC MH_04, so it is
  // freed on another thread (nothing references it any more).
  std::thread([old = std::move(tree_)]() mutable { old.reset(); }).detach();
  tree_ = std::move(next_);
  next_poses_.clear();
  tracks_->map.clear();
  pending_.clear();
  maintain();
  return true;
}

std::vector<gtsam::Point3> VoxelMap::occupiedVoxels() const {
  std::vector<gtsam::Point3> out;
  const double l_occ = logit(config_.voxel_occupied_threshold);
  for (auto it = tree_->begin_leafs(), end = tree_->end_leafs(); it != end; ++it) {
    if (it->getLogOdds() <= l_occ) continue;
    // A pruned leaf can be larger than one voxel; emit its voxels so the cloud is uniform.
    const double size = it.getSize(), res = config_.voxel_size_m;
    const int n = std::max(1, static_cast<int>(std::lround(size / res)));
    const double x0 = it.getX() - size / 2 + res / 2, y0 = it.getY() - size / 2 + res / 2,
                 z0 = it.getZ() - size / 2 + res / 2;
    for (int i = 0; i < n; ++i) {
      for (int j = 0; j < n; ++j) {
        for (int k = 0; k < n; ++k) out.emplace_back(x0 + i * res, y0 + j * res, z0 + k * res);
      }
    }
  }
  return out;
}

double VoxelMap::estimateFloor() const {
  if (!std::isnan(config_.grid_floor_z)) return config_.grid_floor_z;
  const auto voxels = occupiedVoxels();
  if (voxels.empty()) return 0.0;
  // Occupied voxels per horizontal layer. The floor is the busiest layer in the lower part of
  // the height range (walls spread evenly over many layers; a large ceiling would sit high).
  std::map<long, int> layers;
  std::vector<double> zs;
  zs.reserve(voxels.size());
  for (const auto& v : voxels) {
    ++layers[std::lround(std::floor(v.z() / config_.voxel_size_m))];
    zs.push_back(v.z());
  }
  std::sort(zs.begin(), zs.end());
  const double lo = zs[zs.size() / 50], hi = zs[zs.size() * 49 / 50];
  const long top_candidate = std::lround(std::floor((lo + 0.4 * (hi - lo)) / config_.voxel_size_m));
  long peak = layers.begin()->first;
  for (const auto& [z, n] : layers) {
    if (z <= top_candidate && n > layers[peak]) peak = z;
  }
  // Stereo noise smears the floor over several layers (≈ 15 cm on EuRoC V1): the floor SURFACE is
  // the top of that slab, the highest consecutive layer still holding a quarter of the peak.
  long top = peak;
  while (layers.count(top + 1) && layers.at(top + 1) * 4 >= layers.at(peak)) ++top;
  return (top + 1) * config_.voxel_size_m;  // upper face of the top floor layer
}

OccupancyGrid2D VoxelMap::projectGrid() const {
  OccupancyGrid2D g;
  g.resolution = config_.voxel_size_m;
  g.floor_z = estimateFloor();
  double x0, y0, z0, x1, y1, z1;
  tree_->getMetricMin(x0, y0, z0);
  tree_->getMetricMax(x1, y1, z1);
  if (tree_->size() == 0 || x1 <= x0 || y1 <= y0) return g;
  g.origin_x = x0;
  g.origin_y = y0;
  g.width = static_cast<int>(std::ceil((x1 - x0) / g.resolution));
  g.height = static_cast<int>(std::ceil((y1 - y0) / g.resolution));
  g.cells.assign(static_cast<std::size_t>(g.width) * g.height, -1);
  const double l_occ = logit(config_.voxel_occupied_threshold);
  const double l_free = logit(config_.voxel_free_threshold);
  const double zmin = g.floor_z + config_.grid_min_height_m,
               zmax = g.floor_z + config_.grid_max_height_m;
  const octomap::point3d bmin(static_cast<float>(x0), static_cast<float>(y0),
                              static_cast<float>(zmin));
  const octomap::point3d bmax(static_cast<float>(x1), static_cast<float>(y1),
                              static_cast<float>(zmax));
  for (auto it = tree_->begin_leafs_bbx(bmin, bmax), end = tree_->end_leafs_bbx(); it != end;
       ++it) {
    const double l = it->getLogOdds();
    const int8_t value = l > l_occ ? 100 : (l < l_free ? 0 : -1);
    if (value < 0) continue;
    const double size = it.getSize();
    const int cx0 = std::max(0, static_cast<int>((it.getX() - size / 2 - x0) / g.resolution));
    const int cy0 = std::max(0, static_cast<int>((it.getY() - size / 2 - y0) / g.resolution));
    const int n = std::max(1, static_cast<int>(std::lround(size / g.resolution)));
    for (int cy = cy0; cy < std::min(g.height, cy0 + n); ++cy) {
      for (int cx = cx0; cx < std::min(g.width, cx0 + n); ++cx) {
        int8_t& cell = g.cells[static_cast<std::size_t>(cy) * g.width + cx];
        // Any occupied voxel in the column makes it occupied; free only if nothing is occupied.
        if (value == 100 || cell < 0) cell = value;
      }
    }
  }
  return g;
}

void VoxelMap::save(const std::string& path) const {
  tree_->updateInnerOccupancy();  // inner nodes are refreshed lazily (maintain())
  if (!tree_->write(path)) throw std::runtime_error("cannot write voxel map '" + path + "'");
}

void VoxelMap::load(const std::string& path) {
  std::unique_ptr<octomap::AbstractOcTree> read(octomap::AbstractOcTree::read(path));
  auto* tree = dynamic_cast<octomap::OcTree*>(read.get());
  if (!tree) throw std::runtime_error("cannot read voxel map '" + path + "'");
  if (std::abs(tree->getResolution() - config_.voxel_size_m) > 1e-9) {
    throw std::runtime_error("voxel map '" + path + "' has a different resolution");
  }
  read.release();
  tree_.reset(tree);
  tree_->setProbHit(config_.voxel_hit_probability);
  tree_->setProbMiss(config_.voxel_miss_probability);
  tree_->setClampingThresMin(config_.voxel_clamp_min);
  tree_->setClampingThresMax(config_.voxel_clamp_max);
  tracks_->map.clear();  // confirmed states come from the loaded occupancy on first touch
  pending_.clear();
  scans_.clear();
}

void saveMapServerGrid(const OccupancyGrid2D& grid, const std::string& stem) {
  // map_server's trinary format: 0 (black) occupied, 254 (white) free, 205 (grey) unknown.
  // PGM rows go top to bottom, the grid's rows go up in y: flip.
  std::ofstream pgm(stem + ".pgm", std::ios::binary);
  pgm << "P5\n" << grid.width << " " << grid.height << "\n255\n";
  for (int y = grid.height - 1; y >= 0; --y) {
    for (int x = 0; x < grid.width; ++x) {
      const int c = grid.at(x, y);
      pgm.put(static_cast<char>(c < 0 ? 205 : (c >= 50 ? 0 : 254)));
    }
  }
  const std::string image = stem.substr(stem.find_last_of('/') + 1) + ".pgm";
  std::ofstream(stem + ".yaml") << "image: " << image
                                << "\nmode: trinary\nresolution: " << grid.resolution
                                << "\norigin: [" << grid.origin_x << ", " << grid.origin_y
                                << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\n"
                                << "free_thresh: 0.25\n";
}

}  // namespace kestrel
