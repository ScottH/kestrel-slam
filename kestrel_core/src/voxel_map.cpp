// SPDX-License-Identifier: Apache-2.0
//
// Dense occupancy with change detection on OctoMap. See kestrel/mapping/voxel_map.hpp.

#include "kestrel/mapping/voxel_map.hpp"

#include <octomap/OcTree.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_map>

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

std::vector<ChangeEvent> VoxelMap::integrate(double t, const gtsam::Pose3& T_map_cam,
                                             const std::vector<cv::Point3f>& points_cam,
                                             int scan_id) {
  const auto t0 = std::chrono::steady_clock::now();
  auto events = apply(t, T_map_cam, points_cam, true);
  if (scan_id >= 0) scans_.push_back({scan_id, T_map_cam, points_cam});
  last_ms_ =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return events;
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
  constexpr double kFreeMarginVoxels = 2.0;
  const double res = config_.voxel_size_m, max_range = config_.max_integration_range_m;
  octomap::KeySet endpoints, free_cells, occupied_cells;
  for (const auto& p : cloud) {
    octomap::OcTreeKey key;
    if (tree_->coordToKeyChecked(p, key)) endpoints.insert(key);
  }
  octomap::KeyRay ray;
  for (const auto& key : endpoints) {
    const octomap::point3d end = tree_->keyToCoord(key);
    octomap::point3d dir = end - origin;
    const double range = dir.norm();
    if (range < 1e-6) continue;
    dir /= static_cast<float>(range);
    const bool inside = range <= max_range;
    if (inside) occupied_cells.insert(key);
    const double free_to = inside ? range - kFreeMarginVoxels * res : max_range;
    if (free_to <= 0) continue;
    if (tree_->computeRayKeys(origin, origin + dir * static_cast<float>(free_to), ray)) {
      free_cells.insert(ray.begin(), ray.end());
    }
  }
  for (const auto& key : occupied_cells) free_cells.erase(key);  // a hit wins over a pass

  // Remember the confirmed state of voxels seen for the first time BEFORE this scan changes them
  // (from a loaded map this is the previous session's state, so its changes are detected too).
  const double l_occ = logit(config_.voxel_occupied_threshold);
  const double l_free = logit(config_.voxel_free_threshold);
  auto classify = [&](const octomap::OcTreeKey& key) {
    const octomap::OcTreeNode* n = tree_->search(key);
    if (!n) return kUnknown;
    const double l = n->getLogOdds();
    return l > l_occ ? kOccupied : (l < l_free ? kFree : kUnknown);
  };
  auto& tracks = tracks_->map;
  for (const auto* set : {&free_cells, &occupied_cells}) {
    for (const auto& key : *set) {
      if (tracks.find(key) == tracks.end()) {
        Track tr;
        tr.state = tr.candidate = classify(key);
        tracks.emplace(key, tr);
      }
    }
  }
  for (const auto& key : free_cells) tree_->updateNode(key, false, true);
  for (const auto& key : occupied_cells) tree_->updateNode(key, true, true);
  tree_->updateInnerOccupancy();

  // Hysteresis + dwell on every voxel this scan touched.
  std::vector<ChangeEvent> out;
  for (const auto* set : {&free_cells, &occupied_cells}) {
    for (const auto& key : *set) {
      Track& tr = tracks[key];
      const State now = classify(key);
      if (now == kUnknown || now == tr.state) {
        tr.candidate = tr.state;  // back in (or never left) the confirmed state's band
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
  // Disappeared: only once no occupied voxel is left within the neighbourhood. A removed object
  // empties it within seconds; a surface that just jitters never does (and expires).
  if (events) {
    for (auto it = pending_.begin(); it != pending_.end();) {
      Track& tr = tracks[*it];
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
        if (tracks[key].pending_since == t) pending_.insert(key);
      }
    }
  }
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
        if (it == tracks.end() || it->second.state != kOccupied) continue;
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
  std::unordered_map<int, gtsam::Pose3> now(poses.begin(), poses.end());
  tree_->clear();
  tracks_->map.clear();
  for (auto& s : scans_) {
    const auto it = now.find(s.id);
    if (it != now.end()) s.T_map_cam = it->second;
    apply(0.0, s.T_map_cam, s.points, false);
  }
  // Confirmed states = what the rebuilt map says (no events: nothing changed in the world).
  const double l_occ = logit(config_.voxel_occupied_threshold);
  const double l_free = logit(config_.voxel_free_threshold);
  for (auto& [key, tr] : tracks_->map) {
    const octomap::OcTreeNode* n = tree_->search(key);
    const double l = n ? n->getLogOdds() : 0.0;
    tr.state = tr.candidate = l > l_occ ? kOccupied : (l < l_free ? kFree : kUnknown);
    tr.scans = 0;
  }
  pending_.clear();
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
