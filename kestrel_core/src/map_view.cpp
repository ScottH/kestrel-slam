// SPDX-License-Identifier: Apache-2.0
//
// A saved map in Foxglove. See kestrel/viz/map_view.hpp.

#include "kestrel/viz/map_view.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <map>
#include <sstream>
#include <unordered_map>
#include <utility>
#include <vector>

#include "kestrel/mapping/persistence_filter.hpp"

namespace kestrel {

SavedMapView::SavedMapView(const KeyframeMap& map, const StereoRig& rig,
                           const MappingConfig& mapping, const std::string& voxel_path) {
  MapViewSummary& s = summary_;
  s.keyframes = static_cast<int>(map.keyframes.size());
  for (const auto& k : map.keyframes) s.t = std::max(s.t, k.t);

  // Sessions: their keyframes in time order, named as saved.
  std::map<int, std::vector<const MapKeyframe*>> by_session;
  std::unordered_map<int, gtsam::Point3> position;
  for (const auto& k : map.keyframes) {
    by_session[k.session].push_back(&k);
    position[k.id] = k.T_map_body.translation();
  }
  auto& sessions = sessions_;
  for (auto& [index, keyframes] : by_session) {
    std::sort(keyframes.begin(), keyframes.end(),
              [](const MapKeyframe* a, const MapKeyframe* b) { return a->t < b->t; });
    MapSessionPath path;
    path.name = "session " + std::to_string(index);
    for (const auto& ms : map.sessions) {
      if (ms.index == index && !ms.name.empty()) path.name += ": " + ms.name;
    }
    path.name += " (" + std::to_string(keyframes.size()) + " keyframes)";
    for (const auto* k : keyframes) path.keyframes.push_back(k->T_map_body);
    sessions.push_back(std::move(path));
  }
  s.sessions = static_cast<int>(sessions.size());
  auto& loops = loops_;
  for (const auto& e : map.edges) {
    if (!e.loop) {
      ++s.odometry_edges;
      continue;
    }
    const auto a = position.find(e.from), b = position.find(e.to);
    if (a == position.end() || b == position.end()) continue;
    loops.emplace_back(a->second, b->second);
  }
  s.loop_edges = static_cast<int>(loops.size());

  // Map points, coloured by the probability that they are still there at the map's newest time
  // (the same persistence filter the loop closer runs, restored from the file).
  const gtsam::Pose3& T_B_C = rig.bodyToRectifiedLeft();
  const double lifetime = mapping.persistence_expected_lifetime_s;
  auto& points = points_;
  for (const auto& k : map.keyframes) {
    if (k.stale) continue;
    const gtsam::Pose3 T_map_cam = k.T_map_body * T_B_C;
    const bool saved = k.persistence.rows == static_cast<int>(k.points.size());
    for (std::size_t j = 0; j < k.points.size(); ++j) {
      const auto& p = k.points[j];
      if (!std::isfinite(p.z)) continue;  // no stereo depth
      const auto filter =
          saved ? PersistenceFilter::fromState(k.t, k.persistence.at<double>(j, 0),
                                               k.persistence.at<double>(j, 1),
                                               k.persistence.at<double>(j, 2), lifetime)
                : PersistenceFilter(k.t, lifetime);
      points.emplace_back(T_map_cam.transformFrom(gtsam::Point3(p.x, p.y, p.z)),
                          static_cast<float>(filter.posterior(s.t)));
    }
  }
  s.points = static_cast<int>(points.size());

  // The dense map, if it was saved next to the keyframes.
  if (!voxel_path.empty() && std::filesystem::exists(voxel_path)) {
    VoxelMap voxels(mapping);
    voxels.load(voxel_path);
    occupied_ = voxels.occupiedVoxels();
    grid_ = voxels.projectGrid();
    voxel_size_ = voxels.resolution();
    s.voxels = static_cast<int>(occupied_.size());
  }
}

void SavedMapView::log(FoxgloveVisualizer& viz) const {
  const MapViewSummary& s = summary_;
  viz.logMapSessions(s.t, sessions_, loops_);
  viz.logMapPoints(s.t, points_);
  if (s.voxels >= 0) viz.logVoxelMap(s.t, occupied_, voxel_size_, grid_);

  std::ostringstream js;
  js << "{\"sessions\":" << s.sessions << ",\"keyframes\":" << s.keyframes
     << ",\"odometry_edges\":" << s.odometry_edges << ",\"loop_edges\":" << s.loop_edges
     << ",\"map_points\":" << s.points << ",\"occupied_voxels\":" << s.voxels << "}";
  viz.logMapStats(s.t, js.str());
  std::ostringstream msg;
  msg << "map: " << s.sessions << " session(s), " << s.keyframes << " keyframes, " << s.loop_edges
      << " loop edges, " << s.points << " points"
      << (s.voxels >= 0 ? ", " + std::to_string(s.voxels) + " occupied voxels" : ", no voxel map");
  viz.logMessage(s.t, LogLevel::kInfo, msg.str());
}

}  // namespace kestrel
