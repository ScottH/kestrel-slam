// SPDX-License-Identifier: Apache-2.0
//
// Map file I/O with OpenCV FileStorage. See turkey/map/keyframe_map.hpp.

#include "turkey/map/keyframe_map.hpp"

#include <cstring>
#include <stdexcept>

namespace turkey {
namespace {

constexpr const char* kFormat = "turkey-keyframe-map";
// Maps saved before the project was renamed (Turkey SLAM) load unchanged.
constexpr const char* kLegacyFormat = "kestrel-keyframe-map";  // LEGACY-NAME

cv::Mat poseToMat(const gtsam::Pose3& T) {
  cv::Mat m(4, 4, CV_64F);
  const gtsam::Matrix4 M = T.matrix();
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) m.at<double>(r, c) = M(r, c);
  }
  return m;
}

gtsam::Pose3 matToPose(const cv::Mat& m) {
  gtsam::Matrix4 M;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) M(r, c) = m.at<double>(r, c);
  }
  return gtsam::Pose3(M);
}

/// Scalars that must survive bit-exactly go through a 1×1 CV_64F Mat (base64 of the raw bytes);
/// FileStorage's text formatting of plain doubles would round them.
cv::Mat scalar(double v) {
  return cv::Mat(1, 1, CV_64F, cv::Scalar(v));
}
double scalarOf(const cv::FileNode& n) {
  cv::Mat m;
  n >> m;
  if (m.empty()) throw std::runtime_error("keyframe map: missing numeric field '" + n.name() + "'");
  return m.at<double>(0, 0);
}

template <class P>
cv::Mat pointsToMat(const std::vector<P>& pts, int channels) {
  cv::Mat m(static_cast<int>(pts.size()), channels, CV_32F);
  if (!pts.empty()) std::memcpy(m.data, pts.data(), pts.size() * sizeof(P));
  return m;
}

template <class P>
std::vector<P> matToPoints(const cv::Mat& m) {
  std::vector<P> pts(static_cast<std::size_t>(m.rows));
  if (!pts.empty()) std::memcpy(pts.data(), m.data, pts.size() * sizeof(P));
  return pts;
}

bool sameMat(const cv::Mat& a, const cv::Mat& b) {
  if (a.empty() && b.empty()) return true;
  if (a.size() != b.size() || a.type() != b.type()) return false;
  const std::size_t bytes = a.total() * a.elemSize();
  return std::memcmp(a.data, b.data, bytes) == 0;
}

bool samePose(const gtsam::Pose3& a, const gtsam::Pose3& b) {
  return sameMat(poseToMat(a), poseToMat(b));
}

}  // namespace

void saveKeyframeMap(const KeyframeMap& map, const std::string& path) {
  cv::FileStorage fs(path, cv::FileStorage::WRITE | cv::FileStorage::BASE64);
  if (!fs.isOpened()) throw std::runtime_error("cannot write map file '" + path + "'");
  fs << "format" << kFormat << "version" << map.version << "vocabulary" << map.vocabulary;
  fs << "camera" << "{" << "fx" << map.fx << "fy" << map.fy << "cx" << map.cx << "cy" << map.cy
     << "baseline" << map.baseline << "width" << map.width << "height" << map.height << "}";
  fs << "sessions" << "[";
  for (const auto& s : map.sessions) {
    fs << "{" << "index" << s.index << "name" << s.name << "t_start" << scalar(s.t_start)
       << "keyframes" << s.keyframes << "points_added" << s.points_added << "points_pruned"
       << s.points_pruned << "keyframes_culled" << s.keyframes_culled << "}";
  }
  fs << "]";
  fs << "keyframes" << "[";
  for (const auto& k : map.keyframes) {
    fs << "{" << "id" << k.id << "session" << k.session << "t" << scalar(k.t) << "pose"
       << poseToMat(k.T_map_body) << "keypoints" << pointsToMat(k.keypoints, 2) << "descriptors"
       << k.descriptors << "points" << pointsToMat(k.points, 3) << "angles"
       << cv::Mat(k.angles, true) << "octaves" << cv::Mat(k.octaves, true) << "persistence"
       << k.persistence << "stale" << (k.stale ? 1 : 0) << "changed" << (k.changed ? 1 : 0) << "}";
  }
  fs << "]";
  // Edges as four parallel arrays: compact, and one base64 block each.
  cv::Mat ends(static_cast<int>(map.edges.size()), 3, CV_32S);
  cv::Mat poses(static_cast<int>(map.edges.size()), 16, CV_64F);
  cv::Mat sigmas(static_cast<int>(map.edges.size()), 6, CV_64F);
  for (int i = 0; i < static_cast<int>(map.edges.size()); ++i) {
    const auto& e = map.edges[i];
    ends.at<int>(i, 0) = e.from;
    ends.at<int>(i, 1) = e.to;
    ends.at<int>(i, 2) = e.loop ? 1 : 0;
    poseToMat(e.T_from_to).reshape(1, 1).copyTo(poses.row(i));
    for (int j = 0; j < 6; ++j) sigmas.at<double>(i, j) = e.sigmas(j);
  }
  fs << "edges" << "{" << "ends" << ends << "poses" << poses << "sigmas" << sigmas << "}";
}

KeyframeMap loadKeyframeMap(const std::string& path) {
  cv::FileStorage fs(path, cv::FileStorage::READ);
  if (!fs.isOpened()) throw std::runtime_error("cannot read map file '" + path + "'");
  const std::string format = static_cast<std::string>(fs["format"]);
  if (format != kFormat && format != kLegacyFormat) {
    throw std::runtime_error("'" + path + "' is not a Turkey keyframe map");
  }
  KeyframeMap map;
  map.version = static_cast<int>(fs["version"]);
  if (map.version < 1 || map.version > kKeyframeMapVersion) {
    throw std::runtime_error("map '" + path + "' has version " + std::to_string(map.version) +
                             ", this build reads version " + std::to_string(kKeyframeMapVersion));
  }
  map.vocabulary = static_cast<std::string>(fs["vocabulary"]);
  const cv::FileNode cam = fs["camera"];
  map.fx = cam["fx"];
  map.fy = cam["fy"];
  map.cx = cam["cx"];
  map.cy = cam["cy"];
  map.baseline = cam["baseline"];
  map.width = cam["width"];
  map.height = cam["height"];
  for (const auto& n : fs["sessions"]) {
    MapSession s;
    s.index = n["index"];
    s.name = static_cast<std::string>(n["name"]);
    s.t_start = scalarOf(n["t_start"]);
    s.keyframes = n["keyframes"];
    if (map.version >= 2) {
      s.points_added = n["points_added"];
      s.points_pruned = n["points_pruned"];
      s.keyframes_culled = n["keyframes_culled"];
    }
    map.sessions.push_back(s);
  }
  for (const auto& n : fs["keyframes"]) {
    MapKeyframe k;
    k.id = n["id"];
    k.session = n["session"];
    k.t = scalarOf(n["t"]);
    cv::Mat pose, keypoints, points;
    n["pose"] >> pose;
    n["keypoints"] >> keypoints;
    n["descriptors"] >> k.descriptors;
    n["points"] >> points;
    k.T_map_body = matToPose(pose);
    k.keypoints = matToPoints<cv::Point2f>(keypoints);
    k.points = matToPoints<cv::Point3f>(points);
    if (map.version >= 2) {
      n["persistence"] >> k.persistence;
      cv::Mat angles, octaves;
      n["angles"] >> angles;
      n["octaves"] >> octaves;
      if (!angles.empty())
        k.angles.assign(angles.ptr<float>(), angles.ptr<float>() + angles.total());
      if (!octaves.empty())
        k.octaves.assign(octaves.ptr<int>(), octaves.ptr<int>() + octaves.total());
      k.stale = static_cast<int>(n["stale"]) != 0;
      k.changed = static_cast<int>(n["changed"]) != 0;
    }
    map.keyframes.push_back(std::move(k));
  }
  const cv::FileNode edges = fs["edges"];
  cv::Mat ends, poses, sigmas;
  edges["ends"] >> ends;
  edges["poses"] >> poses;
  edges["sigmas"] >> sigmas;
  for (int i = 0; i < ends.rows; ++i) {
    MapEdge e;
    e.from = ends.at<int>(i, 0);
    e.to = ends.at<int>(i, 1);
    e.loop = ends.at<int>(i, 2) != 0;
    e.T_from_to = matToPose(poses.row(i).clone().reshape(1, 4));
    for (int j = 0; j < 6; ++j) e.sigmas(j) = sigmas.at<double>(i, j);
    map.edges.push_back(e);
  }
  return map;
}

bool identical(const KeyframeMap& a, const KeyframeMap& b) {
  auto same = [](double x, double y) { return std::memcmp(&x, &y, sizeof(double)) == 0; };
  if (a.version != b.version || a.vocabulary != b.vocabulary || !same(a.fx, b.fx) ||
      !same(a.fy, b.fy) || !same(a.cx, b.cx) || !same(a.cy, b.cy) ||
      !same(a.baseline, b.baseline) || a.width != b.width || a.height != b.height ||
      a.sessions.size() != b.sessions.size() || a.keyframes.size() != b.keyframes.size() ||
      a.edges.size() != b.edges.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.sessions.size(); ++i) {
    const auto &x = a.sessions[i], &y = b.sessions[i];
    if (x.index != y.index || x.name != y.name || !same(x.t_start, y.t_start) ||
        x.keyframes != y.keyframes || x.points_added != y.points_added ||
        x.points_pruned != y.points_pruned || x.keyframes_culled != y.keyframes_culled) {
      return false;
    }
  }
  for (std::size_t i = 0; i < a.keyframes.size(); ++i) {
    const auto &x = a.keyframes[i], &y = b.keyframes[i];
    if (x.id != y.id || x.session != y.session || !same(x.t, y.t) ||
        !samePose(x.T_map_body, y.T_map_body) || !sameMat(x.descriptors, y.descriptors) ||
        !sameMat(pointsToMat(x.keypoints, 2), pointsToMat(y.keypoints, 2)) ||
        !sameMat(pointsToMat(x.points, 3), pointsToMat(y.points, 3)) ||
        !sameMat(x.persistence, y.persistence) || x.stale != y.stale || x.changed != y.changed ||
        x.angles != y.angles || x.octaves != y.octaves) {
      return false;
    }
  }
  for (std::size_t i = 0; i < a.edges.size(); ++i) {
    const auto &x = a.edges[i], &y = b.edges[i];
    if (x.from != y.from || x.to != y.to || x.loop != y.loop ||
        !samePose(x.T_from_to, y.T_from_to)) {
      return false;
    }
    for (int j = 0; j < 6; ++j) {
      if (!same(x.sigmas(j), y.sigmas(j))) return false;
    }
  }
  return true;
}

}  // namespace turkey
