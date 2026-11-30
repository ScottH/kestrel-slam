// SPDX-License-Identifier: Apache-2.0
#include "kestrel/io/trajectory_io.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>

namespace kestrel {

namespace {
/// Values that print as 0 at 6 decimals are written as exactly 0: a ±1e-13 residue would
/// otherwise print as "-0.000000" or "0.000000" and break byte comparisons of equal results.
double clean(double v) {
  return std::abs(v) < 5e-7 ? 0.0 : v;
}
}  // namespace

void writeTum(std::ostream& out, double t, const gtsam::Pose3& T) {
  const gtsam::Quaternion q = T.rotation().toQuaternion();
  const gtsam::Point3& p = T.translation();
  out << std::fixed << std::setprecision(9) << t << ' ' << std::setprecision(6) << clean(p.x())
      << ' ' << clean(p.y()) << ' ' << clean(p.z()) << ' ' << clean(q.x()) << ' ' << clean(q.y())
      << ' ' << clean(q.z()) << ' ' << clean(q.w()) << '\n';
}

void writeTumFile(const std::string& path,
                  const std::vector<std::pair<double, gtsam::Pose3>>& poses) {
  std::ofstream out(path);
  for (const auto& [t, T] : poses) writeTum(out, t, T);
}

void writeLoops(const std::string& path, const std::vector<LoopEvent>& loops) {
  std::ofstream lf(path);
  lf << "# t_query t_match x y z qx qy qz qw inliers score sigma_trans sigma_rot\n";
  for (const auto& l : loops) {
    const gtsam::Quaternion q = l.T_match_query.rotation().toQuaternion();
    const gtsam::Point3& p = l.T_match_query.translation();
    lf << std::fixed << std::setprecision(9) << l.t_query << ' ' << l.t_match << ' '
       << std::setprecision(6) << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << q.x() << ' '
       << q.y() << ' ' << q.z() << ' ' << q.w() << ' ' << l.inliers << ' ' << l.score << ' '
       << l.sigma_trans << ' ' << l.sigma_rot << '\n';
  }
}

}  // namespace kestrel
