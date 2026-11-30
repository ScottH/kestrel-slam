// SPDX-License-Identifier: Apache-2.0
//
// Trajectory and loop files shared by every runner (run_vio, the ROS node), so that "the node
// reproduces the offline runner" can be checked byte for byte (tools/ros_replay_check.py).
#pragma once

#include <gtsam/geometry/Pose3.h>

#include <ostream>
#include <string>
#include <utility>
#include <vector>

#include "kestrel/loop/loop_closer.hpp"

namespace kestrel {

/// One line in TUM format: `t x y z qx qy qz qw` (9 decimals for time, 6 for the pose).
void writeTum(std::ostream& out, double t, const gtsam::Pose3& T);

/// A whole trajectory as a TUM file.
void writeTumFile(const std::string& path,
                  const std::vector<std::pair<double, gtsam::Pose3>>& poses);

/// Every verified loop: `t_query t_match x y z qx qy qz qw inliers score`, where the pose is the
/// query body in the match body frame (tools/analyze_loops.py).
void writeLoops(const std::string& path, const std::vector<LoopEvent>& loops);

}  // namespace kestrel
