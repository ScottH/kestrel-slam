// SPDX-License-Identifier: Apache-2.0
#include "kestrel/estimator/keyframe_covariance.hpp"

#include <gtsam/inference/Ordering.h>
#include <gtsam/nonlinear/Marginals.h>

#include <chrono>

#include "kestrel/common/logging.hpp"

namespace kestrel {

std::optional<KeyframeCovariance> computeKeyframeCovariance(
    const VioEstimator::CovarianceInput& input) {
  const auto t0 = std::chrono::steady_clock::now();
  const gtsam::KeyVector keys{input.pose_key, input.velocity_key, input.bias_key};
  try {
    const gtsam::Ordering ordering = gtsam::Ordering::ColamdConstrainedLast(input.graph, keys);
    const gtsam::Marginals marginals(input.graph, input.values, ordering,
                                     gtsam::Marginals::CHOLESKY);
    const gtsam::JointMarginal joint = marginals.jointMarginalCovariance(keys);
    // Assemble [pose (rot, trans) | velocity (world) | bias] block by block (the JointMarginal's
    // own block order is its internal one), then express the velocity in the body frame.
    const int dims[3] = {6, 3, 6}, offset[3] = {0, 6, 9};
    gtsam::Matrix C = gtsam::Matrix::Zero(15, 15);
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        C.block(offset[i], offset[j], dims[i], dims[j]) = joint.at(keys[i], keys[j]);
      }
    }
    gtsam::Matrix J = gtsam::Matrix::Identity(15, 15);
    J.block<3, 3>(6, 6) = input.state.attitude().matrix().transpose();  // δv_body = Rᵀ δv_world
    KeyframeCovariance out;
    out.t = input.t;
    out.state = input.state;
    out.full = J * C * J.transpose();
    out.full = 0.5 * (out.full + out.full.transpose());
    out.compute_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return out;
  } catch (const std::exception& e) {
    KLOG_DEBUG("keyframe covariance not available: " << e.what());
    return std::nullopt;
  }
}

}  // namespace kestrel
