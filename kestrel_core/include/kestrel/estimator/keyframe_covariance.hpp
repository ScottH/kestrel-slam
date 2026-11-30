// SPDX-License-Identifier: Apache-2.0
//
// kestrel/estimator/keyframe_covariance.hpp — uncertainty of the newest VIO keyframe.
//
// TUTORIAL NOTE — why not just ask iSAM2?
// ----------------------------------------
// iSAM2 can return a marginal covariance, but only cheaply for variables at the root of its
// Bayes tree. The fixed-lag smoother's ordering puts the variables it will marginalize NEXT
// first and lets COLAMD order the rest, so the newest keyframe is usually not at the root, and
// recovering its 15×15 marginal cost ~50 ms per keyframe on the synthetic circle: as much as the
// tracking itself.
//
// Instead the estimator hands out a snapshot of its window (VioEstimator::covarianceInput():
// the factors, including the smoother's marginalization priors, and the current estimate), and
// this function re-eliminates it with the newest pose, velocity and bias ordered LAST. Their
// joint marginal then sits in the root clique and falls out of one elimination. That runs on
// another thread (the ROS node's), at a few Hz, never in the tracking loop.
//
// What the numbers mean (theory ch. 06): the VIO window is anchored only by its first prior and
// the marginalization priors, so position and yaw uncertainty GROW with travel (unobservable),
// while roll and pitch stay bounded by gravity.

#pragma once

#include <gtsam/navigation/NavState.h>

#include <optional>

#include "kestrel/estimator/vio_estimator.hpp"

namespace kestrel {

struct KeyframeCovariance {
  double t = 0.0;         ///< keyframe time
  gtsam::NavState state;  ///< the keyframe's state when the snapshot was taken
  /// Joint covariance of [rotation, position, velocity, accelerometer bias, gyroscope bias]
  /// (15×15). The first 9 are GTSAM's NavState tangent: all in the BODY frame (the state is
  /// retracted as R·Exp(δθ), p + R·δp, v + R·δv), so this block can be propagated directly with
  /// the Jacobians of PreintegratedCombinedMeasurements::predict().
  gtsam::Matrix full;
  gtsam::Matrix nav() const { return full.topLeftCorner(9, 9); }
  gtsam::Matrix bias() const { return full.bottomRightCorner(6, 6); }
  double compute_ms = 0.0;
};

/// Joint marginal covariance of the snapshot's newest keyframe. Empty if the system is
/// indeterminate (e.g. right after a reset).
std::optional<KeyframeCovariance> computeKeyframeCovariance(
    const VioEstimator::CovarianceInput& input);

}  // namespace kestrel
