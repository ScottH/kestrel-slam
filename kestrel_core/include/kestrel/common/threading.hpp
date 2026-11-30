// SPDX-License-Identifier: Apache-2.0
//
// kestrel/common/threading.hpp — bit-for-bit reproducible runs.
//
// TUTORIAL NOTE — why limit GTSAM to one thread?
// -----------------------------------------------
// GTSAM (built with TBB, as Ubuntu's and ROS's packages are) eliminates independent branches of
// its elimination tree in parallel. The parent clique then combines its children's results in
// the order they FINISH. On an idle machine that order is stable, so runs look deterministic;
// under load (a busy robot computer, 20 evaluations at once) threads are preempted, the order
// changes, floating-point sums round differently, and the chaotic VIO turns micrometre
// differences into different trajectories. We found this when a bag replay that matched run_vio
// byte for byte in CI stopped matching on a saturated 20-thread machine — on main as well.
//
// With this guard alive, TBB runs every task on the calling thread, in a fixed order: results
// are reproducible whatever else the machine does. Kestrel's own threads (loop closure, the ROS
// node's workers) are unaffected. The cost is small: Kestrel's problems are a few thousand
// variables, where TBB's parallel elimination gains little.

#pragma once

#include <gtsam/config.h>

#include <memory>

#ifdef GTSAM_USE_TBB
#include <tbb/global_control.h>
#endif

namespace kestrel {

/// While alive, GTSAM's internal (TBB) parallelism is limited to one thread, process-wide.
class SingleThreadedGtsam {
 public:
  SingleThreadedGtsam()
#ifdef GTSAM_USE_TBB
      : control_(std::make_unique<tbb::global_control>(
            tbb::global_control::max_allowed_parallelism, 1))
#endif
  {
  }

 private:
#ifdef GTSAM_USE_TBB
  std::unique_ptr<tbb::global_control> control_;
#endif
};

}  // namespace kestrel
