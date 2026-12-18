// SPDX-License-Identifier: Apache-2.0
//
// turkey_info — prints library versions and a fully-resolved configuration.
//
// Usage:
//   turkey_info                     # defaults
//   turkey_info path/to/config.yaml # defaults overridden by the file, after validation
//
// Handy for checking that a container has the right dependencies, and for seeing exactly which
// parameter values a run will use (every key, including the ones the file did not mention).

#include <iostream>

#include "turkey/common/logging.hpp"
#include "turkey/config.hpp"
#include "turkey/version.hpp"

int main(int argc, char** argv) {
  std::cout << "# Turkey SLAM " << TURKEY_VERSION << "\n"
            << "#   Eigen  " << TURKEY_EIGEN_VERSION << "\n"
            << "#   OpenCV " << TURKEY_OPENCV_VERSION << "\n"
            << "#   GTSAM  " << TURKEY_GTSAM_VERSION << "\n";
  try {
    const turkey::Config config = argc > 1 ? turkey::loadConfig(argv[1]) : turkey::Config{};
    std::cout << "# Resolved configuration" << (argc > 1 ? std::string(" from ") + argv[1] : "")
              << ":\n"
              << turkey::toYaml(config);
  } catch (const turkey::ConfigError& e) {
    TLOG_ERROR(e.what());
    return 1;
  }
  return 0;
}
