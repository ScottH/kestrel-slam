#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Builds kestrel_core (run_vio) with different compiler flags into /data/variants/<name>.
# Usage (in the dev container, repo at /ws/src/kestrel_slam):
#   tools/compiler_variants.sh o3 o2 lto gtsam_o3 gtsam_v3 ...
# then time / sweep one with RUN_VIO=/data/variants/<name>/install/kestrel_core/lib/kestrel_core/run_vio
# (gtsam_* variants also need LD_LIBRARY_PATH=/data/variants/gtsam_<flags>/lib). docs/performance.md §6.
set -e
source /opt/ros/jazzy/setup.bash
V=/data/variants
mkdir -p $V
build_gtsam() {  # $1 = name, $2 = flags
  local prefix=$V/gtsam_$1
  [ -f $prefix/lib/cmake/GTSAM/GTSAMConfig.cmake ] && return
  [ -d /tmp/gtsam ] || git clone -q --depth 1 -b 4.2 https://github.com/borglab/gtsam /tmp/gtsam
  cmake -S /tmp/gtsam -B /tmp/gtsam_build_$1 -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=$prefix -DCMAKE_CXX_FLAGS="$2" -DGTSAM_BUILD_TESTS=OFF \
    -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_PYTHON=OFF -DGTSAM_USE_SYSTEM_EIGEN=ON \
    -DGTSAM_WITH_TBB=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_BUILD_UNSTABLE=ON > /tmp/gtsam_$1.log
  cmake --build /tmp/gtsam_build_$1 -j 16 >> /tmp/gtsam_$1.log
  cmake --install /tmp/gtsam_build_$1 >> /tmp/gtsam_$1.log
}
build_kestrel() {  # $1 = name, $2 = release flags, $3 = extra flags, $4... = extra cmake args
  rm -rf $V/$1/build $V/$1/install
  cd /ws
  colcon build --base-paths src/kestrel_slam --packages-select kestrel_core \
    --build-base $V/$1/build --install-base $V/$1/install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=$2" "-DCMAKE_CXX_FLAGS=$3" \
    -DKESTREL_BUILD_TESTS=OFF -DBUILD_TESTING=OFF "${@:4}" > $V/$1.build.log 2>&1 || { tail -30 $V/$1.build.log; exit 1; }
  echo "$1 built"
}
O3="-O3 -DNDEBUG"
V3="-march=x86-64-v3"
# Kestrel alone with -march, against the apt GTSAM (SSE2): crashes in GTSAM (heap corruption in
# NoiseModelFactor::linearize) even with Eigen alignment capped at 16 bytes. Kept to show it.
ALIGN16="-DEIGEN_MAX_ALIGN_BYTES=16"
for name in "$@"; do
  case $name in
    o3)        build_kestrel o3 "$O3" "" ;;
    o2)        build_kestrel o2 "-O2 -DNDEBUG" "" ;;
    v3)        build_kestrel v3 "$O3" "$V3 $ALIGN16" ;;
    native)    build_kestrel native "$O3" "-march=native $ALIGN16" ;;
    lto)       build_kestrel lto "$O3" "" -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON ;;
    gtsam_v3)  build_gtsam v3 "$V3"
               build_kestrel gtsam_v3 "$O3" "$V3" -DGTSAM_DIR=$V/gtsam_v3/lib/cmake/GTSAM -DGTSAM_UNSTABLE_DIR=$V/gtsam_v3/lib/cmake/GTSAM_UNSTABLE ;;
    gtsam_o3)  build_gtsam o3 ""
               build_kestrel gtsam_o3 "$O3" "" -DGTSAM_DIR=$V/gtsam_o3/lib/cmake/GTSAM -DGTSAM_UNSTABLE_DIR=$V/gtsam_o3/lib/cmake/GTSAM_UNSTABLE ;;
    *) echo "unknown variant $name"; exit 1 ;;
  esac
done
