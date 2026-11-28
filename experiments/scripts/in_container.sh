#!/bin/bash
# Runs inside the r3v-experiments image (started by run.sh): builds the
# measurement tools and r3v_ros from the mounted repository, then runs
# run_experiments.py with the arguments given.
#
# Mounts: /src the repository (read only), /data the data directory, /results
# the results of this run, /cache a volume with build trees kept between runs.
set -eo pipefail

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
export CARGO_HOME=/cache/cargo
export CARGO_TARGET_DIR=/cache/target
mkdir -p /cache/bin /cache/ws "${CARGO_HOME}"

log=/results/logs/build.log
mkdir -p /results/logs
echo "== build $(date -Is)" | tee -a "${log}"

# build.rs of the crates writes their C headers into the source tree, so the
# build works on a copy.
rsync -a --delete --exclude target --exclude '.git' \
  --exclude experiments/data --exclude experiments/results /src/ /cache/src/ >> "${log}" 2>&1

(
  cd /cache/src/experiments/tools
  # The lock file of the renderer pins wgpu and the rest the same way.
  [ -f Cargo.lock ] || cp ../../r3v_ros/r3v-renderer/Cargo.lock Cargo.lock
  cargo build --release 2>&1
  cp "${CARGO_TARGET_DIR}/release/voxbench" "${CARGO_TARGET_DIR}/release/renderbench" /cache/bin/
) >> "${log}" 2>&1 || { echo "building the tools failed, see ${log}"; exit 1; }

g++ -O2 -std=c++17 /cache/src/experiments/octobench/octobench.cpp -o /cache/bin/octobench \
  -loctomap -loctomath >> "${log}" 2>&1 || { echo "building octobench failed, see ${log}"; exit 1; }

if [ "${R3V_SKIP_ROS_BUILD:-0}" != 1 ]; then
  (
    cd /cache/ws
    colcon --log-base /cache/ws/log build --base-paths /cache/src \
      --build-base /cache/ws/build --install-base /cache/ws/install \
      --packages-up-to r3v_ros --event-handlers console_direct+ \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DR3V_CARGO_TARGET_DIR=/cache/target-ros 2>&1
  ) >> "${log}" 2>&1 || { echo "building r3v_ros failed, see ${log}"; exit 1; }
fi
echo "== build done $(date -Is)" | tee -a "${log}"

export PATH=/cache/bin:${PATH}
# r3v_ros and r3v_interfaces (launch files, probe.py)
if [ -f /cache/ws/install/setup.bash ]; then
  # shellcheck disable=SC1091
  source /cache/ws/install/setup.bash
fi
exec python3 /cache/src/experiments/scripts/run_experiments.py "$@"
