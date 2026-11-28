#!/bin/bash
# Records a drive of the simulated rover for the experiments: Gazebo on the
# ERC 2026 Mars Yard (or --world), the rover's Fast-LIO and self filter on the
# simulated MID-360, a fixed route on /cmd_vel (drive_sim.py). The bag goes to
# DATA/bags/gazebo-<world>, the world's terrain mesh and pose (the reference
# map) to DATA/reference/gazebo-<world>.
#
#   record_sim.sh [--data DIR] [--core DIR] [--world NAME] [--gpu mesa|nvidia|cpu]
#
# Needs ScorpioOrganization's core checkout (default ~/s9_jetson/ros2_ws/src/core)
# with the simulation images built (scorpio_gazebo_simulation, ..._core,
# scorpio_lidar, scorpio_pointcloud_filter). Gazebo's ROS bridge exists for
# amd64 only: record on a PC, copy DATA to the Jetson.
set -eo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
data=${here}/data
core=${HOME}/s9_jetson/ros2_ws/src/core
world=erc2026
gpu=mesa
while [ $# -gt 0 ]; do
  case "$1" in
    --data) data=$2; shift 2 ;;
    --core) core=$2; shift 2 ;;
    --world) world=$2; shift 2 ;;
    --gpu) gpu=$2; shift 2 ;;
    *) sed -n '2,15p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
  esac
done
name=gazebo-${world}
bag=${data}/bags/${name}
if [ -e "${bag}" ]; then
  echo "${bag} exists, remove it to record again"
  exit 1
fi
[ "$(cat /proc/sys/net/core/rmem_max)" -lt 8388608 ] && \
  echo "warning: net.core.rmem_max < 8 MB, Fast-LIO may stall: sudo sysctl -w net.core.rmem_max=8388608"

export ROS_DOMAIN_ID=${R3V_SIM_DOMAIN:-42}
export SIM_WORLD=${world}
export WEB_APP_PATH=${WEB_APP_PATH:-/tmp}
export COMPOSE_PROJECT_NAME=r3v-sim
files=(-f "${core}/docker-compose-simulation-gazebo.yml")
[ "${gpu}" != cpu ] && files+=(-f "${core}/docker-compose-simulation-gazebo-${gpu}.yml")
files+=(-f "${here}/config/sim-overlay.yml")
compose() { docker compose "${files[@]}" --profile headless "$@"; }
trap 'compose down --remove-orphans' EXIT

compose up -d simulation simulation_core fast_lio pointcloud_filter
mkdir -p "${data}/bags"
docker run --rm --network host -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}" -e ROS_LOCALHOST_ONLY=1 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -v "${data}/bags:/bags" -v "${here}/scripts:/scripts:ro" \
  r3v-experiments:humble bash -c "
    source /opt/ros/humble/setup.bash
    python3 /scripts/drive_sim.py --out /bags/${name}
    chown -R $(id -u):$(id -g) /bags/${name}"

# The reference map: the world's terrain mesh and where the world puts it
ref=${data}/reference/${name}
mkdir -p "${ref}"
cp -r "${core}/gazebo_simulation/scorpio_sim_worlds/models/${world}/." "${ref}/"
cp "${core}/gazebo_simulation/scorpio_sim_worlds/worlds/${world}.sdf" "${ref}/"
git -C "${core}/gazebo_simulation" log -1 --format='gazebo_simulation %H %s' > "${ref}/source.txt"
cat >> "${ref}/source.txt" <<TXT
The terrain is the model ${world} (meshes/), placed in the world by the <include> of ${world}.sdf
(<pose> x y z roll pitch yaw). /sim/ground_truth/odom is the rover's pose in that world frame, so the
frame file ${name}-gt.r3vf (convert.py with the ground truth poses) is in it too.
TXT
echo "recorded ${bag}, reference in ${ref}"
