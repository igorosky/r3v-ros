#!/bin/bash
# Runs the measurements of r3v-docs/plan_eksperymentow.typ in docker. Only the
# results directory (and the data directory) are written on the host.
#
#   experiments/run.sh [options]           every stage, see experiments/README.md
#   experiments/run.sh --quick             small sweeps (about 15 min), to test the setup
#   experiments/run.sh --only V1,R3        chosen stages (prepare always runs first)
#   experiments/run.sh record-sim          record a drive in the Gazebo simulation (laptop)
#   experiments/run.sh record-bag [--name NAME] [--duration S] [--domain N] [--zed]
#                                          record the rover's topics (Jetson, stack running)
#
# Options of this script:
#   --data DIR        downloads, frame files, recordings [experiments/data]
#   --out DIR         results go to DIR/<host>-<date> [experiments/results]
#   --resume DIR      add to the results directory DIR of an earlier run (e.g. after
#                     it was interrupted, with --only): the stages that run again move
#                     their old results to DIR/superseded/, meta goes to meta/resume-<date>
#   --performance     laptop: switch the power profile to performance, restore it afterwards
#   --rebuild         build the image again
# Everything else goes to run_experiments.py: --quick, --only, --skip, --reps N,
# --max-frames N, --v4-frames N, --system-seconds S, --no-download, --no-synthetic,
# --download-reference, --keep-video, --role rover|station (S3 over two machines).
set -eo pipefail

here=$(cd "$(dirname "$0")" && pwd)
repo=$(dirname "${here}")
data=${here}/data
out_root=${here}/results
image=r3v-experiments:humble
performance=0
rebuild=0
pass=()
role=
resume=

usage() { sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'; }

build_image() {
  if [ "${rebuild}" = 1 ] || ! docker image inspect "${image}" > /dev/null 2>&1; then
    local base=ros:humble-ros-base
    # The rover's base image (ROS humble, cyclonedds) when it is here: shares its layers
    if docker image inspect scorpioorganization/scorpio_base_image:humble > /dev/null 2>&1; then
      base=scorpioorganization/scorpio_base_image:humble
    fi
    echo "building ${image} from ${base}"
    tar -C "${repo}" -c r3v_interfaces/package.xml r3v_ros/package.xml \
        experiments/docker/Dockerfile \
      | docker build -f experiments/docker/Dockerfile --build-arg "BASE_IMAGE=${base}" \
          -t "${image}" -
  fi
}

# GPU access of the container and the platform name
gpu_args() {
  if [ -f /etc/nv_tegra_release ]; then
    platform=jetson
    gpu=(--runtime nvidia --privileged -e NVIDIA_DRIVER_CAPABILITIES=all
         -e VK_ICD_FILENAMES=/etc/vulkan/icd.d/nvidia_icd.json)
  else
    platform=laptop
    gpu=()
    if [ -d /dev/dri ]; then
      gpu+=(--device /dev/dri)
      for g in $(stat -c %g /dev/dri/* 2> /dev/null | sort -u); do gpu+=(--group-add "${g}"); done
    fi
    # Without it wgpu may pick lavapipe (CPU) over the iGPU
    local icd=${R3V_VK_ICD:-}
    if [ -z "${icd}" ] && lspci 2> /dev/null | grep -Eiq '(VGA|Display).*Intel'; then
      icd=/usr/share/vulkan/icd.d/intel_icd.x86_64.json
    fi
    [ -n "${icd}" ] && gpu+=(-e "VK_ICD_FILENAMES=${icd}")
  fi
}

ros_env() {
  local localhost=1
  [ -n "${role}" ] && localhost=0
  echo -e "ROS_DOMAIN_ID=${R3V_DOMAIN:-77}\nROS_LOCALHOST_ONLY=${localhost}\nRMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
}

# The robots of R5 and the meshes of the rover's URDF (S1)
robot_mounts() {
  robots=()
  if [ -d "${data}/robots" ]; then
    robots=(-v "${data}/robots:/robots:ro")
    return
  fi
  local scorpio8=${repo}/../r3v-renderer/assets
  [ -f "${scorpio8}/scorpio8.urdf.xacro" ] && robots+=(-v "$(cd "${scorpio8}" && pwd):/robots/scorpio8:ro")
  for d in "${HOME}/s9_jetson/ros2_ws/src/core/description" "${HOME}/ros2_ws/src/core/description"; do
    if [ -f "${d}/urdf/scorpio9.urdf.xacro" ]; then
      robots+=(-v "${d}:/robots/description:ro")
      break
    fi
  done
}

write_meta() {
  local meta=$1
  shift
  mkdir -p "${meta}"
  {
    echo "date: $(date -Is)"
    echo "host: $(hostname)"
    echo "platform: ${platform}"
    echo "args: $*"
    uname -a
    grep PRETTY_NAME /etc/os-release
    echo; lscpu
    echo; free -h
    echo; df -h "${out}"
    echo; lspci 2> /dev/null | grep -Ei 'vga|display|3d' || true
    echo; echo "cpu governor: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2> /dev/null)"
    echo "power profile: $(powerprofilesctl get 2> /dev/null || echo n/a)"
    if [ -f /etc/nv_tegra_release ]; then
      echo; cat /etc/nv_tegra_release
      echo; nvpmodel -q 2> /dev/null || sudo -n nvpmodel -q 2> /dev/null || echo "nvpmodel -q: n/a"
      echo; sudo -n jetson_clocks --show 2> /dev/null || echo "jetson_clocks --show: needs sudo"
    fi
    echo; docker version --format 'docker {{.Server.Version}}'
    echo; echo "running containers:"; docker ps --format '{{.Names}} {{.Image}}'
    echo; chronyc tracking 2> /dev/null || true
  } > "${meta}/system.txt" 2>&1
  {
    git -C "${repo}" log -1 --format='r3v-ros %H %cd %s'
    git -C "${repo}" submodule status
    echo; git -C "${repo}" status --short
  } > "${meta}/git.txt" 2>&1
  git -C "${repo}" diff --submodule=diff > "${meta}/diff.patch" 2>&1 || true
}

record_bag() {
  local name=rover-$(date +%Y%m%d-%H%M%S) duration=300 domain=3 zed=0
  while [ $# -gt 0 ]; do
    case "$1" in
      --name) name=$2; shift 2 ;;
      --duration) duration=$2; shift 2 ;;
      --domain) domain=$2; shift 2 ;;
      --zed) zed=1; shift ;;
      *) echo "unknown option $1"; exit 2 ;;
    esac
  done
  local topics=(/fast_lio/cloud_registered_body_filtered /fast_lio/cloud_registered_body
                /tf /tf_static /robot_description /joint_states)
  if [ "${zed}" = 1 ]; then
    name=${name}-zed
    topics=(/zed/zed_node/point_cloud/cloud_registered /tf /tf_static /robot_description)
  fi
  build_image
  mkdir -p "${data}/bags"
  echo "recording ${topics[*]} for ${duration} s into ${data}/bags/${name} (Ctrl-C stops early)"
  docker run --rm -it --network host --ipc host -e "ROS_DOMAIN_ID=${domain}" \
    -e ROS_LOCALHOST_ONLY=1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -v "${data}/bags:/bags" "${image}" bash -c "
      source /opt/ros/humble/setup.bash
      timeout --foreground -s INT ${duration} ros2 bag record -o /bags/${name} -s mcap \
        --storage-preset-profile zstd_fast ${topics[*]}
      chown -R $(id -u):$(id -g) /bags/${name}" || true
  if [ "${zed}" = 1 ]; then
    echo '{"cloud_topic": "/zed/zed_node/point_cloud/cloud_registered", "fixed_frame": "map", "system_runs": false}' \
      > "${data}/bags/${name}/r3v-experiment.json"
  fi
  echo "done: ${data}/bags/${name}"
}

case "${1:-}" in
  record-sim) shift; exec "${here}/scripts/record_sim.sh" --data "${data}" "$@" ;;
  record-bag) shift; record_bag "$@"; exit 0 ;;
esac

while [ $# -gt 0 ]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --data) data=$2; shift 2 ;;
    --out) out_root=$2; shift 2 ;;
    --resume) resume=$2; pass+=(--resume); shift 2 ;;
    --performance) performance=1; shift ;;
    --rebuild) rebuild=1; shift ;;
    --role) role=$2; pass+=("$1" "$2"); shift 2 ;;
    *) pass+=("$1"); shift ;;
  esac
done

command -v docker > /dev/null || { echo "docker is needed"; exit 1; }
mkdir -p "${data}" "${out_root}"
data=$(cd "${data}" && pwd)
if [ -n "${resume}" ]; then
  [ -f "${resume}/logs/status.csv" ] || { echo "${resume} is not a results directory"; exit 1; }
  out=$(cd "${resume}" && pwd)
  meta=${out}/meta/resume-$(date +%Y%m%d-%H%M%S)
else
  suffix=
  [[ " ${pass[*]} " == *" --quick "* ]] && suffix=-quick
  out=$(cd "${out_root}" && pwd)/$(hostname)-$(date +%Y%m%d-%H%M%S)${suffix}
  meta=${out}/meta
fi
mkdir -p "${meta}"
gpu_args
robot_mounts

# Checks: they warn, the run goes on
free_gb=$(df -BG --output=avail "${out}" | tail -1 | tr -dc 0-9)
[ "${free_gb}" -lt 15 ] && echo "warning: only ${free_gb} GB free on the results disk"
busy=$(docker ps --format '{{.Names}}' | grep -Ei 'r3v|lio|lidar|simulation|zed|pointcloud' || true)
[ -n "${busy}" ] && echo "warning: these containers run and skew the measurements: ${busy//$'\n'/ }"
old_profile=
if [ "${platform}" = laptop ] && command -v powerprofilesctl > /dev/null; then
  profile=$(powerprofilesctl get)
  if [ "${profile}" != performance ]; then
    if [ "${performance}" = 1 ]; then
      old_profile=${profile}
      powerprofilesctl set performance
      echo "power profile: performance (was ${old_profile})"
    else
      echo "warning: power profile ${profile}, results drift; --performance switches it"
    fi
  fi
fi
if [ "${platform}" = jetson ] && ! nvpmodel -q 2> /dev/null | grep -q MAXN; then
  echo "warning: the Jetson is not in MAXN; for stable results: sudo nvpmodel -m 0 && sudo jetson_clocks"
fi

write_meta "${meta}" "${pass[@]}"
build_image

tegra_pid=
if command -v tegrastats > /dev/null; then
  tegrastats --interval 500 > "${meta}/tegrastats.log" 2>&1 &
  tegra_pid=$!
fi
cleanup() {
  [ -n "${tegra_pid}" ] && kill "${tegra_pid}" 2> /dev/null || true
  [ -n "${old_profile}" ] && powerprofilesctl set "${old_profile}" && echo "power profile: ${old_profile} again"
  # The container writes as root
  docker run --rm -v "${out}:/r" -v "${data}:/d" "${image}" \
    chown -R "$(id -u):$(id -g)" /r /d > /dev/null 2>&1 || true
}
trap cleanup EXIT

echo "results: ${out}"
env_file=${meta}/ros.env
ros_env > "${env_file}"
docker run --rm --name "r3v-experiments-$$" --network host --ipc host \
  --env-file "${env_file}" \
  -v "${repo}:/src:ro" -v "${data}:/data" -v "${out}:/results" -v r3v-exp-cache:/cache \
  "${robots[@]}" "${gpu[@]}" \
  "${image}" bash /src/experiments/scripts/in_container.sh "${pass[@]}" \
  2>&1 | tee -a "${meta}/console.log"
echo "results: ${out}"
