#!/usr/bin/env bash
# Copyright (c) 2025-present WATonomous. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
set -e

# ------------------------------------------------------------------------------------
# watod-setup-env.sh
# -------------------
# Generates a .env file for docker‑compose based on project & host settings.
#
# Usage (source so variables propagate):
#   . ./watod-setup-env.sh                   # normal local run
#   . ./watod-setup-env.sh --is-ci           # CI run (forces MODULES_DIR layout & skips UID/GID)
#
# Flags
#   --is-ci        Explicitly signal that we are running inside a CI agent.  *No autodetection*
#                  · Forces MODULES_DIR="$MONO_DIR/modules"
#                  · Omits SETUID / SETGID entries from the generated .env
#
# To override any variable, create a sibling script named `watod-config.sh` and define
# the desired env‑vars, e.g.  COMPOSE_PROJECT_NAME=<name>
# ------------------------------------------------------------------------------------

################################  Flag parsing  ######################################
# Auto-detect CI environment if not explicitly set
if [[ -n ${CI:-} || -n ${GITHUB_ACTIONS:-} ]]; then
  IS_CI=true
else
  IS_CI=false
fi

# Allow explicit override via command-line flag
for arg in "$@"; do
  case "$arg" in
    --is-ci) IS_CI=true ;;
  esac
done

################################  Safety checks  #####################################
if [ -f /.dockerenv ]; then
  echo "Please run this in the host machine (not in the Docker container)" >&2
  exit 1
fi

################################  Git branch  ########################################
# In CI, git is in detached HEAD state, so use CI environment variables
if $IS_CI && [[ -n ${SOURCE_BRANCH:-} ]]; then
  BRANCH=${BRANCH:-$SOURCE_BRANCH}
  echo "[setup-env] CI mode: using SOURCE_BRANCH → $BRANCH"
elif command -v git >/dev/null 2>&1; then
  BRANCH=${BRANCH:-$(git branch --show-current)}
  if [[ -z $BRANCH ]]; then
    echo 'Error: git branch is empty (detached HEAD?). Set BRANCH or SOURCE_BRANCH environment variable.' >&2
    exit 1
  fi
else
  echo 'Error: git is not installed.' >&2
  exit 1
fi

################################  Paths & Layout  ####################################
# Force MODULES_DIR and MONO_DIR layout when running in CI
if $IS_CI; then
  git_root=$(git rev-parse --show-toplevel 2>/dev/null)
  MONO_DIR="$git_root"
  MODULES_DIR="$MONO_DIR/modules"
  echo "[setup-env] CI mode: forcing MODULES_DIR → $MODULES_DIR"
fi

################################  Configuration  #####################################

COMPOSE_PROJECT_NAME=${COMPOSE_PROJECT_NAME:-watod_$USER}

# WATCloud mode: use watcloud compose file as the base for extends
WATCLOUD_MODE=${WATCLOUD_MODE:-false}
if [[ "$WATCLOUD_MODE" == "true" ]]; then
  COMPOSE_EXTEND_FILE="docker-compose.watcloud.yaml"
else
  COMPOSE_EXTEND_FILE="docker-compose.yaml"
fi

# Shared image-tagging helpers (base diff detection + per-module env hashing)
source "$MONO_DIR/watod_scripts/watod-image-tags.sh"

# Tagging mode: CI defaults to "branch" (for GHCR tags); local defaults to "auto"
if [[ -z "${IMAGE_TAG_MODE:-}" ]]; then
  if $IS_CI; then
    IMAGE_TAG_MODE="branch"
  else
    IMAGE_TAG_MODE="auto"
  fi
fi

# Deploy/test/source tag:
#   - Explicit TAG always wins
#   - CI or IMAGE_TAG_MODE=branch uses the sanitized git branch
#   - Local auto/shared uses floating "local" (or "local-<COMPOSE_PROJECT_NAME>" when customized)
if [[ -n "${TAG:-}" ]]; then
  TAG="$(watod_sanitize_tag "$TAG")"
elif $IS_CI || [[ "$IMAGE_TAG_MODE" == "branch" ]]; then
  TAG="$(watod_sanitize_tag "$BRANCH")"
else
  if [[ "$COMPOSE_PROJECT_NAME" != "watod_${USER}" ]]; then
    clean_project="$(watod_sanitize_tag "${COMPOSE_PROJECT_NAME#local-}")"
    TAG="local-${clean_project}"
  else
    TAG="local"
  fi
fi

# Git metadata stamped on deploy images for stale-build warnings on `watod up`
GIT_BRANCH="$BRANCH"
GIT_COMMIT="$(git -C "$MONO_DIR" rev-parse --short HEAD 2>/dev/null || echo unknown)"

# Registry
# Defaults to this repo's ghcr.io namespace: in CI from GITHUB_REPOSITORY, locally from
# the git origin remote, so repos created from the template never share images.
if [[ -z ${REGISTRY_URL:-} ]]; then
  repo_slug=${GITHUB_REPOSITORY:-}
  if [[ -z $repo_slug ]]; then
    repo_slug=$(git remote get-url origin 2>/dev/null | sed -E 's#^(https://[^/]+/|git@[^:]+:)##; s#\.git$##' || true)
  fi
  repo_slug=${repo_slug:-watonomous/wato_monorepo_template}
  REGISTRY_URL="ghcr.io/$(echo "$repo_slug" | tr '[:upper:]' '[:lower:]')"
fi
REGISTRY="${REGISTRY_URL%%/*}"
REPOSITORY="${REGISTRY_URL##*/}"

# Bags directory
BAG_DIRECTORY=${BAG_DIRECTORY:-"$MONO_DIR/bags"}

# ROS 2 Middleware configuration
# f1tenth uses CycloneDDS (Zenoh is specific to the full-scale car)
RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-"rmw_cyclonedds_cpp"}

# Zenoh configuration URIs (paths inside Docker containers)
ZENOH_ROUTER_CONFIG_URI=${ZENOH_ROUTER_CONFIG_URI:-"/opt/watonomous/rmw_zenoh_router_config.json5"}
ZENOH_SESSION_CONFIG_URI=${ZENOH_SESSION_CONFIG_URI:-"/opt/watonomous/rmw_zenoh_session_config.json5"}

# Docker socket path (needed for log viewer)
# DOCKER_HOST should be automaticall set in any WATCloud SLURM session
DOCKER_HOST=${DOCKER_HOST:-unix:///var/run/docker.sock}
DOCKER_SOCKET_PATH=${DOCKER_HOST#unix://} # strip the "unix://" prefix to get path

################################  Image names  #######################################
# NOTE: ALL IMAGE NAMES MUST BE IN THE FORMAT <COMPOSE_FILE>_<SERVICE>

# Infrastructure
INFRASTRUCTURE_IMAGE=${INFRASTRUCTURE_IMAGE:-"$REGISTRY_URL/infrastructure/infrastructure"}
: "${FOXGLOVE_BRIDGE_SEND_BUFFER_LIMIT_BYTES:=67108864}"

# Perception
PERCEPTION_IMAGE=${PERCEPTION_IMAGE:-"$REGISTRY_URL/perception/perception"}

# World Modeling
WORLD_MODELING_IMAGE=${WORLD_MODELING_IMAGE:-"$REGISTRY_URL/world_modeling/world_modeling"}

# Action
ACTION_IMAGE=${ACTION_IMAGE:-"$REGISTRY_URL/action/action"}

# Interfacing
INTERFACING_IMAGE=${INTERFACING_IMAGE:-"$REGISTRY_URL/interfacing/interfacing"}

# Sim (AutoDRIVE adapter)
SIM_IMAGE=${SIM_IMAGE:-"$REGISTRY_URL/sim/sim"}

################################  f1tenth platform  ##################################
# car on a Jetson, sim anywhere else (watod detects it; this covers sourcing the script directly)
if [[ -z ${PLATFORM:-} ]]; then
  if [[ -f /etc/nv_tegra_release ]]; then PLATFORM="car"; else PLATFORM="sim"; fi
fi
# true to run slam_toolbox (mapping) instead of localization
MAPPING=${MAPPING:-"false"}
# Controller and local planner in action: file names in action_bringup/launch/{controllers,local_planners}/
CONTROLLER=${CONTROLLER:-"pure_pursuit"}
LOCAL_PLANNER=${LOCAL_PLANNER:-"none"}
# Teleop input in interfacing: gamepad (joy_node) or keyboard (`watod teleop`), both through joypad_node
TELEOP=${TELEOP:-"gamepad"}
# Track: a folder in world_modeling/race_tracks/tracks/ (map + raceline). Car: the office; sim: AutoDRIVE
if [[ -z ${TRACK:-} ]]; then
  if [[ "$PLATFORM" == "car" ]]; then TRACK="wato_office"; else TRACK="autodrive"; fi
fi
# Driving direction on the track: ccw or cw uses its raceline_<dir>.csv (and raceline_mppi_<dir>.csv);
# empty = its raceline.csv (the track's default direction, see its track_info.yaml)
DIRECTION=${DIRECTION:-""}
# true to start the Intel RealSense driver in interfacing (IMU on /camera/camera/imu)
REALSENSE=${REALSENSE:-"false"}
# Older switch: true = REALSENSE_MODE=depth (color + depth @ 30 Hz) when REALSENSE_MODE is unset
REALSENSE_IMAGES=${REALSENSE_IMAGES:-"false"}
# RealSense streams: a file in interfacing_bringup/config/realsense_modes/ (imu, depth, data, vslam).
# Unset: depth when REALSENSE_IMAGES=true (the older switch), else imu
if [[ -z ${REALSENSE_MODE:-} ]]; then
  if [[ "$REALSENSE_IMAGES" == "true" ]]; then REALSENSE_MODE="depth"; else REALSENSE_MODE="imu"; fi
fi
# Depth aligned to color: true, false or auto (on in data mode only; resolved in interfacing.launch.yaml)
REALSENSE_ALIGN=${REALSENSE_ALIGN:-"auto"}
# true to start the INA226 I2C 4S Jetson battery monitor (/hal/jetson_battery)
JETSON_BATTERY=${JETSON_BATTERY:-"false"}
# true to start the PhidgetSpatial chassis IMU on USB (/hal/imu_chassis)
CHASSIS_IMU=${CHASSIS_IMU:-"false"}
# Topic preset for `watod bag record` with no topics (bag_presets/<name>.txt); "" = none.
# Unset: the platform's preset; on the car car_data when aligned depth is on (data mode, or
# depth mode with REALSENSE_ALIGN=true; same rule as interfacing.launch.yaml), car_vslam in vslam
# mode. car_data records only aligned depth, so without alignment the car preset stays
if [[ -z ${BAG_PRESET+x} ]]; then
  BAG_PRESET="$PLATFORM"
  if [[ "$PLATFORM" == "car" && "$REALSENSE" == "true" ]]; then
    if [[ ( "$REALSENSE_MODE" == "data" || "$REALSENSE_MODE" == "depth" ) && \
          ( "$REALSENSE_ALIGN" == "true" || ( "$REALSENSE_ALIGN" == "auto" && "$REALSENSE_MODE" == "data" ) ) ]]; then
      BAG_PRESET="car_data"
    fi
    if [[ "$REALSENSE_MODE" == "vslam" ]]; then BAG_PRESET="car_vslam"; fi
  fi
fi
# CPUs for the bag recorder container (docker --cpuset-cpus), so recording can't starve the
# particle filter. Car default: the last two of the Orin's six cores. Empty = no limit.
if [[ -z ${BAG_CPUSET+x} ]]; then
  if [[ "$PLATFORM" == "car" ]]; then BAG_CPUSET="4,5"; else BAG_CPUSET=""; fi
fi
# Source of /hal/imu: realsense, vesc, none or auto (resolved in interfacing.launch.yaml)
IMU=${IMU:-"auto"}
# What publishes /hal/localization/odom: pf, truth, none or auto (car: pf; sim: truth)
LOCALIZATION=${LOCALIZATION:-"auto"}
# true to publish the particle filter's /pf/viz/* debug topics (they slow it down)
PF_VIZ=${PF_VIZ:-"false"}
# nvidia or none: picks the GPU or CPU base for action, perception and world_modeling.
# Jetson -> nvidia; x86 -> nvidia only if nvidia-smi works and Docker has the nvidia runtime.
if [[ -z "${GPU:-}" ]]; then
  if [[ -f /etc/nv_tegra_release ]]; then
    GPU="nvidia"
  elif command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1; then
    if docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q nvidia; then
      GPU="nvidia"
    else
      GPU="none"
      echo "Warning: NVIDIA GPU found but Docker has no nvidia runtime; running CPU-only." >&2
      echo "         Install the NVIDIA Container Toolkit to use the GPU." >&2
    fi
  else
    GPU="none"
  fi
fi

################################  UID / GID  #########################################
SETUID=$(id -u)
SETGID=$(id -g)
USERNAME=${USERNAME:-$USER}

################################  Ports  #############################################
BASE_PORT=${BASE_PORT:-$((SETUID*20))}
GUI_TOOLS_VNC_PORT=${GUI_TOOLS_VNC_PORT:-$((BASE_PORT+1))}
FOXGLOVE_BRIDGE_PORT=${FOXGLOVE_BRIDGE_PORT:-$((BASE_PORT+2))}

################################  Claude Code  #######################################
CLAUDE_CODE=${CLAUDE_CODE:-"true"}

############################  ROS DOMAIN ID  #########################################
# f1tenth: one shared domain so laptops and the car see each other over DDS
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

############################  Base & Per-Module Env Tags  #############################
watod_resolve_base_images

if $IS_CI || [[ "$IMAGE_TAG_MODE" == "branch" ]]; then
  INFRASTRUCTURE_DEPS_TAG="$TAG"; INFRASTRUCTURE_DEV_TAG="$TAG"
  INTERFACING_DEPS_TAG="$TAG";    INTERFACING_DEV_TAG="$TAG"
  PERCEPTION_DEPS_TAG="$TAG";     PERCEPTION_DEV_TAG="$TAG"
  WORLD_MODELING_DEPS_TAG="$TAG"; WORLD_MODELING_DEV_TAG="$TAG"
  ACTION_DEPS_TAG="$TAG";         ACTION_DEV_TAG="$TAG"
  SIM_DEPS_TAG="$TAG";            SIM_DEV_TAG="$TAG"
else
  INFRASTRUCTURE_DEPS_TAG="$(watod_module_deps_hash "$MONO_DIR" infrastructure "$GPU")"
  INFRASTRUCTURE_DEV_TAG="$(watod_module_dev_hash "$MONO_DIR" infrastructure "$INFRASTRUCTURE_DEPS_TAG" "$CLAUDE_CODE" "$USERNAME" "$SETUID" "$SETGID")"

  INTERFACING_DEPS_TAG="$(watod_module_deps_hash "$MONO_DIR" interfacing "$GPU")"
  INTERFACING_DEV_TAG="$(watod_module_dev_hash "$MONO_DIR" interfacing "$INTERFACING_DEPS_TAG" "$CLAUDE_CODE" "$USERNAME" "$SETUID" "$SETGID")"

  PERCEPTION_DEPS_TAG="$(watod_module_deps_hash "$MONO_DIR" perception "$GPU")"
  PERCEPTION_DEV_TAG="$(watod_module_dev_hash "$MONO_DIR" perception "$PERCEPTION_DEPS_TAG" "$CLAUDE_CODE" "$USERNAME" "$SETUID" "$SETGID")"

  WORLD_MODELING_DEPS_TAG="$(watod_module_deps_hash "$MONO_DIR" world_modeling "$GPU")"
  WORLD_MODELING_DEV_TAG="$(watod_module_dev_hash "$MONO_DIR" world_modeling "$WORLD_MODELING_DEPS_TAG" "$CLAUDE_CODE" "$USERNAME" "$SETUID" "$SETGID")"

  ACTION_DEPS_TAG="$(watod_module_deps_hash "$MONO_DIR" action "$GPU")"
  ACTION_DEV_TAG="$(watod_module_dev_hash "$MONO_DIR" action "$ACTION_DEPS_TAG" "$CLAUDE_CODE" "$USERNAME" "$SETUID" "$SETGID")"

  SIM_DEPS_TAG="$(watod_module_deps_hash "$MONO_DIR" sim "$GPU")"
  SIM_DEV_TAG="$(watod_module_dev_hash "$MONO_DIR" sim "$SIM_DEPS_TAG" "$CLAUDE_CODE" "$USERNAME" "$SETUID" "$SETGID")"
fi

echo "[setup-env] mode=${IMAGE_TAG_MODE} (base=${BASE_TAG_MODE}) deploy_tag=${TAG} cpu_base=${BASE_TAG_CPU}"

################################  Write .env  ########################################

mkdir -p "$MODULES_DIR"
ENV_FILE="$MODULES_DIR/.env"
echo "# Auto-generated by ${BASH_SOURCE[0]}. Edit at own risk." > "$ENV_FILE"

# Helper for clean appends
append() { echo "$1=$2" >> "$ENV_FILE"; }

# General paths
append "MODULES_DIR" "$MODULES_DIR"
append "MONO_DIR" "$MONO_DIR"

append "COMPOSE_DOCKER_CLI_BUILD" "1"
append "COMPOSE_PROJECT_NAME" "$COMPOSE_PROJECT_NAME"
append "COMPOSE_EXTEND_FILE" "$COMPOSE_EXTEND_FILE"

append "IMAGE_TAG_MODE" "$IMAGE_TAG_MODE"
append "BASE_TAG_MODE" "$BASE_TAG_MODE"
append "TAG" "$TAG"
append "GIT_BRANCH" "$GIT_BRANCH"
append "GIT_COMMIT" "$GIT_COMMIT"
append "BASE_IMAGE_CPU" "$BASE_IMAGE_CPU"
append "BASE_IMAGE_AMD64_NVIDIA" "$BASE_IMAGE_AMD64_NVIDIA"
append "BASE_IMAGE_ARM64_NVIDIA" "$BASE_IMAGE_ARM64_NVIDIA"

if ! $IS_CI; then
  append "SETUID" "$SETUID"
  append "SETGID" "$SETGID"
  append "USERNAME" "$USERNAME"
fi

append "BASE_PORT" "$BASE_PORT"
append "GUI_TOOLS_VNC_PORT" "$GUI_TOOLS_VNC_PORT"
append "FOXGLOVE_BRIDGE_PORT" "$FOXGLOVE_BRIDGE_PORT"

# Claude Code
append "CLAUDE_CODE" "$CLAUDE_CODE"


append "REGISTRY_URL" "$REGISTRY_URL"
append "REGISTRY" "$REGISTRY"
append "REPOSITORY" "$REPOSITORY"

# Image variables
append "INFRASTRUCTURE_IMAGE" "$INFRASTRUCTURE_IMAGE"
append "INFRASTRUCTURE_DEPS_TAG" "$INFRASTRUCTURE_DEPS_TAG"
append "INFRASTRUCTURE_DEV_TAG" "$INFRASTRUCTURE_DEV_TAG"
append "FOXGLOVE_BRIDGE_SEND_BUFFER_LIMIT_BYTES" "$FOXGLOVE_BRIDGE_SEND_BUFFER_LIMIT_BYTES"

append "PERCEPTION_IMAGE" "$PERCEPTION_IMAGE"
append "PERCEPTION_DEPS_TAG" "$PERCEPTION_DEPS_TAG"
append "PERCEPTION_DEV_TAG" "$PERCEPTION_DEV_TAG"

append "WORLD_MODELING_IMAGE" "$WORLD_MODELING_IMAGE"
append "WORLD_MODELING_DEPS_TAG" "$WORLD_MODELING_DEPS_TAG"
append "WORLD_MODELING_DEV_TAG" "$WORLD_MODELING_DEV_TAG"

append "ACTION_IMAGE" "$ACTION_IMAGE"
append "ACTION_DEPS_TAG" "$ACTION_DEPS_TAG"
append "ACTION_DEV_TAG" "$ACTION_DEV_TAG"

append "INTERFACING_IMAGE" "$INTERFACING_IMAGE"
append "INTERFACING_DEPS_TAG" "$INTERFACING_DEPS_TAG"
append "INTERFACING_DEV_TAG" "$INTERFACING_DEV_TAG"

append "SIM_IMAGE" "$SIM_IMAGE"
append "SIM_DEPS_TAG" "$SIM_DEPS_TAG"
append "SIM_DEV_TAG" "$SIM_DEV_TAG"

# f1tenth platform
append "PLATFORM" "$PLATFORM"
append "MAPPING" "$MAPPING"
append "CONTROLLER" "$CONTROLLER"
append "LOCAL_PLANNER" "$LOCAL_PLANNER"
append "TELEOP" "$TELEOP"
append "TRACK" "$TRACK"
append "DIRECTION" "$DIRECTION"
append "REALSENSE" "$REALSENSE"
append "REALSENSE_IMAGES" "$REALSENSE_IMAGES"
append "REALSENSE_MODE" "$REALSENSE_MODE"
append "REALSENSE_ALIGN" "$REALSENSE_ALIGN"
append "JETSON_BATTERY" "$JETSON_BATTERY"
append "CHASSIS_IMU" "$CHASSIS_IMU"
append "IMU" "$IMU"
append "LOCALIZATION" "$LOCALIZATION"
append "PF_VIZ" "$PF_VIZ"
append "GPU" "$GPU"

# ROS 2 Middleware
append "RMW_IMPLEMENTATION" "$RMW_IMPLEMENTATION"

# Zenoh configuration
append "ZENOH_ROUTER_CONFIG_URI" "$ZENOH_ROUTER_CONFIG_URI"
append "ZENOH_SESSION_CONFIG_URI" "$ZENOH_SESSION_CONFIG_URI"

append "ROS_DOMAIN_ID" "$ROS_DOMAIN_ID"

# Bag recording
append "BAG_DIRECTORY" "$BAG_DIRECTORY"

# Docker socket (needed for log viewer)
append "DOCKER_SOCKET_PATH" "$DOCKER_SOCKET_PATH"

echo "[setup-env] .env generated at $ENV_FILE"
