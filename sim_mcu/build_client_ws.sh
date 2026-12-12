#!/usr/bin/env bash
# Build the native host micro-ROS client workspace (rmw_microxrcedds + rclc +
# microxrcedds typesupports) for PlatformIO `platform = native` (Sim MCU).
#
# Usage:
#   ./build_client_ws.sh [WS_DIR] [ROS_DISTRO] [EXTRA_PACKAGES_DIR]
#
# Requires an active ROS 2 installation (e.g. /opt/ros/<distro>/setup.bash)
# with colcon and vcs (python3-vcstool) or git.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="${1:-${SIM_MCU_WS:-$HOME/.cache/micro_ros_platformio/sim_mcu_ws/${ROS_DISTRO:-jazzy}}}"
DISTRO="${2:-${ROS_DISTRO:-jazzy}}"
EXTRA_PACKAGES_DIR="${3:-}"

if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
    if [ -f "/opt/ros/${DISTRO}/setup.bash" ]; then
        set +u
        # shellcheck disable=SC1090
        source "/opt/ros/${DISTRO}/setup.bash"
        set -u
    else
        echo "ERROR: ROS 2 (${DISTRO}) not sourced and /opt/ros/${DISTRO}/setup.bash not found." >&2
        exit 1
    fi
fi

mkdir -p "${WS_DIR}/src"
cd "${WS_DIR}"

REPOS_FILE="${WS_DIR}/client.repos"
sed "s/__DISTRO__/${DISTRO}/g" "${SCRIPT_DIR}/client.repos.txt" > "${REPOS_FILE}"

echo "[sim_mcu] Fetching micro-ROS client repos for distro=${DISTRO} into ${WS_DIR}/src ..."
if command -v vcs >/dev/null 2>&1; then
    vcs import --skip-existing --shallow src < "${REPOS_FILE}"
else
    python3 - "${REPOS_FILE}" "${WS_DIR}/src" <<'PY'
import os, subprocess, sys, yaml
repos_file, src_dir = sys.argv[1], sys.argv[2]
data = yaml.safe_load(open(repos_file))
for name, cfg in data.get("repositories", {}).items():
    dst = os.path.join(src_dir, name)
    if os.path.exists(dst):
        continue
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    subprocess.check_call(["git", "clone", "--depth", "1", "-b", cfg["version"], cfg["url"], dst])
PY
fi

# Optionally include project extra_packages (local packages + extra_packages.repos)
if [ -n "${EXTRA_PACKAGES_DIR}" ] && [ -d "${EXTRA_PACKAGES_DIR}" ]; then
    mkdir -p "${WS_DIR}/src/extra_packages"
    for item in "${EXTRA_PACKAGES_DIR}"/*; do
        [ -d "${item}" ] || continue
        base="$(basename "${item}")"
        ln -sfn "${item}" "${WS_DIR}/src/extra_packages/${base}"
    done
    if [ -f "${EXTRA_PACKAGES_DIR}/extra_packages.repos" ]; then
        if command -v vcs >/dev/null 2>&1; then
            vcs import --skip-existing --shallow "${WS_DIR}/src/extra_packages" < "${EXTRA_PACKAGES_DIR}/extra_packages.repos"
        else
            python3 - "${EXTRA_PACKAGES_DIR}/extra_packages.repos" "${WS_DIR}/src/extra_packages" <<'PY'
import os, subprocess, sys, yaml
repos_file, src_dir = sys.argv[1], sys.argv[2]
data = yaml.safe_load(open(repos_file))
for name, cfg in data.get("repositories", {}).items():
    dst = os.path.join(src_dir, name)
    if os.path.exists(dst):
        continue
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    subprocess.check_call(["git", "clone", "--depth", "1", "-b", cfg["version"], cfg["url"], dst])
PY
        fi
    fi
fi

# Skip rclc_examples (host demos not needed as a library) and test-only packages
for skip in \
    src/ros2/rclc/rclc_examples \
    src/ros2/common_interfaces/common_interfaces \
    src/ros2/common_interfaces/sensor_msgs_py \
    src/ros2/rcl_interfaces/test_msgs; do
    if [ -d "${skip}" ]; then
        touch "${skip}/COLCON_IGNORE"
    fi
done

echo "[sim_mcu] Pass 1: building rosidl_typesupport_microxrcedds generators & core client ..."
colcon build \
    --metas "${SCRIPT_DIR}/host.meta" \
    --packages-up-to \
        rosidl_typesupport_microxrcedds_c \
        rosidl_typesupport_microxrcedds_cpp \
        microxrcedds_client \
    --cmake-args \
        -DBUILD_TESTING=OFF \
        -DBUILD_SHARED_LIBS=ON

set +u
# shellcheck disable=SC1091
source "${WS_DIR}/install/local_setup.bash"
set -u

echo "[sim_mcu] Pass 2: building core interface typesupports (unique_identifier_msgs, action_msgs) ..."
colcon build \
    --metas "${SCRIPT_DIR}/host.meta" \
    --packages-up-to \
        unique_identifier_msgs \
        action_msgs \
    --cmake-args \
        -DBUILD_TESTING=OFF \
        -DBUILD_SHARED_LIBS=ON

set +u
# shellcheck disable=SC1091
source "${WS_DIR}/install/local_setup.bash"
set -u

echo "[sim_mcu] Pass 3: building full native micro-ROS client workspace ..."
colcon build \
    --metas "${SCRIPT_DIR}/host.meta" \
    --cmake-args \
        -DBUILD_TESTING=OFF \
        -DBUILD_SHARED_LIBS=ON

echo "[sim_mcu] Done! Export SIM_MCU_WS=${WS_DIR} before running 'pio run -e sim_mcu'."
