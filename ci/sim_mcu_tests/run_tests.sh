#!/usr/bin/env bash
# End-to-end Sim MCU CI tests for micro_ros_platformio:
#   1. ci (Int32 publisher + extra_packages typesupport)
#   2. service (AddTwoInts server)
#   3. action (Fibonacci action server)
#   4. param (rclc_parameter server get/set)
set -euo pipefail

TESTS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CI_DIR="$(cd "${TESTS_DIR}/.." && pwd)"
AGENT_PORT="${SIM_MCU_AGENT_PORT:-8888}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-57}"
export SIM_MCU_AGENT_IP="127.0.0.1"
export SIM_MCU_AGENT_PORT="${AGENT_PORT}"

echo "=== [1/2] Building Sim MCU binaries ==="
(cd "${CI_DIR}" && pio run -e sim_mcu)
(cd "${TESTS_DIR}" && pio run -e service -e action -e param)

echo "=== [2/2] Starting micro_ros_agent udp4 --port ${AGENT_PORT} (ROS_DOMAIN_ID=${ROS_DOMAIN_ID}) ==="
if [ -n "${SIM_MCU_WS:-}" ] && [ -f "${SIM_MCU_WS}/install/local_setup.bash" ]; then
  set +u
  # shellcheck disable=SC1091
  source "${SIM_MCU_WS}/install/local_setup.bash"
  set -u
fi
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

AGENT_LOG="$(mktemp)"
ros2 run micro_ros_agent micro_ros_agent udp4 --port "${AGENT_PORT}" -v4 >"${AGENT_LOG}" 2>&1 &
AGENT_PID=$!
cleanup() {
  kill "${AGENT_PID}" 2>/dev/null || true
  wait "${AGENT_PID}" 2>/dev/null || true
  rm -f "${AGENT_LOG}"
}
trap cleanup EXIT
sleep 2
kill -0 "${AGENT_PID}" 2>/dev/null || { echo "Agent failed to start:"; cat "${AGENT_LOG}"; exit 1; }

run_test() {
  local name="$1"
  local bin="$2"
  local check_cmd="$3"
  echo "--- Live test: ${name} ---"
  local sim_log
  sim_log="$(mktemp)"
  RMW_IMPLEMENTATION=rmw_microxrcedds "${bin}" >"${sim_log}" 2>&1 &
  local sim_pid=$!
  local rc=0
  if ! timeout 30 bash -c "${check_cmd}"; then
    rc=1
  fi
  kill "${sim_pid}" 2>/dev/null || true
  wait "${sim_pid}" 2>/dev/null || true
  if [ "${rc}" -ne 0 ]; then
    echo "FAIL: ${name}"
    echo "--- sim log ---"
    cat "${sim_log}"
    echo "--- agent log (tail) ---"
    tail -n 30 "${AGENT_LOG}"
    rm -f "${sim_log}"
    exit 1
  fi
  echo "PASS: ${name}"
  rm -f "${sim_log}"
}

run_test "publisher (/microros_platformio_publisher)" \
  "${CI_DIR}/.pio/build/sim_mcu/program" \
  "ros2 topic echo --once /microros_platformio_publisher std_msgs/msg/Int32 | grep -q 'data:'"

run_test "service (/sim_add_two_ints)" \
  "${TESTS_DIR}/.pio/build/service/program" \
  "until ros2 service list | grep -q '/sim_add_two_ints'; do sleep 0.5; done; ros2 service call /sim_add_two_ints example_interfaces/srv/AddTwoInts '{a: 19, b: 23}' | grep -q 'sum=42'"

run_test "action (/sim_fibonacci)" \
  "${TESTS_DIR}/.pio/build/action/program" \
  "until ros2 action list | grep -q '/sim_fibonacci'; do sleep 0.5; done; ros2 action send_goal --feedback /sim_fibonacci example_interfaces/action/Fibonacci '{order: 6}' | grep -q 'SUCCEEDED'"

run_test "parameter server (/sim_mcu_param_node)" \
  "${TESTS_DIR}/.pio/build/param/program" \
  "until ros2 node list --no-daemon | grep -q 'sim_mcu_param_node'; do sleep 0.5; done; \
   until ros2 param get --no-daemon /sim_mcu_param_node rate_ms 2>/dev/null | grep -q '1000'; do sleep 0.5; done; \
   until ros2 param set --no-daemon /sim_mcu_param_node rate_ms 500 2>/dev/null | grep -q 'Set parameter successful'; do sleep 0.5; done; \
   until ros2 param get --no-daemon /sim_mcu_param_node rate_ms 2>/dev/null | grep -q '500'; do sleep 0.5; done"

echo "=== ALL MICRO_ROS_PLATFORMIO SIM MCU CI TESTS PASSED ==="
