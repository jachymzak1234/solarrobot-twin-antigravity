#!/usr/bin/env bash
set -e

source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export SOLARROBOT_REPO_DIR="$REPO_DIR"
RUN_ID="pohorelice_demo_$(date +%Y%m%d_%H%M%S)"
BAG_DIR="${REPO_DIR}/sim_recordings/${RUN_ID}"
CSV_DIR="${BAG_DIR}/csv_export"

mkdir -p "${REPO_DIR}/sim_recordings"

echo "=================================================================="
echo " START AKCEPTACNIHO TESTU 1. DEMONSTRATORU: ${RUN_ID}"
echo "=================================================================="

# 1. Start nahravani rosbag2 (MCAP)
ros2 bag record -s mcap -o "${BAG_DIR}" \
  /odom /wheel_odom /estimated/odom /gnss/fix /gnss/aux/fix /gnss/heading \
  /imu/data /radar/points /machine_state /cmd_vel /tf /tf_static &
BAG_PID=$!
sleep 2

# 2. Start autonomni mise (20 cilovych bodu vrtu) se sim_time
ros2 run task_logic mission_controller --ros-args -p use_sim_time:=true &
MISSION_PID=$!

# 3. Test 3 rezimu GNSS za jizdy (NORMAL -> DEGRADED -> UNAVAILABLE -> NORMAL)
sleep 12
echo "[TEST GNSS] Prepinam na DEGRADED (6 s)..."
ros2 param set /synthetic_sensors gnss_mode DEGRADED
sleep 6
echo "[TEST GNSS] Prepinam na UNAVAILABLE (5 s - ocekavany FAULT a zastaveni)..."
ros2 param set /synthetic_sensors gnss_mode UNAVAILABLE
sleep 5
echo "[TEST GNSS] Obnovuji NORMAL (ocekavane pokracovani mise)..."
ros2 param set /synthetic_sensors gnss_mode NORMAL

# 4. Cekani na dokonceni vsech 20 vrtu (state=COMPLETE)
echo "[TEST] Cekam na dokonceni vsech 20 vrtu..."
while kill -0 "${MISSION_PID}" 2>/dev/null; do
  if grep -q ",COMPLETE," "${REPO_DIR}/sim_recordings/pohorelice_mission_log.csv" 2>/dev/null; then
    sleep 2
    kill -INT "${MISSION_PID}" 2>/dev/null || true
    break
  fi
  sleep 2
done
wait "${MISSION_PID}" 2>/dev/null || true

# 5. Korektni ukonceni rosbag2 zaznamu (SIGINT zapise metadata.yaml)
echo "[TEST] Ukoncuji rosbag2 zaznam..."
kill -INT "${BAG_PID}" 2>/dev/null || true
wait "${BAG_PID}" 2>/dev/null || true
sleep 1

# 6. Export CSV + metadata a vyhodnoceni metrik
echo "[TEST] Exportuji CSV a pocitam akceptacni metriky..."
ros2 run data_export bag_to_csv --bag "${BAG_DIR}" --out "${CSV_DIR}" --repo "${REPO_DIR}"
ros2 run validation evaluate_run --csv-dir "${CSV_DIR}" --repo "${REPO_DIR}"

echo "=================================================================="
echo " HOTOVO! Vsechny vystupy jsou ulozeny v: ${BAG_DIR}"
echo "=================================================================="
