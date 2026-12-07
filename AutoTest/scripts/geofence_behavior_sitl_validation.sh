#!/usr/bin/env bash
# @file geofence_behavior_sitl_validation.sh
# @brief 三機 SITL 地理圍籬行為驗證：生效、越界拒絕、圍籬內移動、飛行中縮小圍籬、清除與降落
# @author Taiphoon Agent Team
# @date 2026-12-07
#
# 用法（於專案根目錄）：
#   bash AutoTest/scripts/geofence_behavior_sitl_validation.sh
#   bash AutoTest/scripts/geofence_behavior_sitl_validation.sh --compose-file AutoTest/scripts/compose.no-ssh-agent.yml
#   --compose-file：額外疊加的 compose 檔（可重複），例如 Windows 用
#     AutoTest/scripts/compose.no-ssh-agent.yml 移除 SSH agent 掛載。
# Windows Git Bash 需先設定：
#   export MSYS_NO_PATHCONV=1 MSYS2_ENV_CONV_EXCL=SSH_AUTH_SOCK
#   export SSH_AUTH_SOCK=/run/host-services/ssh-auth.sock
#
# 依 AGENTS.md 順序先啟動 Agent，再啟動 PX4 SITL，等待 10 秒後才起飛。
# 檢查步驟由 geofence_behavior_monitor.py 在第一台 Agent 容器內執行。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/../.." && pwd)"
NETWORK_NAME="Taiphoon_Net"
AGENT_IDS="1 2 3"
AGENT_SERVICES=(uav_1_agent uav_2_agent uav_3_agent)
AGENT_STARTED=0
COMPOSE_FILES=(-f docker-compose.yml)

while [[ $# -gt 0 ]]; do
    case "$1" in
        --compose-file) COMPOSE_FILES+=(-f "$2"); shift 2 ;;
        *) echo "錯誤：不支援的參數：$1" >&2; exit 2 ;;
    esac
done
for agent_id in ${AGENT_IDS}; do
    # 沒有障礙物地圖時 MOVE 會被擋下，因此啟動空地圖模擬器。
    export "UAV_${agent_id}_ENABLE_OBSTACLE_CLOUD_SIMULATOR=true"
done

cleanup()
{
    local exit_code=$?
    echo "=== 保存 Agent 日誌並清理 PX4 SITL 與 Agent ==="
    if [[ "${AGENT_STARTED}" -eq 1 ]]; then
        for agent_id in ${AGENT_IDS}; do
            docker logs "uav_${agent_id}_agent" \
                > "${RUN_DIR}/uav_${agent_id}_agent.log" 2>&1 || true
        done
    fi
    bash "${SCRIPT_DIR}/px4-sitl-launcher/stop_all.sh" \
        --net "${NETWORK_NAME}" >/dev/null 2>&1 || true
    if [[ "${AGENT_STARTED}" -eq 1 ]]; then
        docker compose "${COMPOSE_FILES[@]}" stop "${AGENT_SERVICES[@]}" >/dev/null 2>&1 || true
    fi
    exit "${exit_code}"
}

cd "${PROJECT_DIR}"
RUN_DIR="${PROJECT_DIR}/AutoTest/Log/geofence_behavior_$(date +%Y%m%d_%H%M%S)"
mkdir -p "${RUN_DIR}"
trap cleanup EXIT INT TERM

if ! docker image inspect taiphoon-agent:dev >/dev/null 2>&1; then
    echo "錯誤：找不到 taiphoon-agent:dev，請先建置 image：" >&2
    echo "docker build --target taiphoon-dev -t taiphoon-agent:dev ." >&2
    exit 2
fi
if ! docker network inspect "${NETWORK_NAME}" >/dev/null 2>&1; then
    docker network create "${NETWORK_NAME}" >/dev/null
fi

echo "=== 啟動 Agent：${AGENT_SERVICES[*]}（compose：${COMPOSE_FILES[*]}）==="
docker compose "${COMPOSE_FILES[@]}" stop >/dev/null 2>&1 || true
docker compose "${COMPOSE_FILES[@]}" up -d "${AGENT_SERVICES[@]}"
AGENT_STARTED=1

echo "=== 等待 3 台 Agent planner node ready ==="
deadline=$((SECONDS + 300))
until docker exec -i uav_1_agent bash -lc \
    "source /opt/ros/humble/setup.bash && ros2 node list" 2>/dev/null | \
    grep -c "/ego_swarm_planner" | grep -q "^3$"; do
    if (( SECONDS >= deadline )); then
        echo "錯誤：300 秒內 3 台 Agent 未就緒" >&2
        exit 1
    fi
    sleep 2
done

echo "=== 啟動 PX4 SITL ==="
bash "${SCRIPT_DIR}/px4-sitl-launcher/launch_all.sh" --count 3 --rmw cyclonedds \
    > "${RUN_DIR}/launch.log" 2>&1

px4_ready()
{
    local agent_id
    for agent_id in ${AGENT_IDS}; do
        docker logs "drone${agent_id}" 2>&1 | grep -q "Ready for takeoff" || return 1
    done
}

echo "=== 等待 PX4 Ready for takeoff ==="
deadline=$((SECONDS + 150))
until px4_ready; do
    if (( SECONDS >= deadline )); then
        echo "錯誤：150 秒內 PX4 未就緒" >&2
        exit 1
    fi
    sleep 2
done
sleep 10

echo "=== 起飛 ==="
bash "${SCRIPT_DIR}/quick_takeoff.sh" > "${RUN_DIR}/takeoff.log" 2>&1

echo "=== 執行圍籬行為檢查 ==="
set +e
docker exec -i uav_1_agent bash -lc \
    "source /opt/ros/humble/setup.bash && \
     source /home/taiphoon/px4_ros_uxrce_dds_ws/install/setup.bash && \
     source /home/taiphoon/Taiphoon_Agent/install/setup.bash && \
     python3 -u /home/taiphoon/Taiphoon_Agent/AutoTest/scripts/geofence_behavior_monitor.py" \
    | tee "${RUN_DIR}/monitor.jsonl"
monitor_status=${PIPESTATUS[0]}
set -e

if [[ "${monitor_status}" -ne 0 ]]; then
    echo "[FAIL] 圍籬行為驗證未通過；日誌：${RUN_DIR}"
    exit 1
fi
echo "[PASS] 圍籬行為驗證完成；日誌：${RUN_DIR}"
