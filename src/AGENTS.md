# AGENTS.md — src（原始碼總覽）

## 目的

`src/` 是 Taiphoon_Agent 的核心原始碼目錄，依模組資料夾組織。每個子資料夾都有自己的 AGENTS.md，本檔只說明整體結構與跨模組慣例。

## 模組地圖

| 資料夾 | 職責 |
|--------|------|
| `core/` | 介面契約層（純虛擬基底類別） |
| `controllers/` | 實作 core 介面，轉譯 PX4 飛行控制 |
| `nodes/` | ROS2 節點組裝層（topic、參數、控制迴圈） |
| `ego_swarm/` | 現行機群局部規劃核心：WGS84 交換與 planner-local NED、B-spline、peer future trajectory、編隊、planner backend、trajectory-level safety。Optimized EGO 是目前唯一 runtime backend |
| `perception/` | 障礙物幾何採樣與 PointCloud2 Adapter（純邏輯） |
| `safety/` | 安全監控與狀態轉譯（純邏輯） |
| `formation/` | 編隊與同儕解析純邏輯元件；不提供 runtime Node |
| `utils/` | 命令解析與數值驗證工具 |

現行 ROS2 runtime executable 由 CMake／Launch 啟動：

- `basic_controller`：PX4 控制與唯一 `TrajectorySetpoint` 輸出端。
- `agent_supervisor`：Agent shutdown service。
- `ego_swarm_planner`：EGO-Swarm 編隊、局部候選軌跡與同儕避碰。
- `obstacle_cloud_simulator`：選配 YAML PointCloud2 障礙物模擬。

舊 `MissionPlanner`／`TrajectoryController` 節點與 `src/trajectory/` 已移除，不得重新加回。

## 跨模組慣例

- include 一律以 `src/` 為根：`#include "core/IBasicFlightController.hpp"`、`#include "utils/CommandTypes.hpp"`。
- 命名空間對應：節點類別統一放在 `taiphoon::nodes`，純邏輯類別使用模組命名空間（`taiphoon::formation`、`taiphoon::safety`、`taiphoon::utils`）。
- 依賴方向：`core` ← `controllers` ← `nodes`；`utils` 與純邏輯類別不依賴 ROS2；節點類別不包含演算法。
- `src/main.cpp` 是 `BasicControllerNode` 進入點；`src/main_ego_swarm_planner.cpp` 與
  `src/main_obstacle_cloud_simulator.cpp` 是現行 EGO／PointCloud Node 進入點。
- 現行 trajectory planning 與 formation runtime 皆以 `src/ego_swarm/` 為主要 domain；`src/formation/` 只提供純邏輯元件。
- obstacle map / sensor-independent obstacle representation 放 `src/perception/`。
- 單元測試統一放在專案根目錄 `test/` 並使用 gtest（`ament_add_gtest`）；`src/` 內禁止放置測試原始碼。
- 修改任何模組前，先閱讀該模組的 AGENTS.md 與 `CODE_CONSTRAINT.md`。
