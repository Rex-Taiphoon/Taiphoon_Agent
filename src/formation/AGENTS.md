# AGENTS.md — src/formation（編隊與同儕解析純邏輯）

## 目的

`src/formation/` 只保留編隊數學與同儕解析的純邏輯元件。現行編隊 runtime 由
`ego_swarm_planner` 負責；舊 `MissionPlanner` 節點已移除。

## 內容

| 檔案 | 角色 |
|------|------|
| `FormationCalculator.hpp` | 純邏輯（`taiphoon::formation`）：質心計算與編隊目標位置（CIRCLE / HORI_LINEAR / VERT_LINEAR） |
| `PeerMatcher.hpp` | 純邏輯（`taiphoon::formation`）：從 node / topic 名稱解析 Agent 索引與過濾同儕；由現行 EGO planner 共用 |

## 核心原則

- 現行節點與演算法分離：`ego_swarm_planner` 位於 `src/nodes/`，EGO 核心位於
  `src/ego_swarm/`；本資料夾不得加入 ROS2 節點或控制責任。
- 現行編隊槽位由 `ego_swarm::FormationSlotPlanner` 負責；修改 EGO 編隊行為時應同步
  更新 `docs/taiphoon-agent-interface.md` 與對應測試。
- 新增編隊類型時需同步：`FormationType` 列舉、`FormationCalculator` 計算、`utils/CommandTypes.hpp` 的 `FORMATION_*` 命令解析、`docs/taiphoon-agent-interface.md` 命令協定。

## 變更與驗證

- 純邏輯變更以 `test/formation_calculator_test.cpp`（需 `-DTAIPHOON_BUILD_LEGACY_TESTS=ON`）、
  `test/peer_matcher_test.cpp` 與 EGO-Swarm 對應測試驗證。
