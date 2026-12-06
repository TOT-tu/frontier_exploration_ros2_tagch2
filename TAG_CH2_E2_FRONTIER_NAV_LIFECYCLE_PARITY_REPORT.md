# TAG_CH2-E2-FRONTIER-NAV-LIFECYCLE-PARITY-CLOSEOUT

状态：`COMPLETE_PENDING_GPT_REVIEW`

本收尾将 Original MRTSP 与 TAG_CH2 的“前沿导航任务语义”统一，而保留
`tag_ch2_refinement` 作为独立来源身份。新增 `is_frontier_navigation_goal_kind()`
作为单一分类入口，供终态、失败记录、进展跟踪、地图刷新和前沿抢占路径复用。
TAG_CH2 的 session/batch/decision/opportunity/fallback 状态仍由原有分支维护。

## 修改

- `include/.../frontier_explorer_core.hpp`：新增共享前沿导航任务分类。
- `src/frontier_explorer_core_dispatch.cpp`：统一可信终态后的 settle、失败记录和
  TAG opportunity 关闭顺序。
- `src/frontier_explorer_core_maps.cpp`、`src/frontier_explorer_core_suppression.cpp`：
  统一地图刷新、抢占和进展跟踪资格。
- `test/test_unified_navigation_dispatch.cpp`：增加非零最小距离的生产目标调整对照，
  无替代栅格回退，以及 Original/TAG 可信 SUCCEEDED 后共享 settle 的回归。

未修改风险、DP、预算、查询接口、Nav2 参数或算法仓库生产源码。

## 差异矩阵

| 生命周期环节 | 结果 |
|---|---|
| Goal 提交/接受/执行 | SHARED dispatch path；来源身份保留 |
| 进展跟踪/超时 | SHARED（仅 suppression 开启时生效） |
| SUCCEEDED/ABORTED/CANCELED 可信终态 | SHARED settle；TAG opportunity 关闭保留 |
| REJECTED/失败记录 | SHARED 前沿失败记录 |
| 地图刷新/抢占 | SHARED |
| Session、Batch、Decision、Fallback | EXPECTED_DIFFERENCE（TAG 合同） |
| Return-to-start、Stop | EXPECTED_DIFFERENCE（非前沿任务） |

Suppression 默认关闭时，本轮没有引入额外取消、抑制或候选替换。

## 测试证据

在 `autonomous-exploration-benchmark:jazzy-harmonic` 的隔离 Debug 工作区
`/tmp/tagch2_ws` 中构建，`compile_commands.json` 检查三个包均为 `NDEBUG_entries=0`。

- Explorer：`ctest --test-dir /tmp/tagch2_ws/build/frontier_exploration_ros2 --output-on-failure`：9/9 PASS。
- Path Refinement：16/16 PASS。
- ROS adapter：适用集合 22/22 PASS；两个 `test_tag_ch2_c4_3_c2_a_first_slot_gate_patch(_1)` 未运行，因其依赖仓库外历史证据目录，按合同排除，未计为 PASS。
- 无仿真门禁：`test_preflight_forwarding.py` 5/5 PASS；`test_three_mode_pilot_contract.py` 运行成功，结果为 G0 `PARTIAL`，其真实 ROS provenance 项为 `NOT_YET_OBSERVED`，与本轮禁止启动仿真的边界一致。

专项回归实际触发了 `build_dispatch_goal_pose()`：候选 `(4.1,4.1)`、机器人
`(4.0,4.0)`、`min_distance=2.0`，Original 与 TAG 的最终 x/y/yaw/frame 一致；无可用替代栅格时保留候选端点。规划查询端点仍是决策端点，导航端点可能经过近距离调整，未宣称二者天然等价，正式实验应同时记录二者。

## 运行边界与准入

本轮 Bookstore/Gazebo/Explorer Start/NavigateToPose/ComputePathToPose/正式 episode 均为 0。
因此真实 ROS readiness 与真实端点行为仍为 `NOT_VERIFIED`；Pilot V2 结论为
`CONDITIONALLY_READY_PENDING_REAL_PREFLIGHT`，不得据此扩大真实运行授权。

证据目录：`e2_frontier_nav_lifecycle_parity_closeout_20261206/`。
