# TAG_CH2-STOP-Fix：停止行为核查与必要修复报告

## 1. 结论

历史 bookstore 记录中的 Stop 是 `frontier_exploration_ctl stop -t 5`，属于延时预约，不是立即 Stop。预约返回 `accepted=true, scheduled=true, state=stop scheduled`。预约后的两次目标派发均早于五秒期限，因此原先把这段现象定性为“立即 Stop 后仍派发”的 P1 判断不成立。

在独立核查立即 Stop 时，新增回归测试发现另一个真实边缘缺陷：若活动目标的异步取消被拒绝，随后到达的 preemption/reselection 工作可以绕过已经关闭的主调度入口并再次派发目标。该缺陷不解释历史五秒窗口，但违反立即 Stop 的接口契约。本阶段已对它进行局部修复。

## 2. 基准与保护范围

- 仓库：`/home/robot/frontier_exploration_ros2`
- 分支：`tag-ch2-dev`
- 开始核查时 HEAD：`d63911d825c30f7c6a74c9b28b2d86f297e6af20`
- Docker 镜像：`autonomous-exploration-benchmark:jazzy-harmonic`
- 镜像 ID：`sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59`
- ROS 发行版：Jazzy（镜像内构建与测试）
- 算法仓库保持只读；未修改前沿检测、suppression、MRTSP、候选导出、目标选择或论文算法。

## 3. 历史 Stop 请求核查

### 3.1 实际请求与服务返回

当次运行执行记录中的命令为：

```bash
ros2 run frontier_exploration_ros2 frontier_exploration_ctl stop -t 5
```

`TAG_CH2_B2_2_3_A_EVIDENCE/tag_ch2_final_shutdown.log` 记录：

```text
2026-11-05T14:26:59,711411178+00:00
Scheduled exploration stop [state=stop scheduled, accepted=true, scheduled=true]
```

五秒后再次发送延时 Stop 时，服务返回核心已处于 idle：

```text
Cannot schedule a stop while exploration is idle [state=idle, accepted=false, scheduled=false]
```

这与源码语义一致：CLI 的无 `-t` 默认值为 `delay_seconds=0`；只有正延时请求会返回 `scheduled=true` 和 `STATE_STOP_SCHEDULED`。

### 3.2 时间线

| 事件 | UTC 时间 | 判定 |
|---|---:|---|
| `stop -t 5` 请求 | 14:26:59.711 | 仅预约，尚未执行 Stop |
| 后续目标派发 | 14:27:00.223 | 距请求约 0.512 s，预约窗口内 |
| 最后目标派发 | 14:27:03.065 | 距请求约 3.354 s，预约窗口内 |
| 预计 Stop 生效点 | 约 14:27:04.711 | 请求后 5 s |
| 第二次请求 | 生效点之后 | 返回 idle |

`tag_ch2_dev_explorer.log` 共 24 行，最后一条发送记录为 14:27:03.065；没有证据显示 14:27:04.711 之后产生新目标。后续三秒 `/cmd_vel` 探测也未收到消息。

历史证据 SHA-256：

- `tag_ch2_final_shutdown.log`：`c262d75a31d84f9ab3540433ebc22d88149dbf0bed9a6f473172bf42c1491b7a`
- `tag_ch2_dev_explorer.log`：`eac2f13c32907b637ae9eb8ee96039123631b9993e018af1ffeb0ce86c5a53d0`

证据等级：历史运行输出为 `REAL_ROS_VERIFIED`；本阶段没有重新启动仿真。

## 4. 立即 Stop 缺陷及根因

正常主调度入口 `try_send_next_goal()` 和 goal-result 终止路径已经检查 `exploration_enabled`。但是以下 preemption/reselection 入口原先没有停止门控：

- `consider_preempt_active_goal()`；
- `request_frontier_reselection()`；
- `dispatch_pending_frontier_goal()`；
- 最终公共发送入口 `send_pose_goal()`。

基线回归构造活动目标，执行立即 Stop，再模拟异步取消拒绝及已排队的重选工作。未修复代码产生 `dispatch_calls=1`，而契约要求为 0。基线定向测试结果为 20 个 GTest 中 19 通过、1 失败；失败用例是 `ImmediateStopBlocksQueuedGoalCallbacksAndReselection`。

该问题只影响立即 Stop 后的边缘异步路径，不影响对历史 `stop -t 5` 的定性。

## 5. 最小修复

仅修改 `src/frontier_explorer_core_dispatch.cpp`，在上述四个入口增加相同的 `exploration_enabled` 拒绝条件：

1. 停止状态不再执行 preemption 计算；
2. 晚到重选工作不再重建 replacement intent；
3. pending replacement 不再派发；
4. `send_pose_goal()` 作为所有目标类型的最终生命周期防线。

没有重构状态机；运行态下的原有选择、preemption、suppression、MRTSP 与目标派发行为保持不变。

## 6. 新增测试与结果

测试文件：`test/test_control_service_and_idle.cpp`。

| 场景 | 覆盖内容 | 结果 |
|---|---|---|
| A 延时 Stop | 返回 scheduled；期限前订阅仍活动；期限后进入 idle | 通过 |
| B 立即 Stop | 立即关闭调度，停止后重选不得派发 | 修复前失败，修复后通过 |
| C 异步回调 | 晚到 goal-response 被取消；terminal result 不重派发；取消拒绝后的重选不重派发 | 通过 |
| D 再次 Start | Stop 完成后 Start 恢复订阅与运行态 | 通过 |

修复后定向测试：

```text
Summary: 21 tests, 0 errors, 0 failures, 0 skipped
```

受影响回归：

```text
test_preemption_flow              Passed
test_frontier_suppression         Passed
test_control_service_and_idle     Passed
test_candidate_export             Passed
100% tests passed, 0 tests failed out of 4
```

测试在 Jazzy 镜像中从当前源码重新构建后执行。原始本地日志：

- 基线失败：`/tmp/tag_ch2_stop_fix_baseline.NdkPzm/baseline_targeted_test.log`
- 修复后定向测试：`/tmp/tag_ch2_stop_fix_fixed.LlW7jr/fixed_targeted_test.log`
- 受影响回归：`/tmp/tag_ch2_stop_fix_fixed.LlW7jr/affected_regression.log`

证据等级均为 `SYNTHETIC_TEST`。本次改动不涉及所有权或裸内存操作，且任务未要求完整 Sanitizer，因此未运行 Sanitizer。历史真实日志已足以核查原观察，无需再次启动 bookstore。

## 7. 安全性与后续条件

- 历史五秒窗口是预期延时行为，不应继续作为立即 Stop 缺陷证据。
- 独立发现的立即 Stop 异步重选漏洞已修复，并有失败前/通过后的回归证据。
- Start、延时 Stop、立即 Stop、晚到回调和再次 Start 均已覆盖。
- 后续自主探索测试可以继续，但必须先将本提交重新构建进开发 overlay，并确认只运行一个探索器实例。
- 本结论不等同于论文方法有效性验证，也不授权开始 B3。
