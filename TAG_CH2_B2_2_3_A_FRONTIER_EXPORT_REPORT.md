# TAG_CH2-B2.2.3-A 主探索器正式候选只读导出与开发版部署验证报告

## 1. 结论

本阶段状态为 **IMPLEMENTED_AND_REAL_ROS_VERIFIED_WITH_RECORDED_CONTROL_STOP_ISSUE**。

主探索器已经在实际前沿搜索及 suppression 策略过滤之后、MRTSP 排序或目标选择之前，
通过单向只读回调导出完整候选批次。接口默认关闭，不接收外部控制输入，不调用 Nav2，
观察回调失败不会中断原决策流程。正常、escape、preemption 重选和 suppression-cleared
重选四个真实入口均已覆盖；空集合具有明确 outcome。

真实 bookstore 运行使用提交
`9e0f97e59d7f6430b7b4f6de70ec4df13d8a746f`，取得 2 个 schema 2 的正式
`NORMAL_SELECTION/CANDIDATES_AVAILABLE` 批次，共 27 条候选。证据等级为
`REAL_ROS_VERIFIED`。该结果仍不证明候选与 B2.1 双地图内容版本严格同源。

受控停止时发现既有控制路径存在约数秒的停止收敛窗口：第一次 stop 返回
`stop scheduled`，5 秒后的第二次调用显示核心已 idle 且未收到 `/cmd_vel`，但探索器日志中
仍可见这段窗口内的后续目标派发。该问题不来自只读回调的反馈路径，本阶段未越界修改控制
状态机；在下一次长时间在线实验前应单独复现并修复。

## 2. 基准与保护状态

| 项目 | 基准/状态 |
|---|---|
| 探索器仓库 | `/home/robot/frontier_exploration_ros2` |
| 分支 | `tag-ch2-dev` |
| 开始 SHA | `f03ff48bf96da70e3032872f759e01c7d506e3f1` |
| 真实运行源码 SHA | `9e0f97e59d7f6430b7b4f6de70ec4df13d8a746f` |
| 算法仓库 | `/home/robot/tag_ch2_ws`，只读 |
| 算法仓库 SHA | `f17802d382c487472480366b2a45664cb393ab06` |
| benchmark SHA | `9dbf7bd869a9da5571c1b004a652e4b7988f348b` |
| benchmark 镜像 | `sha256:8a4fb7bc31bc7ea81893e34e5d979acd02bf8f220ed95f17c56500242c2a1e59` |

算法仓库未修改。原 benchmark 的 `docker/Dockerfile` 修改和 `Dockerfile.bak` 未跟踪文件在
本阶段开始前已经存在，本阶段未触碰。未修改 benchmark、镜像、Nav2、SLAM Toolbox、
B2.1、B2.2.1 或原目标选择数学行为。

## 3. 主探索器实际候选处理流程

静态核查确认四个会把候选送入选择过程的入口：

1. `try_send_next_goal()` 正常搜索：取得 normal `FrontierSnapshot`，调用
   `filter_frontiers_for_suppression()`，随后才选择/排序；
2. 同一函数的 escape 分支：重新以最小距离 0 取得真实 escape snapshot，再执行 suppression；
3. `consider_preempt_active_goal()`：重新取得当前快照并执行 suppression 后进行替换目标判断；
4. `consider_cancel_suppressed_return_to_start()`：重新取得当前候选并执行 suppression 后判断
   是否取消返回起点。

导出调用分别紧跟上述 suppression 调用，位于后续选择、排序或分支消费之前。导出不会再次
调用前沿检测，也不会用 normal snapshot 替代 escape/reselection snapshot。目标已确定后的
异步派发过程不会重复伪造一个候选批次。

## 4. 内部只读观察结构与回调

新增 `FrontierDecisionBatchObservation`、`FrontierDecisionCandidateObservation`、
`FrontierExportParameterSnapshot` 和 `FrontierRobotPoseMetadata`。核心回调为：

```cpp
std::function<void(const FrontierDecisionBatchObservation &)>
  publish_candidate_batch;
```

回调无返回值。只有 `tag_ch2_candidate_export_enabled=true` 且回调已配置时才深复制观测数据；
默认值为 false。整个观测构造、参数摘要和回调调用均在异常保护内，`std::exception` 和未知
异常都只记录错误，不允许越过决策边界。

批次标识为 `(session_id, batch_id)`；候选标识为
`(session_id, batch_id, source_index)`。`source_index` 是 suppression 后正式批次内连续的
`0..N-1`，不宣称跨批次稳定。额外字段 `pre_suppression_source_index` 保存其在原
`FrontierSnapshot` 中的位置，以便审计过滤映射。

## 5. 事件与空批次状态

事件枚举：

- `NORMAL_SELECTION`；
- `ESCAPE_SELECTION`；
- `PREEMPTION_RESELECTION`；
- `SUPPRESSION_CLEARED_RESELECTION`。

outcome 枚举：

- `CANDIDATES_AVAILABLE`；
- `NO_CANDIDATES`：搜索快照本身为空；
- `ALL_SUPPRESSED`：过滤前非空、过滤后为空。

因此空批次是正式消息，不会被“没有发布”含混替代。

## 6. ROS2 消息接口

新增：

- `msg/TagCh2FrontierCandidate.msg`；
- `msg/TagCh2FrontierExportParameters.msg`；
- `msg/TagCh2FrontierBatch.msg`。

批次消息 schema 当前为 2；参数快照 schema 为 1。相对话题为
`explore/tag_ch2/frontier_batch`，实际解析为 `/explore/tag_ch2/frontier_batch`。发布端使用
Reliable、Volatile、KeepLast、默认深度 10；不会把旧会话批次保留给后启动订阅者。

一条批次消息包含完整候选数组、事件/outcome、suppression 状态及前后数量、四个本地
generation、机器人栅格和搜索最小距离、冻结机器人位姿、参数快照/指纹、session、batch、
源码 revision 和来源类型。接收方无需按时间拼接多个普通话题。

## 7. 候选字段与 optional 表示

每个候选包含：连续 `source_index`、`pre_suppression_source_index`、centroid、center point/cell、
start world point/cell、goal、size、visible reveal bounds 和 robot-center distance。

ROS2 消息使用 `has_goal_point`、`has_visible_reveal_bounds`、
`has_robot_center_distance_m` 明确表示 optional 是否存在；缺失字段的默认数值没有业务含义。
没有创建永久候选 ID。

## 8. suppression 验证逻辑

`filter_frontiers_for_suppression()` 记录同一次调用的时间、runtime-active 状态和保留的原始
位置。suppression 关闭或尚未进入 runtime-active 时，该函数仍是主决策路径实际调用的策略
入口，批次记录 `suppression_filter_executed=true`、`suppression_enabled=false` 或
`suppression_runtime_active=false`，而不是错误标记为调试观察器结果。

suppression 启用时，保留索引与过滤后的候选在同一 O(N) 扫描中生成。单元测试覆盖未启用、
启用、部分过滤及全部过滤；部分过滤时批次 `source_index` 仍连续，
`pre_suppression_source_index` 正确保留间断映射。

本次真实运行的 benchmark 参数中 suppression 关闭，因此在线证据显示过滤入口已执行，
但 `suppression_enabled=false`、`suppression_runtime_active=false`。启用态的结论属于
`SYNTHETIC_TEST`，未冒充真实运行。

## 9. generation 来源与边界

导出的 `map_generation`、`decision_map_generation`、`costmap_generation` 和
`local_costmap_generation` 直接复制自实际被消费的 `FrontierSnapshot`。缓存命中时快照保留
其构建来源版本，不以导出时的当前计数替换。

这些值仅是探索器本地 generation，不等于 B2.1 occupancy/raw-costmap content version，
也不等于 Nav2 内部 costmap 版本。本阶段没有建立跨模块等价关系。

## 10. 参数快照与确定性指纹

`TagCh2FrontierExportParameters` 保存影响前沿检测、decision-map、候选距离阈值、escape、
MRTSP、suppression、preemption 及 frame 的有效参数。浮点按 `max_digits10` 和 classic locale
规范化，字符串带长度，全部结构化字段按固定顺序输入 FNV-1a 64 位摘要。

指纹不是随意常量，也不替代结构化参数；真实两个批次的指纹均为
`2957709570153887629`，与相同运行参数一致。

## 11. 冻结机器人位姿

节点的原位姿入口仍通过 TF2 获取 `global_frame <- robot_base_frame` 的最新可用 transform。
导出在候选过滤时复制这次决策使用的完整 pose，同时记录 transform header frame、实际 TF
时间戳和来源字符串；若宿主回调没有元数据，则明确标记时间不可得并使用导出时间作为 fallback。
不重新查询第二个位姿来构造候选批次。

## 12. 新增及修改文件

核心接口与实现：

- `include/frontier_exploration_ros2/frontier_candidate_export.hpp`；
- `include/frontier_exploration_ros2/frontier_candidate_export_ros.hpp`；
- `src/frontier_candidate_export.cpp`；
- `src/frontier_candidate_export_ros.cpp`；
- `src/frontier_explorer_core_candidate_export.cpp`；
- `frontier_explorer_core.hpp`、`frontier_explorer_node.hpp`、`frontier_suppression.hpp`；
- `frontier_explorer_core_dispatch.cpp`、`frontier_explorer_core_suppression.cpp`、
  `frontier_explorer_node.cpp`、`frontier_suppression.cpp`。

消息、构建、测试和运维：

- 三个 `msg/TagCh2*.msg`；
- `scripts/tag_ch2_candidate_export_recorder.py`；
- `test/test_candidate_export.cpp`；
- `CMakeLists.txt`、`package.xml`、`config/params.yaml`；
- `TAG_CH2_B2_2_3_A_DEPLOYMENT.md`；
- 本报告及 `TAG_CH2_B2_2_3_A_EVIDENCE/` 小型证据。

## 13. 行为等价与异常测试

新增测试比较相同地图、位姿、候选和参数下导出关闭/开启的目标派发请求、目标状态及
suppression 状态；除观测输出外结果一致。还覆盖：

- normal、escape、preemption 和 suppression-cleared 的真实插入入口；
- normal 空集合、escape 实际快照、全部抑制、部分抑制；
- goal optional、visible bounds optional、distance optional；
- generation、TF 元数据、批次递增和参数指纹；
- 重复几何候选仍具有不同连续 source index；
- 未配置回调、关闭功能、回调抛异常；
- 负模拟时间安全转换；
- ROS2 完整序列化/反序列化；
- 2048 个候选的大批次序列化。

观察回调没有任何修改候选、suppression、MRTSP 或 action transport 的接口。

## 14. 构建、CTest 与 Sanitizer

环境：Ubuntu 24.04 容器、ROS2 Jazzy、GCC 13.3.0、CMake 3.28.3。

最终提交源码执行：

```bash
colcon build --packages-select frontier_exploration_ros2 \
  --cmake-clean-cache --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/frontier_exploration_ros2 --output-on-failure
```

结果：8/8 通过，总时间 1.74 s。包含原有 7 项测试和新增 `test_candidate_export`。

Sanitizer 使用 Debug、`-fsanitize=address,undefined -fno-omit-frame-pointer`，并设置
`ASAN_OPTIONS=detect_leaks=0:halt_on_error=1`、
`UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`。关闭 leak detection 是因为 ROS2 进程级
运行时会保留全局资源；ASan/UBSan 的地址和未定义行为检查保持启用。结果 8/8 通过，总时间
3.58 s，无 Sanitizer 诊断。

原始输出见 `TAG_CH2_B2_2_3_A_CTEST.log` 和
`TAG_CH2_B2_2_3_A_SANITIZER_CTEST.log`。

## 15. Docker 独立开发版部署

未修改原镜像和 `/opt/benchmark_ws/install`。源码复制到容器内
`/tmp/tag_ch2_dev_ws/src/frontier_exploration_ros2`，仅构建该包，形成独立 overlay；运行时
先加载 Jazzy 和 benchmark underlay，再加载 `/tmp/tag_ch2_dev_ws/install/setup.bash`。

CMake 将精确源码目录仅对该次 `git rev-parse` 调用标记为 safe，解决 `docker cp` 保留不同
UID 导致源码 revision 退化为 `UNKNOWN` 的问题，不修改全局 Git 配置。

## 16. 实际进程版本核查

最终真实运行核查：

- 源码 HEAD：`9e0f97e59d7f6430b7b4f6de70ec4df13d8a746f`；
- package prefix：`/tmp/tag_ch2_dev_ws/install/frontier_exploration_ros2`；
- `/proc/<pid>/exe`：开发 overlay 中的 `frontier_explorer`；
- 可执行文件 SHA-256：
  `a5b5d6b3ee078ada5b1dce4fff020da3bdbf38cf2775ceb1cb2ee5c04a7e4d8c`；
- node library 嵌入 revision：完整 `9e0f97e...a746f`；
- `/frontier_explorer` 数量：1；没有并行原版探索器；
- `autostart=false`，导出参数为 true；
- 消息类型可由 Jazzy 解析，publisher 为 Reliable/Volatile。

这组证据结合源码 HEAD、构建日志、进程实际路径、二进制哈希、节点启动日志和消息中的
source revision，不仅依赖 `ros2 pkg prefix`。

## 17. 真实 bookstore 候选批次

最终 session：`frontier-explorer-1793888777801932401-1`。

| batch | event/outcome | before/after | candidate rows | map/decision/global/local gen |
|---:|---|---:|---:|---|
| 1 | NORMAL / CANDIDATES_AVAILABLE | 15 / 15 | 15 | 7 / 1 / 2 / 6 |
| 2 | NORMAL / CANDIDATES_AVAILABLE | 12 / 12 | 12 | 17 / 2 / 3 / 7 |

两批均为 schema 2、同一 session、完整 revision、主探索器 post-suppression 来源；共 27 条
候选。离线证据校验确认：批次数量/行数一致、`source_index=0..N-1`、抑制前索引唯一且在界内、
goal/centroid/center/start/size 字段完整、参数指纹一致。没有候选数据丢失迹象。

CSV 和 JSON 分别为：

- `TAG_CH2_B2_2_3_A_EVIDENCE/TAG_CH2_B2_2_3_A_REAL_BATCHES.csv`；
- `TAG_CH2_B2_2_3_A_EVIDENCE/TAG_CH2_B2_2_3_A_REAL_SUMMARY.json`。

## 18. 运行停止与已发现问题

使用原 `frontier_exploration_ctl start/stop`，记录器只订阅候选话题。最终 stop 首次返回
`stop scheduled`；5 秒后第二次 stop 返回核心已 idle，随后 3 秒 `/cmd_vel` 探测无消息。
之后终止唯一开发探索器节点并用 benchmark 启动脚本的 Ctrl-C 正常结束容器；未保留运行容器。

但是开发探索器日志在 stop 的收敛窗口内仍记录了新的目标派发。优先级评估：

- **高（在线实验前）**：单独复现 control stop 与 goal-result/preemption 回调之间的竞态，
  使进入 stopping/idle 后不再产生新派发；
- **不阻塞只读接口审查**：回调不返回控制数据，开启/关闭行为等价测试通过；
- **不在本阶段修复**：用户明确禁止扩展为控制状态机或决策逻辑重写。

## 19. 当前不能证明的一致性与 B2.2.3-B 所需工作

当前接口不能证明：

- 本地 generation 与 B2.1 occupancy/raw-costmap content version 等价；
- 候选、双地图和机器人位姿来自严格原子联合快照；
- 同 epoch 乱序 header timestamp 不会覆盖较新地图；
- B2.2.1 在批次版本缺失时已检查候选间所有已知版本冲突；
- `is_current_epoch()` 表示内容仍最新；
- 候选 goal 等于 `build_dispatch_goal_pose()` 调整后的最终 Nav2 端点。

B2.2.3-B 至少需要：消息到 B2.2.1 `CandidateInput` 的严格适配、schema/来源 revision 校验、
frame 与时间边界、B2.1 双地图内容版本绑定、联合 snapshot ID、乱序拒绝、候选间版本冲突检查、
内容 freshness 判断，以及最终派发端点重绑定/失效策略。本阶段没有修改这些既有语义。

## 20. Git 提交与进入下一阶段条件

本阶段实现提交：

1. `681e8071d72dd5907fc77b28f3dea10236507f94`：只读接口、消息、测试和部署说明；
2. `7cba249a0a54797cc0975c2c54a55d229d642e76`：Docker staging 下可靠嵌入源码 revision；
3. `6ca87c4f606df3705f5fa5cdfbb9d8b004cc90e6`：连续批次 source index 和抑制前映射；
4. `9e0f97e59d7f6430b7b4f6de70ec4df13d8a746f`：证据记录批次 schema。

结论：主探索器正式候选只读接口、测试、独立部署和真实 ROS 验证均已完成，**具备进入
B2.2.3-B 的接口基础**。进入下一阶段时必须保持本报告列出的跨模块一致性边界；在开展更长
时间的在线自主实验前，应优先修复停止收敛窗口内仍可派发目标的问题。
