# Unified navigation dispatch refactor

Task: `TAG_CH2-E2-UNIFIED-NAVIGATION-DISPATCH-REFACTOR-AND-PARITY-GATE`

Explorer now owns final goal construction for both Original and TAG_CH2. TAG_CH2
dispatch resolves the selected pending `FrontierLike`, applies the existing
`build_dispatch_goal_pose()` policy and blocked-target gate, and forwards the
result through the unchanged `send_pose_goal()` lifecycle. The message Pose is a
frozen endpoint echo only; its orientation is not dispatched.

The new `test_unified_navigation_dispatch` exercises both production scheduling
paths and the fail-closed blocked-target case. The existing control/lifecycle
fixture was updated to provide the maps and request-time pose required by the
production gate. No research algorithm, query budget or real ROS behavior was
changed or executed.

Debug Jazzy verification: Explorer 9/9 CTest and the new parity test PASS;
`NDEBUG` is absent from all inspected test compile commands. Two unrelated
historical adapter tests require an external C4 evidence directory and are
excluded from the scoped adapter result; this is recorded in the algorithm
report and evidence manifest.
