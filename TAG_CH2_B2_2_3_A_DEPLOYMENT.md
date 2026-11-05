# TAG_CH2 B2.2.3-A development-overlay deployment

The benchmark image does not mount `/home/robot/frontier_exploration_ros2` and therefore does
not automatically run host changes. Use an isolated container-local colcon overlay; do not
replace `/opt/benchmark_ws/install` and do not rebuild the benchmark image.

## Build an isolated overlay

Start the verified bookstore container without starting the original explorer, then stage the
exact committed source into a separate workspace:

```bash
docker exec <container> mkdir -p /tmp/tag_ch2_dev_ws/src
docker cp /home/robot/frontier_exploration_ros2 \
  <container>:/tmp/tag_ch2_dev_ws/src/frontier_exploration_ros2

docker exec <container> bash -lc '
  source /opt/ros/jazzy/setup.bash
  cd /tmp/tag_ch2_dev_ws
  colcon build --packages-select frontier_exploration_ros2 \
    --cmake-args -DBUILD_TESTING=ON
'
```

The build embeds `git rev-parse HEAD` from the staged source as
`source_revision`. The CMake query marks only the exact staged source path as safe for that one
Git invocation, because `docker cp` can preserve a host UID that differs from the container user;
it does not change global Git configuration. Build from a clean committed tree so the message
revision has an unambiguous meaning. Verify the overlay binary path and checksum directly:

```bash
docker exec <container> bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /tmp/tag_ch2_dev_ws/install/setup.bash
  ros2 pkg prefix frontier_exploration_ros2
  command -v ros2
  readlink -f /tmp/tag_ch2_dev_ws/install/frontier_exploration_ros2/lib/frontier_exploration_ros2/frontier_explorer
  sha256sum /tmp/tag_ch2_dev_ws/install/frontier_exploration_ros2/lib/frontier_exploration_ros2/frontier_explorer
  ros2 interface show frontier_exploration_ros2/msg/TagCh2FrontierBatch
'
```

## Start only the development explorer

First confirm `/frontier_explorer` is absent. Source the benchmark underlay first and the
development overlay last. Start cold-idle so the publisher and message can be inspected before
any navigation begins:

```bash
docker exec -it <container> bash -lc '
  source /opt/ros/jazzy/setup.bash
  source /opt/benchmark_ws/install/setup.bash
  source /tmp/tag_ch2_dev_ws/install/setup.bash
  ros2 run frontier_exploration_ros2 frontier_explorer --ros-args \
    --params-file /opt/benchmark_ws/install/frontier_exploration_ros2/share/frontier_exploration_ros2/config/params.yaml \
    -p use_sim_time:=true \
    -p autostart:=false \
    -p tag_ch2_candidate_export_enabled:=true
'
```

The resolved topic is `/explore/tag_ch2/frontier_batch`. Its QoS is reliable, volatile,
keep-last depth 10 by default. No data is retained across process sessions.

Run the passive recorder in another shell after sourcing the same overlay:

```bash
ros2 run frontier_exploration_ros2 tag_ch2_candidate_export_recorder.py --ros-args \
  -p topic:=/explore/tag_ch2/frontier_batch \
  -p batch_limit:=2 \
  -p timeout_s:=30.0 \
  -p output_directory:=/tmp/tag_ch2_b2_2_3_a_evidence
```

Only after verifying that no second explorer exists, start through the existing control service:

```bash
ros2 run frontier_exploration_ros2 frontier_exploration_ctl start
```

Stop through the same existing control path immediately after the bounded evidence target is met:

```bash
ros2 run frontier_exploration_ros2 frontier_exploration_ctl stop
```

The recorder and export publisher are one-way observers. They never publish navigation goals or
modify the candidate set. The exported internal generation counters remain explorer-local and
must not be treated as B2.1 content versions.
