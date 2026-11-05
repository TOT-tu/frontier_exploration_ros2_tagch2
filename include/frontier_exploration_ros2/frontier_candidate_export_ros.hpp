/*
Copyright 2026 Mert Guler

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
*/

#pragma once

#include <string>

#include "frontier_exploration_ros2/frontier_candidate_export.hpp"
#include "frontier_exploration_ros2/msg/tag_ch2_frontier_batch.hpp"

namespace frontier_exploration_ros2
{

msg::TagCh2FrontierBatch to_ros_message(
  const FrontierDecisionBatchObservation & observation,
  const std::string & source_revision);

}  // namespace frontier_exploration_ros2
