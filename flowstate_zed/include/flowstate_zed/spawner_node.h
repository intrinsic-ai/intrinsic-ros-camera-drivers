// Copyright 2026 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef FLOWSTATE_ZED_SPAWNER_NODE_H_
#define FLOWSTATE_ZED_SPAWNER_NODE_H_

#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "absl/base/thread_annotations.h"
#include "absl/container/flat_hash_map.h"
#include "absl/synchronization/mutex.h"
#include "flowstate_zed/adapter_node.h"
#include "flowstate_zed/camera_discovery.h"
#include "rclcpp/rclcpp.hpp"
#include "snapshot_interfaces/srv/discover.hpp"

namespace flowstate_zed {

// Creates one AdapterNode per ZED X camera and serves /cameras/discover with
// per-model driver_type values. Cameras are enumerated until at least one is
// found and never again after that: GMSL cameras do not hotplug, and GMSL
// discovery can disturb a running capture.
class SpawnerNode final : public rclcpp::Node {
 public:
  SpawnerNode();
  ~SpawnerNode() override;
  SpawnerNode(const SpawnerNode&) = delete;
  SpawnerNode& operator=(const SpawnerNode&) = delete;

 private:
  // Called periodically by `timer_` (never concurrently with itself).
  void UpdateCameras() ABSL_LOCKS_EXCLUDED(nodes_mutex_);
  // While no camera is known, enumerates cameras (blocking for several
  // seconds). Returns true once at least one camera is known.
  bool EnsureCamerasDiscovered() ABSL_LOCKS_EXCLUDED(nodes_mutex_);
  // Removes exited adapters (destroying them outside `nodes_mutex_`) and
  // returns known cameras whose respawn cooldown has passed.
  std::vector<DiscoveredCamera> ReapExitedAndCollectMissing()
      ABSL_LOCKS_EXCLUDED(nodes_mutex_);
  absl::Mutex nodes_mutex_;
  std::vector<DiscoveredCamera> cameras_ ABSL_GUARDED_BY(nodes_mutex_);
  std::map<uint32_t, int> stream_ports_ ABSL_GUARDED_BY(nodes_mutex_);
  // The GMSL reset is allowed during the first enumeration only: resetting on
  // every retry would keep restarting a daemon that is still coming up.
  bool enumeration_attempted_ ABSL_GUARDED_BY(nodes_mutex_) = false;
  std::vector<std::shared_ptr<AdapterNode>> spawned_nodes_
      ABSL_GUARDED_BY(nodes_mutex_);
  // Earliest time an adapter may be spawned again for a camera whose adapter
  // exited, keyed by serial.
  absl::flat_hash_map<std::string, std::chrono::steady_clock::time_point>
      respawn_after_ ABSL_GUARDED_BY(nodes_mutex_);
  rclcpp::Service<snapshot_interfaces::srv::Discover>::SharedPtr
      discover_service_;
  // The timer has its own callback group, so that a second executor thread
  // can serve /cameras/discover while UpdateCameras() enumerates.
  rclcpp::CallbackGroup::SharedPtr update_group_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace flowstate_zed

#endif  // FLOWSTATE_ZED_SPAWNER_NODE_H_
