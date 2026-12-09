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

#include "flowstate_orbbec/spawner_node.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <exception>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include "absl/synchronization/mutex.h"
#include "flowstate_orbbec/adapter_node.h"
#include "orbbec_camera/ob_camera_node_driver.h"
#include "rclcpp/rclcpp.hpp"

namespace flowstate_orbbec {

ABSL_CONST_INIT absl::Mutex SpawnerNode::s_discovery_mutex(absl::kConstInit);
std::atomic<int> SpawnerNode::s_active_resets{0};

SpawnerNode::SpawnerNode()
    : flowstate_common::BaseSpawnerNode("orbbec_spawner", "orbbec",
                                        std::chrono::seconds(10)),
      context_(std::make_shared<ob::Context>()) {}

std::vector<std::string> SpawnerNode::GetSerials() {
  if (s_active_resets.load() > 0) {
    return last_known_serials_;
  }
  absl::MutexLock lock(&s_discovery_mutex);
  if (s_active_resets.load() > 0) {
    return last_known_serials_;
  }
  auto list = context_->queryDeviceList();
  std::vector<std::string> serials;

  for (size_t i = 0; i < list->deviceCount(); i++) {
    if (std::string(list->getConnectionType(i)) == "Ethernet") {
      serials.push_back(list->serialNumber(i));
    }
  }
  last_known_serials_ = serials;
  return serials;
}

std::vector<std::shared_ptr<flowstate_common::BaseAdapterNode>> 
SpawnerNode::SpawnNodes(const std::vector<std::string>& serials) {
  RCLCPP_INFO(get_logger(), "flowstate_orbbec::SpawnerNode::SpawnNodes()");
  std::vector<std::shared_ptr<flowstate_common::BaseAdapterNode>> new_nodes;
  if (s_active_resets.load() > 0) {
    return new_nodes;
  }
  std::shared_ptr<ob::DeviceList> list;
  {
    absl::MutexLock lock(&s_discovery_mutex);
    if (s_active_resets.load() > 0) {
      return new_nodes;
    }
    list = context_->queryDeviceList();
  }
  
  std::unordered_set<std::string> serials_to_spawn(serials.begin(), serials.end());
  
  for (size_t i = 0; i < list->deviceCount(); i++) {
    if (s_active_resets.load() > 0) {
      RCLCPP_INFO(
          get_logger(),
          "Deferring remaining Orbbec spawns while a camera reset is active");
      break;
    }
    std::string current_serial = list->serialNumber(i);
    
    if (serials_to_spawn.count(current_serial)) {
      std::string ip_address = list->getIpAddress(i);
      RCLCPP_INFO(get_logger(), "Spawning Orbbec node: %s at %s", 
                  current_serial.c_str(), ip_address.c_str());

      try {
        new_nodes.push_back(std::make_shared<AdapterNode>(
            current_serial, std::vector<std::string>{ip_address}));
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(),
                     "Failed to create AdapterNode for Orbbec %s: %s",
                     current_serial.c_str(), e.what());
      }
    }
  }
  return new_nodes;
}
}  // namespace flowstate_orbbec
