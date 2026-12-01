#pragma once

#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <crazyflie_cpp/Crazyflie.h>
#include <motion_capture_tracking_interfaces/msg/named_pose_array.hpp>

namespace crazyflie_server_detail {

struct MocapBatch
{
  std::vector<CrazyflieBroadcaster::externalPosition> positions;
  std::vector<CrazyflieBroadcaster::externalPose> poses;
};

// Use the complete broadcast URI: radio device, channel and data rate all matter.
// Objects configured with connection:none have no owning radio. Preserve their
// previous behavior by forwarding them to every radio (e.g. tracked obstacles).
inline std::map<std::string, MocapBatch> routeMocap(
    const motion_capture_tracking_interfaces::msg::NamedPoseArray& frame,
    const std::map<std::string, uint8_t>& ids,
    const std::map<std::string, std::string>& routes,
    const std::vector<std::string>& broadcasters)
{
  std::map<std::string, MocapBatch> result;
  for (const auto& named : frame.poses) {
    const auto id = ids.find(named.name);
    if (id == ids.end()) {
      continue;
    }
    const auto route = routes.find(named.name);
    const auto append = [&](const std::string& destination) {
      auto& batch = result[destination];
      const auto& position = named.pose.position;
      const auto& orientation = named.pose.orientation;
      if (std::isnan(orientation.w)) {
        batch.positions.push_back({id->second,
            static_cast<float>(position.x), static_cast<float>(position.y),
            static_cast<float>(position.z)});
      } else {
        batch.poses.push_back({id->second,
            static_cast<float>(position.x), static_cast<float>(position.y),
            static_cast<float>(position.z), static_cast<float>(orientation.x),
            static_cast<float>(orientation.y), static_cast<float>(orientation.z),
            static_cast<float>(orientation.w)});
      }
    };
    if (route != routes.end()) {
      append(route->second);
    } else {
      for (const auto& destination : broadcasters) {
        append(destination);
      }
    }
  }
  return result;
}

} // namespace crazyflie_server_detail
