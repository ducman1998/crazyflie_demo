#include <iostream>
#include <limits>
#include <stdexcept>

#include "../src/mocap_routing.hpp"

namespace {

void require(bool condition, const char* message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

using motion_capture_tracking_interfaces::msg::NamedPose;
using motion_capture_tracking_interfaces::msg::NamedPoseArray;

NamedPose pose(const std::string& name, bool position_only = true)
{
  NamedPose result;
  result.name = name;
  result.pose.position.x = 1.25;
  result.pose.position.y = -0.5;
  result.pose.position.z = 0.7;
  result.pose.orientation.z = 0.6;
  result.pose.orientation.w = position_only ? std::numeric_limits<double>::quiet_NaN() : 0.8;
  return result;
}

void nineteenDroneRouting()
{
  NamedPoseArray frame;
  std::map<std::string, uint8_t> ids;
  std::map<std::string, std::string> routes;
  const std::vector<std::string> radios = {
    "radiobroadcast://0/10/2M", "radiobroadcast://1/15/2M",
    "radiobroadcast://2/20/2M", "radiobroadcast://3/25/2M"};
  for (int index = 0; index < 19; ++index) {
    const auto name = "cf" + std::to_string(index + 1);
    ids.emplace(name, static_cast<uint8_t>(index + 1));
    routes.emplace(name, radios[index / 5]);
    frame.poses.push_back(pose(name));
  }
  frame.poses.push_back(pose("disabled"));
  frame.poses.push_back(pose("unknown"));
  const auto batches = crazyflie_server_detail::routeMocap(frame, ids, routes, radios);
  require(batches.size() == 4, "Unexpected radio destination");
  size_t total_positions = 0;
  size_t total_packets = 0;
  for (size_t radio = 0; radio < radios.size(); ++radio) {
    const auto& batch = batches.at(radios[radio]);
    require(batch.positions.size() == (radio == 3 ? 4u : 5u), "Wrong per-radio grouping");
    require(batch.poses.empty(), "Position-only update became a full pose");
    for (const auto& position : batch.positions) {
      require((position.id - 1) / 5 == radio, "Drone sent to another radio");
      require(position.x == 1.25f && position.y == -0.5f && position.z == 0.7f,
          "Position changed while routing");
    }
    total_positions += batch.positions.size();
    total_packets += (batch.positions.size() + 3) / 4;
  }
  require(total_positions == 19 && total_packets == 7, "Expected seven packed packets per frame");
}

void fullPosesAndExternalObjects()
{
  NamedPoseArray frame;
  frame.poses = {pose("cf1"), pose("cf2", false), pose("obstacle")};
  // Same channel on different dongles must still be isolated.
  const std::vector<std::string> radios = {
    "radiobroadcast://0/10/2M", "radiobroadcast://1/10/2M"};
  const std::map<std::string, uint8_t> ids = {{"cf1", 1}, {"cf2", 2}, {"obstacle", 42}};
  const std::map<std::string, std::string> routes = {{"cf1", radios[0]}, {"cf2", radios[1]}};
  const auto batches = crazyflie_server_detail::routeMocap(frame, ids, routes, radios);
  require(batches.at(radios[0]).positions.size() == 2 && batches.at(radios[0]).poses.empty(),
      "Full pose leaked to a different dongle");
  require(batches.at(radios[1]).positions.size() == 1 && batches.at(radios[1]).poses.size() == 1,
      "Full pose or external object lost");
  const auto& full = batches.at(radios[1]).poses.front();
  require(full.id == 2 && full.x == 1.25f && full.z == 0.7f && full.qz == 0.6f && full.qw == 0.8f,
      "Full pose changed while routing");
  require(batches.at(radios[0]).positions.back().id == 42 &&
      batches.at(radios[1]).positions.back().id == 42,
      "connection:none object was not forwarded to every radio");
}

void emptyFrames()
{
  NamedPoseArray frame;
  require(crazyflie_server_detail::routeMocap(frame, {}, {}, {}).empty(), "Empty frame produced packets");
  frame.poses.push_back(pose("unknown"));
  require(crazyflie_server_detail::routeMocap(frame, {}, {}, {"radio"}).empty(),
      "Unconfigured object produced packets");
}

} // namespace

int main()
{
  try {
    nineteenDroneRouting();
    fullPosesAndExternalObjects();
    emptyFrames();
    std::cout << "3 mocap routing checks passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
