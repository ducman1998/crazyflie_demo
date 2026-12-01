#include <algorithm>
#include <array>
#include <cstring>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include <crazyflie_cpp/crtp.h>
#include "OutgoingPacketQueue.h"
#include "RadioSchedule.h"

using bitcraze::crazyflieLinkCpp::OutgoingPacketQueue;
using bitcraze::crazyflieLinkCpp::Packet;
using bitcraze::crazyflieLinkCpp::RadioSchedule;

namespace {

void require(bool condition, const char* message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

Packet velocity(float z)
{
  return crtpVelocityWorldSetpointRequest(0.0f, 0.0f, z, 0.0f);
}

void latestAndOrdinaryPackets()
{
  OutgoingPacketQueue queue;
  crtpLogStartRequest log(3, 4);
  queue.push(log);
  for (int i = 0; i < 10000; ++i) {
    queue.pushLatest(velocity(static_cast<float>(i)));
    require(queue.size() == 2, "Velocity backlog grew during congestion");
  }
  require(queue.top().port() == log.port(), "Ordinary packet priority changed");
  queue.pop();
  require(queue.top().payloadAt<float>(9) == 9999.0f, "Newest velocity was not retained");
  queue.pop();
  require(queue.empty(), "Unexpected packets remain");

  // Only explicitly replaceable packets may be collapsed, even on the same
  // port/channel/type. A different type or channel is a separate stream.
  auto first = velocity(1.0f);
  auto other_type = first;
  other_type.setPayloadAt<uint8_t>(0, 8);
  auto other_channel = first;
  other_channel.setChannel(1);
  queue.push(first);
  queue.pushLatest(first);
  queue.pushLatest(other_type);
  queue.pushLatest(other_channel);
  queue.pushLatest(velocity(2.0f));
  require(queue.size() == 4, "Unrelated packets were discarded");
  require(queue.top().payloadAt<float>(9) == 1.0f, "Ordinary packet was replaced");
}

void orderingAfterPartialDrain()
{
  OutgoingPacketQueue queue;
  for (uint8_t id = 0; id < 3; ++id) {
    Packet packet(5, 1, 1);
    packet.setPayloadAt<uint8_t>(0, id);
    queue.push(packet);
  }
  queue.pop();
  queue.pop();
  Packet next(5, 1, 1);
  next.setPayloadAt<uint8_t>(0, 3);
  queue.push(next);
  require(queue.top().payloadAt<uint8_t>(0) == 2, "Queue depth was reused as enqueue order");
  queue.pop();
  require(queue.top().payloadAt<uint8_t>(0) == 3, "Ordinary FIFO order changed");
}

void retryAndStop()
{
  OutgoingPacketQueue queue;
  queue.pushLatest(velocity(0.75f));
  Packet retry = queue.top();
  queue.pop();
  // Represent the SafeLink bits attached to an already-transmitted packet.
  retry.raw()[0] = static_cast<uint8_t>(retry.raw()[0] | 0x0c);
  std::array<uint8_t, CRTP_MAXSIZE> transmitted{};
  std::memcpy(transmitted.data(), retry.raw(), retry.size());
  for (int i = 0; i < 200; ++i) {
    queue.pushLatest(velocity(-0.75f));
  }
  require(queue.size() == 1, "More than one velocity pending behind retry");
  require(std::memcmp(transmitted.data(), retry.raw(), retry.size()) == 0,
      "New velocity changed a SafeLink retry");
  require(queue.top().payloadAt<float>(9) == -0.75f, "Descent command was not retained");

  crtpLogStartRequest log(2, 4);
  queue.push(log);
  queue.discardLatest();
  queue.push(crtpNotifySetpointsStopRequest(0));
  require(queue.size() == 2, "Stop cleared an ordinary request or retained old velocity");
  while (!queue.empty()) {
    require(queue.top().payloadSize() != 17, "Old velocity survived mode change");
    queue.pop();
  }
  require(std::memcmp(transmitted.data(), retry.raw(), retry.size()) == 0,
      "Stop changed an outstanding reliable-link packet");
}

void concurrentUpdates()
{
  OutgoingPacketQueue queue;
  std::mutex mutex;
  bool finished = false;
  float last = -1.0f;
  std::thread producer([&] {
    for (int i = 0; i < 10000; ++i) {
      const std::lock_guard<std::mutex> lock(mutex);
      queue.pushLatest(velocity(static_cast<float>(i)));
    }
    const std::lock_guard<std::mutex> lock(mutex);
    finished = true;
  });
  bool bounded = true;
  bool ordered = true;
  while (true) {
    const std::lock_guard<std::mutex> lock(mutex);
    bounded = bounded && queue.size() <= 1;
    if (!queue.empty()) {
      const float z = queue.top().payloadAt<float>(9);
      ordered = ordered && z > last;
      last = z;
      queue.pop();
    } else if (finished) {
      break;
    }
  }
  producer.join();
  require(bounded && ordered && last == 9999.0f,
      "Concurrent enqueue/transmission did not preserve latest-command behavior");
}

void continuousTrafficFairness()
{
  RadioSchedule schedule;
  // Several channels on one dongle, and more individual connections than fit
  // in one batch. Saturate every queue continuously, including a failed drone.
  std::vector<RadioSchedule::Connection> connections(3, {true, 1000, false});
  connections.insert(connections.end(), 19, {false, 1000, true});
  std::vector<int> served(connections.size(), 0);
  for (int round = 0; round < 30; ++round) {
    const auto batch = schedule.next(connections);
    size_t broadcasts = 0;
    size_t unicasts = 0;
    bool saw_unicast = false;
    std::vector<bool> individual_seen(connections.size(), false);
    for (const auto index : batch) {
      require(index < connections.size(), "Invalid scheduled connection");
      ++served[index];
      if (connections[index].broadcast) {
        require(!saw_unicast, "Broadcast batch was fragmented");
        ++broadcasts;
      } else {
        require(!individual_seen[index], "One drone consumed another drone's turn");
        individual_seen[index] = true;
        saw_unicast = true;
        ++unicasts;
      }
    }
    require(broadcasts == 2 && unicasts == 8, "One class starved the other");
    if (round == 2) {
      require(std::all_of(served.begin(), served.end(), [](int count) { return count > 0; }),
          "Continuous traffic starved a connection across three passes");
    }
  }
}

void idleAndChangingConnections()
{
  RadioSchedule schedule;
  require(schedule.next({}).empty(), "Empty radio generated traffic");
  require(schedule.next({{true, 0, false}, {false, 0, false}}).empty(),
      "Disabled polling generated traffic");
  auto batch = schedule.next({{true, 1, false}, {false, 0, true}});
  require(batch == std::vector<size_t>({0, 1}), "Mocap/polling schedule incorrect");
  batch = schedule.next({{true, 100, false}});
  require(batch == std::vector<size_t>({0, 0}), "Packed mocap batch was not bounded at two");
  batch = schedule.next({{false, 1, false}});
  require(batch == std::vector<size_t>({0}), "Changed connection list lost a pending request");
}

void congestedFlightAndRecovery()
{
  RadioSchedule schedule;
  std::array<OutgoingPacketQueue, 6> queues;
  std::array<Packet, 6> retries;
  std::array<float, 6> delivered{};
  for (int tick = 0; tick < 100; ++tick) {
    // Five drones generate a burst of ten updates before the radio gets a turn.
    // Mocap is continuously backlogged; one drone loses ACKs for several turns.
    for (size_t drone = 1; drone < queues.size(); ++drone) {
      for (int update = 0; update < 10; ++update) {
        queues[drone].pushLatest(velocity(static_cast<float>(tick * 10 + update)));
      }
      require(queues[drone].size() == 1, "Congestion accumulated old flight commands");
    }
    queues[0].push(Packet(6, 2, 1));
    queues[0].push(Packet(6, 2, 1));
    std::vector<RadioSchedule::Connection> ready;
    for (size_t i = 0; i < queues.size(); ++i) {
      ready.push_back({i == 0, queues[i].size() + (retries[i] ? 1u : 0u), false});
    }
    for (const auto i : schedule.next(ready)) {
      Packet packet;
      if (retries[i]) {
        packet = retries[i];
      } else {
        packet = queues[i].top();
        queues[i].pop();
      }
      if (i == 1 && tick >= 10 && tick < 15) {
        retries[i] = packet;
      } else {
        retries[i] = Packet();
        if (i > 0) {
          delivered[i] = packet.payloadAt<float>(9);
        }
      }
    }
    if (tick >= 10 && tick < 15) {
      require(delivered[2] == static_cast<float>(tick * 10 + 9),
          "One drone's retry starved a healthy drone");
    }
  }
  for (size_t i = 1; i < queues.size(); ++i) {
    require(delivered[i] == 999.0f, "Command stream did not recover after packet loss");
    queues[i].pushLatest(velocity(0.75f));
    queues[i].discardLatest();
    queues[i].push(crtpNotifySetpointsStopRequest(0));
    require(queues[i].size() == 1 && queues[i].top().payloadSize() != 17,
        "Recovery retained a queued climb command");
  }
}

} // namespace

int main()
{
  try {
    latestAndOrdinaryPackets();
    orderingAfterPartialDrain();
    retryAndStop();
    concurrentUpdates();
    continuousTrafficFairness();
    idleAndChangingConnections();
    congestedFlightAndRecovery();
    std::cout << "7 radio traffic checks passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
