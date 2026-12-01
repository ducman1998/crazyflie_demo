#include <chrono>
#include <deque>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <crazyflie_cpp/logging_reset.h>

using bitcraze::crazyflieLinkCpp::Packet;

namespace {

void require(bool condition, const std::string& message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

Packet reply(uint8_t command = 5, uint8_t block = 0, uint8_t result = 0)
{
  Packet packet(5, 1, 3);
  packet.setPayloadAt<uint8_t>(0, command);
  packet.setPayloadAt<uint8_t>(1, block);
  packet.setPayloadAt<uint8_t>(2, result);
  // Bytes beyond the three-byte payload must not affect the one-byte result.
  packet.setPayloadAt<uint8_t>(3, 0xff);
  packet.setPayloadAt<uint8_t>(4, 0xff);
  packet.setPayloadAt<uint8_t>(5, 0xff);
  return packet;
}

Packet logData(uint8_t block = 0)
{
  Packet packet(5, 2, 5);
  packet.setPayloadAt<uint8_t>(0, block);
  return packet;
}

struct FakeLink
{
  std::chrono::steady_clock::time_point time{};
  std::deque<Packet> incoming;
  std::vector<std::string> warnings;
  std::function<void(FakeLink&)> onSend;
  bool continuousLogs = false;
  int sends = 0;
  int processed = 0;

  void send(const Packet& packet)
  {
    require(packet.port() == 5 && packet.channel() == 1 &&
            packet.payloadSize() == 1 && packet.payloadAt<uint8_t>(0) == 5,
            "Expected a logging-reset request");
    ++sends;
    if (onSend) {
      onSend(*this);
    }
  }

  Packet recv(unsigned int timeout)
  {
    require(timeout > 0 && timeout <= 50, "Receive wait is not bounded");
    if (!incoming.empty()) {
      time += std::chrono::milliseconds(1);
      const auto packet = incoming.front();
      incoming.pop_front();
      return packet;
    }
    if (continuousLogs) {
      time += std::chrono::milliseconds(1);
      return logData();
    }
    time += std::chrono::milliseconds(timeout);
    return Packet();
  }

  void reset()
  {
    crazyflie_detail::resetLogging(
        *this, [this](const Packet&) { ++processed; },
        [this](const std::string& text) { warnings.push_back(text); },
        [this] { return time; });
  }

  std::string expectFailure()
  {
    try {
      reset();
    } catch (const std::runtime_error& error) {
      return error.what();
    }
    throw std::runtime_error("Logging reset unexpectedly succeeded");
  }
};

void immediateReply()
{
  FakeLink link;
  link.incoming.push_back(reply(5, 255));  // Reset has no defined block ID.
  link.reset();
  require(link.sends == 1 && link.warnings.empty(), "Immediate reset was retried");
  require(crtpLogControlResponse::result(reply()) == crtpLogControlResultOk,
          "Result decoding read beyond its single wire byte");
}

void lostReplyAndOldPackets()
{
  FakeLink link;
  link.onSend = [](FakeLink& state) {
    state.incoming.push_back(logData(0));
    state.incoming.push_back(logData(1));
    state.incoming.push_back(reply(3));  // A stale START response is not RESET.
    state.incoming.push_back(Packet(0, 0, 1));  // Console packets still dispatch.
    if (state.sends == 2) {
      state.incoming.push_back(reply());
    }
  };
  link.reset();
  require(link.sends == 2, "Lost reset reply did not cause one retry");
  require(link.processed == 4, "Old log data was dispatched, or other packets lost");
  require(link.warnings.size() == 2, "Expected retry warning and one discard summary");
  require(link.warnings.back().find("Discarded 4") != std::string::npos,
          "Old logging packets were not counted");
}

void missingReplyAndWrongCommand()
{
  FakeLink link;
  link.onSend = [](FakeLink& state) { state.incoming.push_back(reply(3)); };
  const auto error = link.expectFailure();
  require(link.sends == 3, "Missing reply did not stop after three attempts");
  require(link.time.time_since_epoch() == std::chrono::milliseconds(3000),
          "Unrelated replies extended the reset deadline");
  require(error.find("timed out after 3 attempts") != std::string::npos,
          "Timeout diagnostic is missing");
}

void continuousOldLogsDoNotExtendDeadline()
{
  FakeLink link;
  link.continuousLogs = true;
  const auto error = link.expectFailure();
  require(link.sends == 3 && link.warnings.size() == 2,
          "Old logs caused unlimited retries or warning spam");
  require(link.processed == 0, "Old logs reached new-session callbacks");
  require(link.time.time_since_epoch() == std::chrono::milliseconds(3000),
          "A continuous log stream prevented timeout");
  require(error.find("discarded 3000") != std::string::npos,
          "Timeout omitted old logging packet count");
}

void firmwareRejection()
{
  FakeLink link;
  link.incoming.push_back(reply(5, 0, 8));
  const auto error = link.expectFailure();
  require(link.sends == 1 && error.find("result 8") != std::string::npos,
          "Firmware rejection was hidden or retried");
}

void matchCommandAndBlock()
{
  const crtpLogStartRequest request(2, 10);
  require(crtpLogControlResponse::matches(reply(3, 2), request), "Valid START reply rejected");
  require(!crtpLogControlResponse::matches(reply(5, 2), request), "Late RESET matched START");
  require(!crtpLogControlResponse::matches(reply(3, 1), request), "Wrong block matched START");
  Packet shortReply(5, 1, 2);
  require(!crtpLogControlResponse::matches(shortReply, request), "Short reply was accepted");
}

}  // namespace

int main()
{
  try {
    immediateReply();
    lostReplyAndOldPackets();
    missingReplyAndWrongCommand();
    continuousOldLogsDoNotExtendDeadline();
    firmwareRejection();
    matchCommandAndBlock();
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
  return 0;
}
