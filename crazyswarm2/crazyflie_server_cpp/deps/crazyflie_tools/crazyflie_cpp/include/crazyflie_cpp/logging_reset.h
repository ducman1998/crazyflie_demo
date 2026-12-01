#pragma once

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>

#include "crtp.h"

namespace crazyflie_detail {

// A transport and clock are supplied so startup failure cases can be tested
// without a radio. Only logging reset is retried: it is safe to repeat before
// creating the new session's log blocks.
template<class Connection, class ProcessPacket, class Warning, class Now>
void resetLogging(Connection& connection, ProcessPacket processPacket,
                  Warning warning, Now now)
{
  const crtpLogResetRequest request;
  const int attempts = 3;
  const auto timeout = std::chrono::milliseconds(1000);
  size_t discarded = 0;
  for (int attempt = 1; attempt <= attempts; ++attempt) {
    connection.send(request);
    const auto deadline = now() + timeout;
    while (now() < deadline) {
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
          deadline - now()).count();
      // recv(0) means an infinite wait in the legacy transport API.
      const auto wait = static_cast<unsigned int>(std::max<int64_t>(
          1, std::min<int64_t>(50, remaining)));
      const auto packet = connection.recv(wait);
      if (!packet.valid()) {
        continue;
      }
      if (crtpLogControlResponse::matches(packet, request)) {
        const auto result = crtpLogControlResponse::result(packet);
        if (result != crtpLogControlResultOk) {
          throw std::runtime_error("Firmware rejected logging reset (result " +
                                   std::to_string(static_cast<int>(result)) + ")");
        }
        if (discarded) {
          warning("Discarded " + std::to_string(discarded) +
                  " old logging packets during logging reset");
        }
        return;
      }
      if (crtpLogDataResponse::valid(packet)) {
        // These packets belong to the old logging configuration. Do not decode
        // them with callbacks for the new configuration or flood the console.
        ++discarded;
      } else {
        processPacket(packet);
      }
    }
    if (attempt < attempts) {
      warning("Logging reset attempt " + std::to_string(attempt) + "/" +
              std::to_string(attempts) + " timed out after 1000 ms; retrying");
    }
  }
  throw std::runtime_error(
      "Logging reset timed out after 3 attempts (1000 ms each); discarded " +
      std::to_string(discarded) + " old logging packets. Check the radio link, "
      "close other clients, and reboot the grounded drone before retrying.");
}

}  // namespace crazyflie_detail
