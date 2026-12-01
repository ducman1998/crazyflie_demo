#include <cmath>
#include <iostream>
#include <stdexcept>

#include <crazyflie_cpp/crtp.h>

namespace {

void require(bool condition, const char* message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

float decodedYawRate(const crtpVelocityWorldSetpointRequest& packet)
{
  require(packet.port() == 7 && packet.channel() == 0 && packet.payloadSize() == 17,
          "World velocity packet layout changed");
  require(packet.payloadAt<uint8_t>(0) == 1, "Expected legacy world velocity packet");
  // Firmware legacyVelocityDecoder negates the wire yaw rate (degrees/s).
  return -packet.payloadAt<float>(13);
}

float yawError(float target, float actual)
{
  return std::remainder(target - actual, 360.0f);
}

void checkYawHold(float target, float initial)
{
  float yaw = initial;
  for (int step = 0; step < 100; ++step) {
    const float error = yawError(target, yaw);
    const float requested = std::fmax(-45.0f, std::fmin(45.0f, 2.5f * error));
    const crtpVelocityWorldSetpointRequest packet(0.2f, -0.3f, 0.1f, requested);
    const float actualRate = decodedYawRate(packet);
    require(actualRate * error >= 0.0f, "Yaw feedback drives away from target");
    yaw += actualRate * 0.02f;
  }
  require(std::fabs(yawError(target, yaw)) < 0.5f, "Yaw did not converge to target");
}

}  // namespace

int main()
{
  try {
    for (const float rate : {-45.0f, -2.5f, 0.0f, 2.5f, 45.0f}) {
      const crtpVelocityWorldSetpointRequest packet(0.2f, -0.3f, 0.1f, rate);
      require(decodedYawRate(packet) == rate, "Decoded yaw rate differs from requested rate");
      require(packet.payloadAt<float>(1) == 0.2f && packet.payloadAt<float>(5) == -0.3f
              && packet.payloadAt<float>(9) == 0.1f, "XYZ velocity changed");
    }
    checkYawHold(0.0f, 20.0f);
    checkYawHold(0.0f, -20.0f);
    checkYawHold(179.0f, -179.0f);
    checkYawHold(-179.0f, 179.0f);
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
  return 0;
}
