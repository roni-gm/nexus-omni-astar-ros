#pragma once

#include <array>
#include <math.h>

namespace nexus_kinematics
{
  constexpr double TWO_PI = 2.0 * M_PI;

  enum WheelIndex : std::size_t
  {
    FRONT_LEFT = 0,
    REAR_LEFT = 1,
    REAR_RIGHT = 2,
    FRONT_RIGHT = 3,
    WHEEL_COUNT = 4
  };

  struct BodyVelocity
  {
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};
  };

  struct WheelSpeeds
  {
    std::array<double, WHEEL_COUNT> mps{};

    double &fl() { return mps[FRONT_LEFT]; }
    double &fr() { return mps[FRONT_RIGHT]; }
    double &rl() { return mps[REAR_LEFT]; }
    double &rr() { return mps[REAR_RIGHT]; }

    const double &fl() const { return mps[FRONT_LEFT]; }
    const double &fr() const { return mps[FRONT_RIGHT]; }
    const double &rl() const { return mps[REAR_LEFT]; }
    const double &rr() const { return mps[REAR_RIGHT]; }
  };
}
