#pragma once

#include <string>
#include <math.h>
#include <nexus_kinematics/utils.hpp>
namespace nexus_kinematics
{
  class Wheel
  {
  public:
    /**
     * @param pulses_per_rev  Encoder ticks per full wheel revolution (PPR)
     * @param wheel_radius_m  Wheel radius in metres
     * @param name            Human-readable label (e.g. "FL")
     */
    explicit Wheel(int pulses_per_rev,
                   double wheel_radius_m,
                   std::string name = "");

    void update(int64_t ticks, double dt_seconds);
    double rpm() const;
    double speed_mps() const;
    int64_t delta_ticks() const;
    int64_t prev_ticks() const;

    static double rpm_to_mps(double rpm, double wheel_radius_m);
    static double mps_to_rpm(double mps, double wheel_radius_m);
    static double rpm_to_rads(double rpm);
    static double rads_to_rpm(double rads);

  private:
    int pulses_per_rev_;
    double wheel_radius_m_;
    std::string name_;

    int64_t prev_ticks_{0};
    int64_t delta_ticks_{0};
    double rpm_{0.0};
    double speed_mps_{0.0};
    bool initialised_{false};
  };
}
