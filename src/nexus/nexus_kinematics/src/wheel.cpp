#include <nexus_kinematics/wheel.hpp>

#include <cmath>
#include <stdexcept>
#include <sstream>

namespace nexus_kinematics
{
  Wheel::Wheel(int pulses_per_rev, double wheel_radius_m, std::string name)
      : pulses_per_rev_(pulses_per_rev), wheel_radius_m_(wheel_radius_m), name_(std::move(name))
  {
    if (pulses_per_rev_ <= 0)
      throw std::invalid_argument("Wheel[" + name_ + "]: pulses_per_rev must be > 0");
    if (wheel_radius_m_ <= 0.0)
      throw std::invalid_argument("Wheel[" + name_ + "]: wheel_radius_m must be > 0");
  }

  // ─────────────────────────────────────────────────────────────────────────────
  void Wheel::update(int64_t ticks, double dt_seconds)
  {
    if (dt_seconds <= 0.0)
      throw std::invalid_argument("Wheel[" + name_ + "]: dt must be > 0");

    if (!initialised_)
    {
      // First call — seed previous tick count, produce zero velocity
      prev_ticks_ = ticks;
      delta_ticks_ = 0;
      rpm_ = 0.0;
      speed_mps_ = 0.0;
      initialised_ = true;
      return;
    }

    delta_ticks_ = ticks - prev_ticks_;
    prev_ticks_ = ticks;

    // revolutions per second = delta_ticks / PPR / dt
    const double rps = static_cast<double>(delta_ticks_) / static_cast<double>(pulses_per_rev_) / dt_seconds;

    rpm_ = rps * 60.0;
    speed_mps_ = rpm_to_mps(rpm_, wheel_radius_m_);
  }

  // ─────────────────────────────────────────────────────────────────────────────
  double Wheel::rpm() const { return rpm_; }
  double Wheel::speed_mps() const { return speed_mps_; }
  int64_t Wheel::delta_ticks() const { return delta_ticks_; }
  int64_t Wheel::prev_ticks() const { return prev_ticks_; }

  // ─────────────────────────────────────────────────────────────────────────────
  // Static helpers
  // ─────────────────────────────────────────────────────────────────────────────

  double Wheel::rpm_to_mps(double rpm, double wheel_radius_m)
  {
    // linear speed = angular_velocity * radius
    // ω (rad/s)    = RPM * 2π / 60
    return (rpm / 60.0) * TWO_PI * wheel_radius_m;
  }

  double Wheel::mps_to_rpm(double mps, double wheel_radius_m)
  {
    if (wheel_radius_m <= 0.0)
      throw std::invalid_argument("wheel_radius_m must be > 0");
    return (mps / (TWO_PI * wheel_radius_m)) * 60.0;
  }

  double Wheel::rpm_to_rads(double rpm)
  {
    return rpm * TWO_PI / 60.0;
  }

  double Wheel::rads_to_rpm(double rads)
  {
    return rads * 60.0 / TWO_PI;
  }
}
