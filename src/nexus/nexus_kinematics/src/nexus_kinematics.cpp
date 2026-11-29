#include <nexus_kinematics/nexus_kinematics.hpp>

namespace nexus_kinematics
{

  NexusKinematics::NexusKinematics(double wheel_radius_m,
                                   double base_radius_m,
                                   int pulses_per_rev)
      : wheel_radius_m_(wheel_radius_m),
        base_radius_m_(base_radius_m),
        wheels_({{Wheel(pulses_per_rev, wheel_radius_m, "FL"),
                  Wheel(pulses_per_rev, wheel_radius_m, "FR"),
                  Wheel(pulses_per_rev, wheel_radius_m, "RL"),
                  Wheel(pulses_per_rev, wheel_radius_m, "RR")}})
  {
    if (base_radius_m_ <= 0.0)
      throw std::invalid_argument("NexusKinematics: base_radius_m must be > 0");

    for (std::size_t i = 0; i < WHEEL_COUNT; ++i)
    {
      const double theta = wheelAngle(i);

      kinematics_matrix_(i, 0) = -std::sin(theta);
      kinematics_matrix_(i, 1) = std::cos(theta);
      kinematics_matrix_(i, 2) = base_radius_m_;
    }

    kinematics_pinv_ =
        kinematics_matrix_
            .jacobiSvd(Eigen::ComputeFullU | Eigen::ComputeFullV)
            .solve(Eigen::Matrix<double, WHEEL_COUNT, WHEEL_COUNT>::Identity());
  }

  double NexusKinematics::wheelAngle(std::size_t i) const
  {
    constexpr double angle_bw_wheels = (2.0 * M_PI) / WHEEL_COUNT;
    return angle_bw_wheels * static_cast<double>(i) + wheel_offset_;
  }

  void NexusKinematics::updateEncoders(const std::array<int64_t, WHEEL_COUNT> &ticks,
                                       double dt)
  {
    for (std::size_t i = 0; i < WHEEL_COUNT; ++i)
      wheels_[i].update(ticks[i], dt);
  }

  BodyVelocity NexusKinematics::forwardKinematics() const
  {
    return forwardKinematics(currentWheelSpeeds());
  }

  BodyVelocity NexusKinematics::forwardKinematics(const WheelSpeeds &ws) const
  {
    WheelVector omega;

    omega(FRONT_LEFT) = ws.fl();
    omega(REAR_LEFT) = ws.rl();
    omega(REAR_RIGHT) = ws.rr();
    omega(FRONT_RIGHT) = ws.fr();

    const Eigen::Vector3d V = kinematics_pinv_ * omega;

    return {V(0), V(1), V(2)};
  }

  WheelSpeeds NexusKinematics::inverseKinematics(const BodyVelocity &bv) const
  {
    Eigen::Vector3d body_velocity;
    body_velocity << bv.vx, bv.vy, bv.wz;

    WheelVector speed = kinematics_matrix_ * body_velocity;

    return {
        speed(FRONT_LEFT),
        speed(REAR_LEFT),
        speed(REAR_RIGHT),
        speed(FRONT_RIGHT)};
  }

  const Wheel &NexusKinematics::wheel(WheelIndex idx) const
  {
    return wheels_.at(static_cast<std::size_t>(idx));
  }

  WheelSpeeds NexusKinematics::currentWheelSpeeds() const
  {
    WheelSpeeds ws;
    for (std::size_t i = 0; i < WHEEL_COUNT; ++i)
      ws.mps[i] = wheels_[i].speed_mps();
    return ws;
  }

}
