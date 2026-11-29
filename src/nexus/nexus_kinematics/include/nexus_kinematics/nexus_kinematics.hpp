#ifndef NEXUS_KINEMATICS_HPP
#define NEXUS_KINEMATICS_HPP

#include <array>
#include <cmath>
#include <stdexcept>
#include <Eigen/Dense>

#include <nexus_kinematics/utils.hpp>
#include <nexus_kinematics/wheel.hpp>

namespace nexus_kinematics
{

  class NexusKinematics
  {
  public:
    NexusKinematics(double wheel_radius_m,
                    double base_radius_m,
                    int pulses_per_rev);

    void updateEncoders(const std::array<int64_t, WHEEL_COUNT> &ticks,
                        double dt);

    BodyVelocity forwardKinematics() const;
    BodyVelocity forwardKinematics(const WheelSpeeds &ws) const;

    WheelSpeeds inverseKinematics(const BodyVelocity &bv) const;

    const Wheel &wheel(WheelIndex idx) const;
    WheelSpeeds currentWheelSpeeds() const;

    double wheelRadius() const { return wheel_radius_m_; }
    double baseRadius() const { return base_radius_m_; }

  private:
    static constexpr double wheel_offset_ = M_PI / 4.0;

    using KinematicsMatrix = Eigen::Matrix<double, WHEEL_COUNT, 3>;
    using WheelVector = Eigen::Matrix<double, WHEEL_COUNT, 1>;
    using PseudoInverseMatrix = Eigen::Matrix<double, 3, WHEEL_COUNT>;

    double wheelAngle(std::size_t i) const;

    double wheel_radius_m_;
    double base_radius_m_;

    std::array<Wheel, WHEEL_COUNT> wheels_;
    KinematicsMatrix kinematics_matrix_;
    PseudoInverseMatrix kinematics_pinv_;
  };

}

#endif
