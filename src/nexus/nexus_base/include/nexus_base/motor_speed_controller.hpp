#include <cmath>
#include <iostream>

class MotorSpeedController {
 public:
  MotorSpeedController(float kp, float ki, float kd, float kv, float output_min,
                       float output_max, float tolerance, float min_pwm,
                       float derivative_alpha = 0.2f)
      : kp_(kp),
        ki_(ki),
        kd_(kd),
        kv_(kv),
        output_min_(output_min),
        output_max_(output_max),
        tolerance_(tolerance),
        min_pwm_(min_pwm),
        derivative_alpha_(derivative_alpha),
        integral_(0.0f),
        prev_speed_(0.0f),
        d_filtered_(0.0f) {
    std::cout << "kp: " << kp << "  ki:" << ki << "  kd:" << kd << "  kv:" << kv
              << "  ou:tput_min" << output_min << "  ou:tput_max" << output_max
              << "  to:lerance" << tolerance << "  mi:n_pwm" << min_pwm
              << "  de:rivative_alpha" << derivative_alpha << "\n";
  }

  float update(float target_speed, float measured_speed, float dt) {
    if (dt <= 0.0f) return 0.0f;

    // --------------------------------
    // Full speed error
    // --------------------------------
    float error = target_speed - measured_speed;

    // --------------------------------
    // Proportional deadband
    // --------------------------------
    float p_error = error;
    if (std::fabs(error) < tolerance_) {
      p_error = 0.0f;
    }

    // --------------------------------
    // Feedforward
    // --------------------------------
    float u_ff = kv_ * target_speed;

    // --------------------------------
    // Proportional
    // --------------------------------
    float p = kp_ * p_error;

    // --------------------------------
    // Derivative on measurement
    // --------------------------------
    float d_speed = (measured_speed - prev_speed_) / dt;

    d_filtered_ =
        derivative_alpha_ * d_speed + (1.0f - derivative_alpha_) * d_filtered_;

    float d = -kd_ * d_filtered_;

    // --------------------------------
    // Integral candidate
    // --------------------------------
    float integral_candidate = integral_ + ki_ * error * dt;

    // --------------------------------
    // Unsaturated output
    // --------------------------------
    float u_unsat = u_ff + p + integral_candidate + d;

    // --------------------------------
    // Saturation
    // --------------------------------
    float u_sat = clamp(u_unsat, output_min_, output_max_);

    // --------------------------------
    // Anti-windup
    // --------------------------------
    if (u_unsat >= output_min_ && u_unsat <= output_max_) {
      integral_ = integral_candidate;
    }

    // --------------------------------
    // Minimum PWM threshold
    // --------------------------------
    if (std::fabs(target_speed) > 0.0f) {
      if (std::fabs(u_sat) < min_pwm_) {
        u_sat = sign(u_sat) * min_pwm_;
      }
    } else {
      u_sat = 0.0f;
      integral_ = 0.0f;
    }

    prev_speed_ = measured_speed;

    return u_sat;
  }

  void reset() {
    integral_ = 0.0f;
    prev_speed_ = 0.0f;
    d_filtered_ = 0.0f;
  }

 private:
  float clamp(float value, float min_val, float max_val) {
    if (value < min_val) return min_val;
    if (value > max_val) return max_val;
    return value;
  }

  float sign(float x) {
    if (x > 0.0f) return 1.0f;
    if (x < 0.0f) return -1.0f;
    return 0.0f;
  }

 private:
  float kp_;
  float ki_;
  float kd_;
  float kv_;

  float output_min_;
  float output_max_;

  float tolerance_;
  float min_pwm_;
  float derivative_alpha_;

  float integral_;
  float prev_speed_;
  float d_filtered_;
};
