#include "nexus_kinematics/nexus_kinematics.hpp"

#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>

using namespace nexus_kinematics;

// ─── helpers ─────────────────────────────────────────────────────────────────
static bool near(double a, double b, double eps = 1e-5)
{
  return std::abs(a - b) < eps;
}

static void print_bv(const char *label, const BodyVelocity &bv)
{
  std::cout << std::fixed << std::setprecision(4)
            << label
            << "  vx=" << bv.vx
            << "  vy=" << bv.vy
            << "  wz=" << bv.wz
            << '\n';
}

static void print_ws(const char *label, const WheelSpeeds &ws)
{
  std::cout << std::fixed << std::setprecision(4)
            << label
            << "  FL=" << ws.fl()
            << "  FR=" << ws.fr()
            << "  RL=" << ws.rl()
            << "  RR=" << ws.rr()
            << '\n';
}

// ─── tests ───────────────────────────────────────────────────────────────────

void test_wheel_rpm_conversion()
{
  std::cout << "── test_wheel_rpm_conversion ─────────────────────────\n";
  constexpr int PPR = 1440;
  constexpr double RADIUS = 0.05; // 5 cm
  constexpr double DT = 0.05;     // 20 Hz

  Wheel w(PPR, RADIUS, "TEST");

  // First update: seed only, speed = 0
  w.update(0, DT);
  assert(near(w.rpm(), 0.0));

  // One full revolution in DT seconds
  // → ticks = PPR, RPM = 1/DT * 60 = 1200
  w.update(PPR, DT);
  const double expected_rpm = (1.0 / DT) * 60.0; // 1200 RPM
  std::cout << "  RPM (expected " << expected_rpm << "): " << w.rpm() << '\n';
  assert(near(w.rpm(), expected_rpm, 1e-4));

  // speed = ω * r = (RPM * 2π/60) * r
  const double expected_mps = Wheel::rpm_to_mps(expected_rpm, RADIUS);
  std::cout << "  speed m/s (expected " << expected_mps << "): " << w.speed_mps() << '\n';
  assert(near(w.speed_mps(), expected_mps, 1e-6));

  // Round-trip: mps → rpm → mps
  const double rt_rpm = Wheel::mps_to_rpm(expected_mps, RADIUS);
  assert(near(rt_rpm, expected_rpm, 1e-6));

  std::cout << "  PASS\n\n";
}

void test_forward_kinematics()
{
  std::cout << "── test_forward_kinematics ───────────────────────────\n";
  // Robot params
  NexusKinematics kin(0.05, 0.10, 1440);

  // ── pure forward (vx = 1.0, vy = 0, wz = 0) ──
  {
    BodyVelocity cmd{1.0, 0.0, 0.0};
    WheelSpeeds ws = kin.inverseKinematics(cmd);
    print_ws("test ", ws);
    BodyVelocity got = kin.forwardKinematics(ws);
    print_bv("  pure_fwd cmd :", cmd);
    print_bv("  pure_fwd got :", got);
    assert(near(got.vx, 1.0) && near(got.vy, 0.0) && near(got.wz, 0.0));
    std::cout << "  PASS\n";
  }

  // ── pure strafe left (vy = 1.0) ──
  {
    BodyVelocity cmd{0.0, 1.0, 0.0};
    WheelSpeeds ws = kin.inverseKinematics(cmd);
    BodyVelocity got = kin.forwardKinematics(ws);
    print_bv("  strafe   cmd :", cmd);
    print_bv("  strafe   got :", got);
    assert(near(got.vx, 0.0) && near(got.vy, 1.0) && near(got.wz, 0.0));
    std::cout << "  PASS\n";
  }

  // ── pure rotation (wz = 1.0) ──
  {
    BodyVelocity cmd{0.0, 0.0, 1.0};
    WheelSpeeds ws = kin.inverseKinematics(cmd);
    BodyVelocity got = kin.forwardKinematics(ws);
    print_bv("  rotate   cmd :", cmd);
    print_bv("  rotate   got :", got);
    assert(near(got.vx, 0.0) && near(got.vy, 0.0) && near(got.wz, 1.0));
    std::cout << "  PASS\n";
  }

  std::cout << '\n';
}

void test_inverse_kinematics_wheel_speeds()
{
  std::cout << "── test_inverse_kinematics_wheel_speeds ──────────────\n";
  NexusKinematics kin(0.05, 0.10, 1440);

  // Pure forward: all wheels spin at same speed
  {
    BodyVelocity cmd{1.0, 0.0, 0.0};
    WheelSpeeds ws = kin.inverseKinematics(cmd);
    print_ws("  pure_fwd ws:", ws);
    // FL and RR positive, FR and RL negative (from matrix)
    assert(near(ws.fl(), -0.7071, 1e-3));
    assert(near(ws.fr(), 0.7071, 1e-3));
    assert(near(ws.rl(), -0.7071, 1e-3));
    assert(near(ws.rr(), 0.7071, 1e-3));
    std::cout << "  PASS\n";
  }

  // Pure strafe left: wheels form an X pattern
  {
    BodyVelocity cmd{0.0, 1.0, 0.0};
    WheelSpeeds ws = kin.inverseKinematics(cmd);
    print_ws("  strafe   ws:", ws);
    assert(near(ws.fl(), 0.7071, 1e-3));
    assert(near(ws.fr(), 0.7071, 1e-3));
    assert(near(ws.rl(), -0.7071, 1e-3));
    assert(near(ws.rr(), -0.7071, 1e-3));
    std::cout << "  PASS\n";
  }

  std::cout << '\n';
}

void test_encoder_integration()
{
  std::cout << "── test_encoder_integration ──────────────────────────\n";
  constexpr double DT = 0.05; // 20 Hz
  constexpr int PPR = 1440;
  constexpr double RADIUS = 0.05;

  NexusKinematics kin(RADIUS, 0.10, PPR);

  // Simulate: all wheels advance by PPR/2 ticks → half revolution each step
  std::array<int64_t, WHEEL_COUNT> ticks = {0, 0, 0, 0};
  kin.updateEncoders(ticks, DT); // seed

  // Forward motion: FL=-, FR=+, RL=-, RR=+  (inverse kinematics pattern)
  // We'll give all wheels the same positive delta and check body velocity
  const int64_t DELTA = PPR / 4; // quarter turn
  ticks = {-DELTA, -DELTA, DELTA, DELTA};
  kin.updateEncoders(ticks, DT);

  const WheelSpeeds ws = kin.currentWheelSpeeds();
  const BodyVelocity bv = kin.forwardKinematics();

  print_ws("  ws  :", ws);
  print_bv("  bv  :", bv);

  // vy and wz should be ~0 for symmetric forward motion
  assert(near(bv.vy, 0.0, 1e-6));
  assert(near(bv.wz, 0.0, 1e-6));
  assert(bv.vx > 0.0);
  std::cout << "  vx > 0 (forward) — PASS\n\n";
}

// ─────────────────────────────────────────────────────────────────────────────
int main()
{
  std::cout << "NexusKinematics test suite\n"
            << "══════════════════════════════════════════════════════\n\n";

  test_wheel_rpm_conversion();
  test_forward_kinematics();
  test_inverse_kinematics_wheel_speeds();
  test_encoder_integration();

  std::cout << "All tests passed ✓\n";
  return 0;
}
