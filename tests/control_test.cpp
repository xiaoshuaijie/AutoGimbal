// SPDX-License-Identifier: Apache-2.0
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>

#include "../AutoGimbalGuard.hpp"
#include "../AutoGimbalKinematics.hpp"
#include "../AutoGimbalMbc.hpp"

using Model = AutoGimbalMbc;
using K = AutoGimbalKinematics;

static void CheckGuard()
{
  AutoGimbalGuard guard;
  auto allow = [&](bool active, uint64_t age)
  { return guard.Allow(active, age, 0, 1000, true, 0, 0); };
  assert(!allow(true, UINT64_MAX));
  assert(guard.GetFault() == AutoGimbalGuard::Fault::NONE);
  assert(allow(true, 0));
  assert(!allow(true, 50001));
  assert(!allow(true, 0));
  assert(!allow(false, 0));
  assert(allow(true, 0));
  assert(!guard.CheckOutput(0, std::numeric_limits<float>::quiet_NaN()));
  assert(!allow(true, 0));
}

static void CheckPid()
{
  LibXR::PID<float> pid(LibXR::PID<float>::Param{.i = 1.0f, .i_limit = 1.0f});
  for (float sign : {-1.0f, 1.0f})
  {
    pid.SetIntegralError(sign);
    const float output = K::CalculateYawRate(pid, -sign, sign, 0, 0.001f, -4 * sign);
    assert(pid.GetIntegralError() == 0);
    assert(K::ComputeEffectiveTorque(output, 1, 25) ==
           -sign * K::LEGACY_GM6020_TORQUE_LIMIT);
    assert(K::ComputeEffectiveTorque(output, 1, 76) == 0);
  }
}

static void CheckEulerRates()
{
  // A pure yaw rotation on a rolled frame must not feed the pitch controller.
  constexpr float PI = std::numbers::pi_v<float>;
  const auto rates = K::ComputeEulerRates(PI / 6, PI / 3, 0.5f, std::sqrt(0.75f));
  assert(std::abs(rates.pitch) < 1e-6f);
  assert(std::abs(rates.yaw - 2) < 1e-6f);
}

static void CheckSelection(bool pitch, bool yaw)
{
  Model::Param p{};
  p.enable_pit = pitch;
  p.enable_yaw = yaw;
  p.fric_eps = 0.1f;
  p.pit_kd = p.yaw_kd = 10;
  p.pit_wo = p.yaw_wo = 20;
  p.pit_wmax = p.yaw_wmax = 5;
  p.pit_torque_max = p.yaw_torque_max = 3;
  assert(Model::Valid(p) == (!pitch && !yaw));
  if (pitch) p.j_pit = 0.02f;
  if (yaw) p.j_yaw0 = 0.03f;
  assert(Model::Valid(p));
  Model m(p);
  m.Reset(0, 0);
  float pit = -0.25f, heading = 0.75f;
  const auto step = [&]()
  {
    m.Step(0.001f, 0, 0, 0, 0, 0, 0, 0, {1, 0, -1, 0}, 0, pit, heading);
    // Simulate two unavailable motors. The next ESO prediction must use zero.
    m.Applied(0, 0);
  };
  for (int i = 0; i < 20; ++i)
  {
    step();
    assert(std::abs(pit - (pitch ? 0.2f : -0.25f)) < 1e-6f);
    assert(std::abs(heading - (yaw ? -0.3f : 0.75f)) < 1e-6f);
    assert(m.GetTerms().eso_pit == 0 && m.GetTerms().eso_yaw == 0);
  }
  m.Step(0.001f, 0, 0, 0, 1, -1, 0, 0, {}, 0, pit, heading);
  assert((m.GetTerms().eso_pit < 0) == pitch);
  assert((m.GetTerms().eso_yaw > 0) == yaw);
  if (!pitch) assert(pit == -0.25f);
  if (!yaw) assert(heading == 0.75f);
}

int main()
{
  CheckGuard();
  CheckPid();
  CheckEulerRates();
  for (bool pitch : {false, true})
    for (bool yaw : {false, true}) CheckSelection(pitch, yaw);
}
