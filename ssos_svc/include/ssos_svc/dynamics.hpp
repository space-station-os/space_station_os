#pragma once

#include <array>

namespace ssos_svc {

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<Vec3, 3>;

struct DynamicsSample {
  std::array<double, 4> q_eci_from_body_xyzw;
  Vec3 omega_body_rad_s;
  Vec3 r_eci_m;
  Vec3 v_eci_m_s;
  Vec3 sun_body;
  bool earth_eclipse;
  double visible_fraction;
  double irradiance_w_m2;
};

// G0 unit cubes, fixed orbit and center.-X receiver. Time selects the orbit
// phase only. The caller advances the rigid body explicitly between samples.
class Dynamics {
 public:
  Dynamics(Mat3 inertia, Vec3 moving_center);
  DynamicsSample sample(double t, bool eclipse_enabled) const;
  void advance(double dt, Vec3 torque);
  Vec3 acceleration(Vec3 torque) const;
  const Mat3& inertia() const { return inertia_; }

 private:
  using State = std::array<double, 7>;  // quaternion xyzw, body rates
  State derivative(const State& state, Vec3 torque) const;

  Mat3 inertia_;
  Mat3 lower_{};
  Vec3 center_;
  State state_{0, 0, 0, 1, 0, 0, 0};
};

}  // namespace ssos_svc
