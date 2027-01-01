#include "ssos_svc/dynamics.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>

using ssos_svc::Dynamics;
using ssos_svc::Mat3;
using ssos_svc::Vec3;

namespace {
constexpr Mat3 A{{{.5, 0, 0}, {0, 18.5, 0}, {0, 0, 18.5}}};
constexpr Mat3 B{{{6.5, 3, 0}, {3, 6.5, 0}, {0, 0, 12.5}}};
constexpr Mat3 half{{{2./3, 1.5, 0}, {1.5, 18.5, 0}, {0, 0, 56./3}}};
constexpr Vec3 pulse{1, 0, 0};

double error(Vec3 a, Vec3 b) {
  return std::hypot(a[0]-b[0], a[1]-b[1], a[2]-b[2]);
}

// Independent ray/box slab intersection. Shrink or expand the Y/Z slabs
// by a cell half-width to bound the shadow of every point in that cell.
bool blocked(Vec3 sun, double y, double z, double margin) {
  double lo = -2 / sun[0], hi = -3 / sun[0];
  for (int i : {1, 2}) {
    const double offset = i == 1 ? y - .5 : z;
    const double a = (-.5 - margin - offset) / sun[i];
    const double b = (.5 + margin - offset) / sun[i];
    lo = std::max(lo, std::min(a, b));
    hi = std::min(hi, std::max(a, b));
  }
  return lo <= hi;
}

void check_shadow() {
  Dynamics a(A, {-3, 0, 0}), b(B, {0, 3, 0}), h(half, {-3, .5, 0});
  assert(a.sample(0, true).visible_fraction == 0);
  assert(b.sample(0, true).visible_fraction == 1);
  assert(h.sample(0, true).visible_fraction == .5);
  assert(h.sample(0, true).irradiance_w_m2 == 500);
  assert(h.sample(4000, true).visible_fraction == .5);
  assert(h.sample(4000, true).irradiance_w_m2 == 0);
  assert(h.sample(4000, false).irradiance_w_m2 == 500);
  for (int i = 0; i < 100; ++i) h.advance(.01, {.3, -3, 4});
  const auto oblique = h.sample(1, false);
  assert(oblique.sun_body[0] < 0 && std::abs(oblique.sun_body[1]) > .01 &&
         std::abs(oblique.sun_body[2]) > .01);
  constexpr int n = 2048;
  int certain = 0, possible = 0;
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      const double y = (i+.5)/n - .5, z = (j+.5)/n - .5;
      certain += blocked(oblique.sun_body, y, z, -.5/n);
      possible += blocked(oblique.sun_body, y, z, .5/n);
    }
  }
  const double shadow = (1 - oblique.visible_fraction)*n*n;
  assert(certain <= shadow && shadow <= possible);
  assert(possible - certain <= .001*n*n);
  // Rotating about Z moves the shadow edge by 2*tan(angle) on the receiver.
  for (int k = 0; k < 100; ++k) a.advance(.01, {0, 0, 3.7});
  const auto s = a.sample(1, false);
  assert(error(s.sun_body, {-std::cos(.1), std::sin(.1), 0}) < 1e-9);
  assert(std::abs(s.visible_fraction - 2*std::tan(.1)) < 1e-9);
  for (int k = 0; k < 800; ++k) a.advance(.01, {});
  assert(a.sample(9, false).irradiance_w_m2 == 0);
}

double check_orbit(int scale) {
  Dynamics a(A, {-3, 0, 0}), b(B, {0, 3, 0});
  assert(a.inertia() == A && b.inertia() == B);
  assert(error(a.acceleration(pulse), {2, 0, 0}) < 1e-9);
  assert(error(b.acceleration(pulse), {26./133, -12./133, 0}) < 1e-9);
  const auto start = b.sample(0, true);
  assert(error(start.r_eci_m, {0, 7000000, 0}) < 1e-9);
  assert(error(start.v_eci_m_s, {-7546.053290107542, 0, 0}) < 1e-9);
  double energy = 0;
  Vec3 initial_h{};
  for (int i = 0; i < 58286*scale; ++i) {
    const Vec3 torque = i < scale ? pulse : Vec3{};
    a.advance(.1/scale, torque);
    b.advance(.1/scale, torque);
    if ((i+1)%scale != 0) continue;
    const int k = (i+1)/scale;
    const double t = .1*k;
    const auto p = a.sample(t, true), s = b.sample(t, true);
    assert(s.earth_eclipse == (33083 <= k && k <= 54345));
    assert(s.r_eci_m == p.r_eci_m && s.v_eci_m_s == p.v_eci_m_s);
    assert(std::abs(error(s.r_eci_m, {}) - 7000000) < 1e-7);
    assert(p.irradiance_w_m2 == 0);
    const auto q = p.q_eci_from_body_xyzw;
    const double angle = .2*t - .01;
    assert(std::abs(q[0] - std::sin(angle/2)) < 1e-6);
    assert(std::abs(q[3] - std::cos(angle/2)) < 1e-6);
    const auto [x, y, z] = s.omega_body_rad_s;
    const double e = .5*(6.5*(x*x + y*y) + 6*x*y + 12.5*z*z);
    const auto [u, v, w, r] = s.q_eci_from_body_xyzw;
    const double a1 = 6.5*x+3*y, a2 = 3*x+6.5*y, a3 = 12.5*z;
    const Vec3 h{
      (1-2*v*v-2*w*w)*a1 + 2*(u*v-r*w)*a2 + 2*(u*w+r*v)*a3,
      2*(u*v+r*w)*a1 + (1-2*u*u-2*w*w)*a2 + 2*(v*w-r*u)*a3,
      2*(u*w-r*v)*a1 + 2*(v*w+r*u)*a2 + (1-2*u*u-2*v*v)*a3};
    if (k == 1) {
      energy = e;
      initial_h = h;
    }
    assert(error(h, initial_h) < 1e-6*error(initial_h, {}));
    assert(std::abs(e/energy - 1) < 1e-6);
  }
  // Independent matrix ODE dR/dt=R[omega]x with DOP853, rtol 1e-13,
  // atol 1e-15, restarted at t=0.1. The Sun is minus the first row.
  const auto last = b.sample(5828.6, true);
  assert(error(last.sun_body, {-.9988298890471948, .00137718639216435,
                               .04834207384465233}) < 1e-5);
  // Relative rotation from the Frobenius norm of the matrix difference.
  const auto [u, v, w, r] = last.q_eci_from_body_xyzw;
  const double row1 = error(last.sun_body,
      {-.9988298890471948, .00137718639216435, .04834207384465233});
  const double row2 = error({2*(u*v+r*w), 1-2*u*u-2*w*w, 2*(v*w-r*u)},
      {.03955650117309610, -.5518188522976047, .8330253522334802});
  const double row3 = error({2*(u*w-r*v), 2*(v*w+r*u), 1-2*u*u-2*v*v},
      {-.02782329888608419, -.8339628634456189, -.5511186863394293});
  assert(2*std::asin(std::hypot(row1, row2, row3)/std::sqrt(8.)) < 1e-5);
  const double err = error(last.omega_body_rad_s,
      {.019539472560992616, -.00904133446398456, -.00038739995676966});
  assert(err < 1e-7);
  return err;
}
}  // namespace

int main() {
  check_shadow();
  const double coarse = check_orbit(1), fine = check_orbit(2);
  assert(fine < coarse);
  std::cout << "Terminal body-rate error (rad/s) at 0.1/0.05 s: "
            << coarse << " / " << fine << '\n';
  try {
    Dynamics invalid(Mat3{}, {-3, 0, 0});
    return 1;
  } catch (const std::invalid_argument&) {}
}
