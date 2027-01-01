#include "ssos_svc/dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace ssos_svc {
namespace {

struct Point {
  double y, z;
};

// Intersect a convex polygon with a*y + b*z <= c.
void clip(std::vector<Point>& polygon, double a, double b, double c) {
  if (polygon.empty()) return;
  std::vector<Point> result;
  auto distance = [&](Point p) { return a * p.y + b * p.z - c; };
  Point p = polygon.back();
  for (Point q : polygon) {
    const double d = distance(p), e = distance(q);
    if ((d > 0) != (e > 0)) {
      const double f = d / (d - e);
      result.push_back({p.y + f * (q.y - p.y), p.z + f * (q.z - p.z)});
    }
    if (e <= 0) result.push_back(q);
    p = q;
  }
  polygon.swap(result);
}

double visibility(Vec3 center, Vec3 sun) {
  const double x = -sun[0], y = sun[1], z = sun[2];
  if (x <= 0) return 0;
  // The right cube and the relocated B cube never extend beyond x = -0.5.
  if (center[0] >= 0) return 1;
  // The projected blocker is a unit square swept along (-y,-z)/x over
  // the depth of the cube. Clip against the three pairs of parallel edges.
  std::vector<Point> poly{{-.5, -.5}, {.5, -.5}, {.5, .5}, {-.5, .5}};
  const double depth = -.5 - center[0];
  for (double sign : {-1., 1.}) {
    clip(poly, sign*x, 0, .5*(x + std::abs(y)) + sign*(x*center[1] - depth*y));
    clip(poly, 0, sign*x, .5*(x + std::abs(z)) + sign*(x*center[2] - depth*z));
    clip(poly, sign*z, -sign*y,
         .5*(std::abs(y) + std::abs(z)) + sign*(z*center[1] - y*center[2]));
  }
  double twice_area = 0;
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const auto p = poly[i], q = poly[(i + 1) % poly.size()];
    twice_area += p.y*q.z - p.z*q.y;
  }
  return std::clamp(1 - .5*twice_area, 0., 1.);
}

}  // namespace

Dynamics::Dynamics(Mat3 inertia, Vec3 moving_center)
    : inertia_(inertia), center_(moving_center) {
  if (center_ != Vec3{-3, 0, 0} && center_ != Vec3{0, 3, 0} &&
      center_ != Vec3{-3, .5, 0})
    throw std::invalid_argument("Unsupported moving cube position");
  // Cholesky factorization for the constant body-frame COM inertia.
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j <= i; ++j) {
      double d = inertia[i][j];
      if (!std::isfinite(d) || d != inertia[j][i])
        throw std::invalid_argument("Expected finite symmetric inertia");
      for (int k = 0; k < j; ++k) d -= lower_[i][k]*lower_[j][k];
      if (i == j && !(d > 0))
        throw std::invalid_argument("Expected positive definite inertia");
      lower_[i][j] = i == j ? std::sqrt(d) : d/lower_[j][j];
    }
  }
}

Dynamics::State Dynamics::derivative(const State& state, Vec3 torque) const {
  const auto [x, y, z, w, a, b, c] = state;
  const Vec3 omega{a, b, c};
  Vec3 h{};
  for (int i = 0; i < 3; ++i)
    h[i] = std::inner_product(omega.begin(), omega.end(), inertia_[i].begin(), 0.);
  // Solve L L^T alpha = torque - omega cross (I omega).
  Vec3 v{torque[0] - b*h[2] + c*h[1], torque[1] - c*h[0] + a*h[2],
         torque[2] - a*h[1] + b*h[0]};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < i; ++j) v[i] -= lower_[i][j]*v[j];
    v[i] /= lower_[i][i];
  }
  for (int i = 2; i >= 0; --i) {
    for (int j = i+1; j < 3; ++j) v[i] -= lower_[j][i]*v[j];
    v[i] /= lower_[i][i];
  }
  return {.5*(w*a + y*c - z*b), .5*(w*b + z*a - x*c),
          .5*(w*c + x*b - y*a), -.5*(x*a + y*b + z*c), v[0], v[1], v[2]};
}

Vec3 Dynamics::acceleration(Vec3 torque) const {
  const auto d = derivative(state_, torque);
  return {d[4], d[5], d[6]};
}

void Dynamics::advance(double dt, Vec3 torque) {
  if (!std::isfinite(dt) || dt <= 0)
    throw std::invalid_argument("Invalid integration step");
  auto stage = [&](const State& slope, double h) {
    State s = state_;
    for (std::size_t i = 0; i < s.size(); ++i) s[i] += h*slope[i];
    return derivative(s, torque);
  };
  const auto a = derivative(state_, torque);
  const auto b = stage(a, dt/2);
  const auto c = stage(b, dt/2);
  const auto d = stage(c, dt);
  State next = state_;
  for (std::size_t i = 0; i < next.size(); ++i) {
    next[i] += dt*(a[i] + 2*b[i] + 2*c[i] + d[i])/6;
    if (!std::isfinite(next[i])) throw std::domain_error("Invalid rigid body state");
  }
  const double norm = std::sqrt(std::inner_product(
      next.begin(), next.begin()+4, next.begin(), 0.));
  if (!(norm > 0 && std::isfinite(norm))) throw std::domain_error("Invalid attitude");
  for (int i = 0; i < 4; ++i) next[i] /= norm;
  state_ = next;
}

DynamicsSample Dynamics::sample(double t, bool eclipse_enabled) const {
  if (!std::isfinite(t) || t < 0) throw std::invalid_argument("Invalid orbit time");
  constexpr double radius = 7000000, mu = 3.986004418e14, earth = 6378140;
  const double speed = std::sqrt(mu/radius), phase = (speed/radius)*t;
  const double s = std::sin(phase), c = std::cos(phase);
  const Vec3 r{-radius*s, radius*c, 0}, v{-speed*c, -speed*s, 0};
  const bool eclipse = eclipse_enabled && r[0] > 0 && std::abs(r[1]) < earth;
  const auto [x, y, z, w, a, b, g] = state_;
  // R^T times the inertial Sun direction (-1, 0, 0).
  const Vec3 sun{2*(y*y + z*z)-1, 2*(w*z - x*y), -2*(x*z + w*y)};
  const double f = visibility(center_, sun);
  return {{x,y,z,w}, {a,b,g}, r, v, sun, eclipse, f,
          eclipse ? 0. : 1000*std::max(0., -sun[0])*f};
}

}  // namespace ssos_svc
