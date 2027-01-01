// Private, one-case stream for the Python recorder. All JSON keys are literals.
#include "ssos_svc/dynamics.hpp"
#include "ssos_svc/energy.hpp"

#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace ssos_svc;

template <size_t N>
void array(const std::array<double, N>& values) {
  std::cout << '[';
  for (size_t i = 0; i < N; ++i) {
    if (i) std::cout << ',';
    std::cout << values[i];
  }
  std::cout << ']';
}

void interval(const DynamicsSample& d, const EnergyInterval& e) {
  std::cout << "{\"sun_body\":";
  array(d.sun_body);
  std::cout << ",\"earth_eclipse\":" << d.earth_eclipse
            << ",\"visible_fraction\":" << d.visible_fraction
            << ",\"irradiance_w_m2\":" << d.irradiance_w_m2
            << ",\"pv_potential_w\":" << e.pv_potential_w
            << ",\"pv_extracted_w\":" << e.pv_extracted_w
            << ",\"bus_available_w\":" << e.bus_available_w
            << ",\"demand_w\":" << e.demand_w
            << ",\"served_w\":" << e.served_w
            << ",\"unserved_w\":" << e.unserved_w
            << ",\"shed\":" << e.shed
            << ",\"battery_charge_w\":" << e.battery_charge_w
            << ",\"battery_discharge_w\":" << e.battery_discharge_w
            << ",\"ssu_loss_w\":" << e.ssu_loss_w
            << ",\"bcdu_loss_w\":" << e.bcdu_loss_w
            << ",\"ddcu_loss_w\":" << e.ddcu_loss_w
            << ",\"shunted_w\":" << e.shunted_w
            << ",\"absorbed_w\":" << e.absorbed_w
            << ",\"heat_input_w\":" << e.heat_input_w
            << ",\"heat_rejected_w\":" << e.heat_rejected_w
            << ",\"electrical_residual_j\":" << e.electrical_residual_j
            << ",\"thermal_residual_j\":" << e.thermal_residual_j << '}';
}

void run(const std::string& profile) {
  Energy energy(profile);
  Mat3 inertia{};
  Vec3 moving{};
  for (auto& row : inertia) {
    for (auto& x : row) std::cin >> x;
  }
  for (auto& x : moving) std::cin >> x;
  if (!std::cin) throw std::invalid_argument("Expected a tensor and moving center");
  Dynamics body(inertia, moving);
  std::cout << std::setprecision(17) << std::boolalpha << '[';
  array(body.inertia()[0]);
  std::cout << ',';
  array(body.inertia()[1]);
  std::cout << ',';
  array(body.inertia()[2]);
  std::cout << "]\n";

  const bool dynamic = profile == "T6";
  const int count = dynamic ? 58286 : 100;
  constexpr double dt = 0.1;
  for (int k = 0; k <= count; ++k) {
    const auto d = body.sample(k / 10.0, dynamic);
    const auto s = energy.state();
    std::cout << "{\"k\":" << k << ",\"state\":{\"q_eci_from_body_xyzw\":";
    array(d.q_eci_from_body_xyzw);
    std::cout << ",\"omega_body_rad_s\":";
    array(d.omega_body_rad_s);
    std::cout << ",\"r_eci_m\":";
    array(d.r_eci_m);
    std::cout << ",\"v_eci_m_s\":";
    array(d.v_eci_m_s);
    std::cout << ",\"temperature_k\":" << s.temperature_k
              << ",\"soc\":" << s.soc << ",\"stored_energy_j\":" << s.stored_energy_j
              << ",\"unserved_energy_j\":" << s.unserved_energy_j << "},\"interval\":";
    if (k == count) {
      std::cout << "null";
    } else {
      interval(d, energy.step(dt, d.irradiance_w_m2, d.earth_eclipse));
      if (dynamic) body.advance(dt, {k == 0 ? 1.0 : 0.0, 0, 0});
    }
    std::cout << "}\n";
    if (!std::cout) throw std::runtime_error("Recorder disconnected");
  }
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 2) throw std::invalid_argument("Expected a profile ID");
    run(argv[1]);
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
