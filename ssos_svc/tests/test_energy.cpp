#include "ssos_svc/energy.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace
{
using ssos_svc::Energy;
using ssos_svc::EnergyInterval;

void check(bool ok, const char * reason)
{
  if (!ok) {
    throw std::runtime_error(reason);
  }
}

// Integrate the cell voltage using the midpoint of each linear SOC segment.
double reference_energy(double soc)
{
  static const auto p = ssos_eps::system::default_eps_parameters().battery;
  double integral = 0.0;
  for (size_t i = 1; i < p.soc_points.size(); ++i) {
    const double left = p.soc_points[i - 1];
    const double width = p.soc_points[i] - left;
    const double span = std::clamp(soc - left, 0.0, width);
    const double slope = (p.cell_ocv_v[i] - p.cell_ocv_v[i - 1]) / width;
    integral += span * (p.cell_ocv_v[i - 1] + slope * span / 2);
  }
  return integral * p.n_series_cells * p.capacity_ah * p.state_of_health * 3600;
}

struct Budget
{
  double electrical = 0.0, thermal = 0.0;

  void add(const EnergyInterval & r)
  {
    check(std::abs(r.demand_w - r.served_w - r.unserved_w) < 1e-8, "Demand balance");
    check(std::abs(r.electrical_residual_j) <= 1e-6, "Electrical balance");
    check(std::abs(r.thermal_residual_j) <= 1e-6, "Thermal balance");
    electrical += std::abs(r.electrical_residual_j);
    thermal += std::abs(r.thermal_residual_j);
    check(electrical <= 1e-3 && thermal <= 1e-3, "Integrated balance");
  }
};

void check_t4(bool overload, double flux)
{
  Energy model(overload ? "T4-E" : "T4-I");
  Budget budget;
  for (int k = 0; k < 100; ++k) {
    const auto r = model.step(0.1, flux, false);
    budget.add(r);
    check(r.pv_potential_w == flux / 5 && r.pv_extracted_w == flux / 5, "Generation");
    check(r.heat_input_w == 0.6 * flux && r.heat_rejected_w == 0, "Panel heating");
    check(r.shed == overload, "Load shedding");
    if (overload) {
      check(r.demand_w == 6251 && r.served_w == 0 && r.unserved_w == 6251, "Overload");
      check(model.state().soc > 0.89, "High SOC");
    } else {
      check(r.served_w == flux / 5 && r.unserved_w == 0, "Ideal sink");
    }
  }
  const auto s = model.state();
  check(std::abs(s.temperature_k - 293.15 - flux / 1000) <= 1e-8, "T4 temperature");
  check(std::abs(s.unserved_energy_j - (overload ? 62510 : 0)) <= 1e-6, "Unserved energy");
}

void check_t6()
{
  Energy base("T6"), fine("T6");
  Budget coarse_budget, fine_budget;
  const double rise = 60 * (1 - std::exp(-1.0));
  for (int k = 0; k < 58286; ++k) {
    const bool eclipse = k >= 6000 && k < 12000;
    const double flux = k < 6000 ? 1000 : eclipse ? 0 : 500 + 500 * std::cos(k * 0.001);
    const auto r = base.step(0.1, flux, eclipse);
    coarse_budget.add(r);
    check(!r.shed && std::abs(r.served_w - 100) < 1e-8, "Critical service");
    for (int j = 0; j < 2; ++j) {
      const auto half = fine.step(0.05, flux, eclipse);
      fine_budget.add(half);
      check(half.shed == r.shed, "Shedding replay");
    }
    const auto a = base.state(), b = fine.state();
    check(std::abs(a.temperature_k - b.temperature_k) <= 1e-7, "Temperature replay");
    check(std::abs(a.soc - b.soc) <= 1e-6, "SOC replay");
    check(std::abs(a.unserved_energy_j - b.unserved_energy_j) <= 1e-3, "Energy replay");
    check(std::abs(a.stored_energy_j - reference_energy(a.soc)) <= 1e-4, "Stored energy");
    check(a.temperature_k >= 293.15 && a.temperature_k <= 353.15, "Temperature bounds");
    if (k == 5999 || k == 11999) {
      const double expected = k == 5999 ? rise : rise * std::exp(-1.0);
      check(std::abs(a.temperature_k - 293.15 - expected) <= 1e-7, "Thermal response");
    }
  }
  std::cout << "T6 synthetic forcing, 58286 steps, absolute residual sums [J]: "
            << coarse_budget.electrical << " electrical, " << coarse_budget.thermal << " thermal\n";
}
}  // namespace

int main()
{
  for (double flux : {0., 500., 1000.}) {
    check_t4(false, flux);
    check_t4(true, flux);
  }
  check_t6();
  Energy model("T6");
  for (double flux : {-1., 1001., std::numeric_limits<double>::quiet_NaN(), 100.}) {
    try {
      model.step(0.1, flux, flux == 100.);
      throw std::runtime_error("Accepted invalid irradiance");
    } catch (const std::invalid_argument &) {
    }
  }
  std::cout << "Energy tests passed\n";
}
