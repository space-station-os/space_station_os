#include "ssos_svc/energy.hpp"

#include <cmath>
#include <stdexcept>

namespace ssos_svc
{
namespace
{
constexpr double kEfficiency = 0.2;
constexpr double kCapacity = 6000.0;  // J/K
constexpr double kConductance = 10.0;  // W/K
constexpr double kBath = 293.15;  // K
}  // namespace

Energy::Energy(std::string profile)
: heat_sink_(profile == "T6")
{
  if (profile == "T4-I") {
    return;
  }
  if (!heat_sink_ && profile != "T4-E") {
    throw std::invalid_argument("Unknown energy profile: " + profile);
  }

  auto p = ssos_eps::system::default_eps_parameters();
  p.n_channels = p.orus_per_channel = p.n_mbsu = 1;
  p.channel_mbsu = {0};
  p.ddcu_mbsu = {0};
  // Baseline registration allows the overloaded T4-E demand to reach shedding.
  p.baseline_loads = {{"svc_critical", heat_sink_ ? 100.0 : 6251.0, 0, 0}};
  p.battery.initial_soc = heat_sink_ ? 0.80 : 0.90;
  auto & array = p.solar.array;
  array.area_m2 = 1.0;
  array.cell_efficiency = kEfficiency;
  array.degradation_factor = 1.0;
  array.sunrise_ramp_s = 0.0;
  array.derate_with_beta_cosine = false;
  array.use_fixed_beta = true;
  array.fixed_beta_deg = 0.0;

  eps_.emplace(p);
  state_.soc = eps_->state().battery_soc;
  state_.stored_energy_j = eps_->state().stored_energy_wh * 3600.0;
}

EnergyInterval Energy::step(double dt, double flux, bool earth_eclipse)
{
  if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(flux) ||
    flux < 0.0 || flux > 1000.0 || (earth_eclipse && flux != 0.0))
  {
    throw std::invalid_argument("Invalid step or inconsistent face irradiance");
  }

  EnergyInterval r{};
  r.pv_potential_w = kEfficiency * flux;
  if (eps_) {
    const auto & s = eps_->step(dt, {flux, earth_eclipse});
    r.pv_extracted_w = s.generation_w;
    r.bus_available_w = s.available_power_w;
    r.demand_w = s.load_demand_w;
    r.served_w = s.load_served_w;
    r.unserved_w = s.unserved_load_w;
    r.shed = s.loads.at(0).shed;
    r.battery_charge_w = s.battery_charge_w;
    r.battery_discharge_w = s.battery_discharge_w;
    r.ssu_loss_w = r.pv_extracted_w - r.bus_available_w;
    r.bcdu_loss_w = s.conversion_loss_w;
    r.ddcu_loss_w = s.distribution_loss_w;
    r.shunted_w = s.shunted_power_w;
    state_.soc = s.battery_soc;
    state_.stored_energy_j = s.stored_energy_wh * 3600.0;
  } else {
    r.pv_extracted_w = r.demand_w = r.served_w = r.pv_potential_w;
  }
  state_.unserved_energy_j += dt * r.unserved_w;
  r.electrical_residual_j = dt * (r.pv_extracted_w + r.battery_discharge_w -
    r.battery_charge_w - r.served_w - r.ssu_loss_w - r.bcdu_loss_w -
    r.ddcu_loss_w - r.shunted_w);

  // All electrical extraction crosses the panel boundary, including downstream losses.
  r.absorbed_w = 0.8 * flux;
  r.heat_input_w = r.absorbed_w - r.pv_extracted_w;
  const double initial = state_.temperature_k;
  if (heat_sink_) {
    const double x = kConductance * dt / kCapacity;
    const double rise = -std::expm1(-x);
    const double equilibrium = kBath + r.heat_input_w / kConductance;
    state_.temperature_k += (equilibrium - initial) * rise;
    r.heat_rejected_w = kConductance *
      (equilibrium - kBath + (initial - equilibrium) * rise / x);
  } else {
    state_.temperature_k += r.heat_input_w * dt / kCapacity;
  }
  r.thermal_residual_j = dt * (r.heat_input_w - r.heat_rejected_w) -
    kCapacity * (state_.temperature_k - initial);
  return r;
}

}  // namespace ssos_svc
