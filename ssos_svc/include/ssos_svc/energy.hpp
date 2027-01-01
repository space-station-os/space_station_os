#ifndef SSOS_SVC__ENERGY_HPP_
#define SSOS_SVC__ENERGY_HPP_

#include <optional>
#include <string>

#include "ssos_eps/system/eps_system.hpp"

namespace ssos_svc
{

struct EnergyState
{
  double temperature_k = 293.15;
  double soc = 0.0;
  double stored_energy_j = 0.0;
  double unserved_energy_j = 0.0;
};

struct EnergyInterval
{
  double pv_potential_w, pv_extracted_w, bus_available_w;
  double demand_w, served_w, unserved_w;
  bool shed;
  double battery_charge_w, battery_discharge_w;
  double ssu_loss_w, bcdu_loss_w, ddcu_loss_w, shunted_w;
  double absorbed_w, heat_input_w, heat_rejected_w;
  double electrical_residual_j, thermal_residual_j;
};

// One instance per case. Battery and bus fields are inapplicable for T4-I.
class Energy
{
public:
  explicit Energy(std::string profile);
  EnergyState state() const {return state_;}
  EnergyInterval step(double dt, double flux, bool earth_eclipse);

private:
  std::optional<ssos_eps::system::EpsSystem> eps_;
  EnergyState state_;
  bool heat_sink_;
};

}  // namespace ssos_svc

#endif  // SSOS_SVC__ENERGY_HPP_
