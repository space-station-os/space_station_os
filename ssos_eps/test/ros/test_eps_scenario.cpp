#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "space_station_interfaces/msg/system_state.hpp"
#include "ssos_core/system_manager.hpp"
#include "ssos_sim/simulation_controller.hpp"

#include "ssos_eps/nodes/eps_node.hpp"

// End-to-end: system_manager + simulation_controller running a scenario file
// + eps_node, all in one process. The scenario injects an EPS fault through
// the simulation path; system_manager must go NOMINAL -> DEGRADED -> RECOVERY
// -> NOMINAL once the fault's duration runs out.

using namespace std::chrono_literals;
using diagnostic_msgs::msg::DiagnosticArray;
using lifecycle_msgs::msg::State;
using space_station_interfaces::msg::FaultEvent;
using space_station_interfaces::msg::SystemState;

class EpsScenarioTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void start(const std::string & scenario)
  {
    manager_ = std::make_shared<ssos_core::SystemManager>(
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("recovery_hold_s", 1.0),
        rclcpp::Parameter("eval_period_s", 0.2)}));
    sim_ = std::make_shared<ssos_sim::SimulationController>(
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("scenario_file",
        std::string(SSOS_EPS_TEST_SCENARIOS) + "/" + scenario)}));
    eps_ = std::make_shared<ssos_eps::nodes::EpsNode>(
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("use_sim_time", true),
        rclcpp::Parameter("step_rate_hz", 20.0)}));
    probe_ = std::make_shared<rclcpp::Node>("scenario_probe");
    state_sub_ = probe_->create_subscription<SystemState>(
      "/ssos/system_state", 10, [this](SystemState::SharedPtr m) {states_.push_back(m->state);});
    fault_sub_ = probe_->create_subscription<FaultEvent>(
      "/ssos/fault_event", 10, [this](FaultEvent::SharedPtr m) {faults_.push_back(*m);});
    diag_sub_ = probe_->create_subscription<DiagnosticArray>(
      "/ssos/eps/diagnostics", 10, [this](DiagnosticArray::SharedPtr m) {diag_ = *m;});

    executor_.add_node(manager_->get_node_base_interface());
    executor_.add_node(sim_->get_node_base_interface());
    executor_.add_node(eps_->get_node_base_interface());
    executor_.add_node(probe_);

    ASSERT_EQ(manager_->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(manager_->activate().id(), State::PRIMARY_STATE_ACTIVE);
    ASSERT_EQ(eps_->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(eps_->activate().id(), State::PRIMARY_STATE_ACTIVE);
    ASSERT_EQ(sim_->configure().id(), State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(sim_->activate().id(), State::PRIMARY_STATE_ACTIVE);
  }

  void TearDown() override
  {
    if (manager_) {
      executor_.remove_node(probe_);
      executor_.remove_node(eps_->get_node_base_interface());
      executor_.remove_node(sim_->get_node_base_interface());
      executor_.remove_node(manager_->get_node_base_interface());
    }
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end && rclcpp::ok()) {
      executor_.spin_some();
      std::this_thread::sleep_for(5ms);
    }
  }

  bool spin_until(const std::function<bool()> & done, std::chrono::milliseconds timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end && rclcpp::ok()) {
      if (done()) {
        return true;
      }
      spin_for(10ms);
    }
    return done();
  }

  // Latest value of a key in one of EPS's diagnostic statuses.
  std::string diag_value(const std::string & status, const std::string & key) const
  {
    for (const auto & s : diag_.status) {
      if (s.name != status) {
        continue;
      }
      for (const auto & kv : s.values) {
        if (kv.key == key) {
          return kv.value;
        }
      }
    }
    return "<missing>";
  }

  // True if the states appear in this order (not necessarily adjacent).
  bool saw_in_order(const std::vector<uint8_t> & expected) const
  {
    auto it = states_.begin();
    for (auto s : expected) {
      it = std::find(it, states_.end(), s);
      if (it == states_.end()) {
        return false;
      }
      ++it;
    }
    return true;
  }

  bool saw_fault(const std::string & type, const std::string & description_prefix) const
  {
    return std::any_of(faults_.begin(), faults_.end(), [&](const FaultEvent & f) {
        return f.subsystem_name == "eps" && f.fault_type == type &&
               f.description.rfind(description_prefix, 0) == 0;
      });
  }

  std::shared_ptr<ssos_core::SystemManager> manager_;
  std::shared_ptr<ssos_sim::SimulationController> sim_;
  std::shared_ptr<ssos_eps::nodes::EpsNode> eps_;
  rclcpp::Node::SharedPtr probe_;
  rclcpp::Subscription<SystemState>::SharedPtr state_sub_;
  rclcpp::Subscription<FaultEvent>::SharedPtr fault_sub_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr diag_sub_;
  DiagnosticArray diag_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::vector<uint8_t> states_;
  std::vector<FaultEvent> faults_;
};

TEST_F(EpsScenarioTest, BcduFaultDegradesAndRecovers)
{
  start("e2e_bcdu_fault.yaml");

  // Sim runs 20x: the fault starts at T+30 s (~1.5 s wall) for 20 s (~1 s).
  spin_for(1300ms);
  EXPECT_EQ(manager_->get_current_state(), SystemState::NOMINAL);

  spin_for(700ms);
  EXPECT_EQ(manager_->get_current_state(), SystemState::DEGRADED);
  EXPECT_TRUE(eps_->last_state().bcdu_fault);
  EXPECT_EQ(eps_->last_state().channels[5].mode, ssos_eps::bcdu::BcduMode::FAULT);
  // The injection from the sim, and EPS's own detection of it.
  EXPECT_TRUE(saw_fault("bcdu_fault", "Scheduled fault: bcdu_channel_5"));
  EXPECT_TRUE(saw_fault("bcdu_fault", "A BCDU has isolated"));

  // Fault expires at ~2.5 s wall, then a 1 s healthy hold.
  spin_for(2500ms);
  EXPECT_FALSE(eps_->last_state().bcdu_fault);
  EXPECT_EQ(manager_->get_current_state(), SystemState::NOMINAL);
  EXPECT_TRUE(saw_in_order({SystemState::NOMINAL, SystemState::DEGRADED,
      SystemState::RECOVERY, SystemState::NOMINAL}));
}

TEST_F(EpsScenarioTest, LoadSpikeShedsLoadsAndRecovers)
{
  start("e2e_load_spike.yaml");

  spin_for(2000ms);
  EXPECT_TRUE(eps_->last_state().load_shed);
  EXPECT_GT(eps_->last_state().load_demand_w, 59000.0);
  EXPECT_EQ(manager_->get_current_state(), SystemState::DEGRADED);

  spin_for(2500ms);
  EXPECT_FALSE(eps_->last_state().load_shed);
  EXPECT_NEAR(eps_->last_state().load_demand_w, 30000.0, 1.0);
  EXPECT_EQ(manager_->get_current_state(), SystemState::NOMINAL);
  EXPECT_TRUE(saw_in_order({SystemState::DEGRADED, SystemState::RECOVERY,
      SystemState::NOMINAL}));
}

TEST_F(EpsScenarioTest, ChannelLossStaysReportedUntilTheFeederCloses)
{
  start("e2e_channel_loss.yaml");
  ASSERT_TRUE(spin_until([this] {
      return manager_->get_current_state() == SystemState::NOMINAL;
    }, 1900ms));

  // One channel out: every load is still supplied, but the open feeder is
  // reported by EPS itself and the station is DEGRADED.
  ASSERT_TRUE(spin_until([this] {
      return manager_->get_current_state() == SystemState::DEGRADED;
    }, 5s));
  ASSERT_TRUE(spin_until([this] {
      return diag_value("eps", "active_faults") == "mbsu_feeder_open";
    }, 1s));
  EXPECT_EQ(diag_value("eps", "loads_fully_supplied"), "true");
  EXPECT_EQ(diag_value("eps/mbsu", "open_feeders"), "0");
  EXPECT_TRUE(spin_until([this] {
      return saw_fault("mbsu_feeder_open", "A channel's feeder");
    }, 1s));
  EXPECT_FALSE(saw_fault("mbsu_redundancy_lost", ""));
  EXPECT_FALSE(eps_->last_state().healthy);

  // It outlasts the 1 s recovery hold without being cleared.
  states_.clear();
  spin_for(2000ms);
  ASSERT_FALSE(eps_->last_state().redundancy_lost);
  EXPECT_EQ(manager_->get_current_state(), SystemState::DEGRADED);
  EXPECT_FALSE(saw_in_order({SystemState::RECOVERY}));

  // Second channel out: redundancy loss is reported as its own condition.
  ASSERT_TRUE(spin_until([this] {
      return diag_value("eps", "active_faults") == "mbsu_redundancy_lost,mbsu_feeder_open";
    }, 5s));
  EXPECT_EQ(diag_value("eps", "loads_fully_supplied"), "true");
  EXPECT_EQ(diag_value("eps/mbsu", "open_feeders"), "0,1");
  EXPECT_TRUE(spin_until([this] {
      return saw_fault("mbsu_redundancy_lost", "An MBSU is running");
    }, 1s));

  // Redundancy is back, but channel 0 is still out: no recovery yet.
  ASSERT_TRUE(spin_until([this] {
      return diag_value("eps", "active_faults") == "mbsu_feeder_open";
    }, 5s));
  spin_for(1500ms);
  EXPECT_TRUE(eps_->last_state().feeder_open);
  EXPECT_EQ(manager_->get_current_state(), SystemState::DEGRADED);
  EXPECT_FALSE(saw_in_order({SystemState::RECOVERY}));
  EXPECT_FALSE(saw_fault("load_unserved", ""));

  // Only closing the last feeder lets the station recover.
  EXPECT_TRUE(spin_until([this] {
      return saw_in_order({SystemState::RECOVERY, SystemState::NOMINAL});
    }, 8s));
  EXPECT_EQ(manager_->get_current_state(), SystemState::NOMINAL);
  EXPECT_FALSE(eps_->last_state().feeder_open);
  EXPECT_EQ(diag_value("eps", "active_faults"), "none");
}
