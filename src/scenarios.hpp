// Scenario catalogue shared by the demo program and the test suite.
#pragma once
#include "vcu/sim.hpp"

namespace vcu {

inline Scenario nominal(EmsStrategy s = EmsStrategy::POWER_FOLLOWER) {
    Scenario sc;
    sc.name = s == EmsStrategy::POWER_FOLLOWER ? "nominal_power_follower" : "nominal_thermostat";
    sc.vcu_cfg.ems = s;
    return sc;
}

inline Scenario with_event(Scenario sc, std::string name, double t, std::function<void(SimContext&)> f) {
    sc.name = std::move(name);
    sc.events.push_back({t, std::move(f)});
    return sc;
}

inline Scenario bms_timeout() {
    auto sc = with_event(nominal(), "bms_can_timeout", 200, [](SimContext& c) { c.plant.faults.mute_bms = true; });
    sc.max_time_s = 230;
    return sc;
}
inline Scenario bms_counter_frozen() {
    auto sc = with_event(nominal(), "bms_counter_frozen", 150, [](SimContext& c) { c.plant.faults.freeze_bms_counter = true; });
    sc.max_time_s = 180;
    return sc;
}
inline Scenario precharge_failure() {
    auto sc = with_event(nominal(), "precharge_failure", 0, [](SimContext& c) { c.plant.faults.precharge_open_circuit = true; });
    sc.max_time_s = 10;
    sc.drive = false;
    return sc;
}
inline Scenario brake_override() {
    auto sc = nominal();
    sc.name = "brake_override";
    sc.max_time_s = 120;
    sc.events.push_back({100, [](SimContext& c) { c.driver.force_accel = 40; c.driver.force_brake = 30; }});
    sc.events.push_back({103, [](SimContext& c) { c.driver.force_accel = -1; c.driver.force_brake = -1; }});
    return sc;
}
inline Scenario battery_overtemp() {
    return with_event(nominal(), "battery_cooling_failure", 60, [](SimContext& c) {
        c.plant.faults.battery_cooling_failure = true;
        c.plant.faults.extra_heat_w = 3000;
    });
}
inline Scenario fc_fault() {
    auto sc = with_event(nominal(), "fuel_cell_fault", 300, [](SimContext& c) { c.plant.faults.fc_internal_fault = true; });
    return sc;
}
inline Scenario h2_low() {
    auto sc = with_event(nominal(), "hydrogen_low", 0, [](SimContext& c) { c.plant.set_h2_kg(0.30); });
    return sc;
}
inline Scenario pedal_out_of_range() {
    auto sc = with_event(nominal(), "pedal_out_of_range", 150, [](SimContext& c) { c.plant.faults.force_pedal_out_of_range = true; });
    sc.max_time_s = 170;
    return sc;
}
inline Scenario high_soc_regen() {
    Scenario sc = nominal();
    sc.name = "high_soc_regen_limit";
    sc.soc0 = 0.93;
    sc.cycle_repeats = 2;
    return sc;
}

}  // namespace vcu
