// Closed-loop simulation harness: driver -> CAN -> VCU -> CAN -> powertrain.
#pragma once
#include <functional>
#include <string>
#include <vector>

#include "vcu/plant.hpp"
#include "vcu/vcu.hpp"

namespace vcu {

struct SimContext {
    Powertrain& plant;
    Vcu& vcu;
    DriverModel& driver;
    double t;
};

struct SimEvent {
    double t;
    std::function<void(SimContext&)> action;
    bool done = false;
};

struct Scenario {
    std::string name = "nominal";
    int cycle_repeats = 8;         // repetitions of the drive pattern
    double start_delay_s = 8.0;    // wait after key-on before driving
    double soc0 = 0.60;
    bool drive = true;             // follow the drive cycle
    bool key_off_at_end = true;
    double max_time_s = -1;        // optional hard stop
    VcuConfig vcu_cfg{};
    PlantParams plant{};
    std::vector<SimEvent> events;
};

struct TraceRow {
    PlantSnapshot p;
    VcuState state;
    double target_kmh, accel, brake, torque_req, fc_req;
};

struct SimResult {
    std::vector<TraceRow> trace;           // every 0.1 s
    std::vector<std::pair<double, std::string>> transitions;
    std::vector<DtcEvent> dtcs;
    double distance_km = 0, h2_kg = 0, h2_kg_per_100km = 0;
    // H2 corrected for the change in battery energy (charge-sustaining comparison)
    double h2_corrected_kg = 0, h2_corrected_per_100km = 0, fc_avg_eff = 0;
    double soc_min = 1, soc_max = 0, soc_end = 0, soc_start = 0;
    double fc_energy_kwh = 0, regen_kwh = 0, batt_throughput_kwh = 0;
    double speed_rms_err_kmh = 0, max_fc_ramp_kw_s = 0, max_temp_c = 0;
    int fc_starts = 0;
    std::size_t frames_sent = 0, frames_rejected = 0;
    double end_time = 0;
    VcuState final_state = VcuState::OFF;
    double first_safe_state_t = -1;
    double max_abs_torque_in_safe = 0;
};

double drive_cycle_kmh(double t_in_cycle, int repeats);
double drive_cycle_length_s(int repeats);

SimResult run(Scenario sc);
void write_trace_csv(const SimResult& r, const std::string& path);

}  // namespace vcu
