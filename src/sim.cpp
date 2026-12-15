#include "vcu/sim.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>

namespace vcu {
namespace {
// One repetition of a synthetic urban + suburban pattern: {duration s, end speed km/h}.
// Speed is interpolated linearly inside each segment. Illustrative only.
struct Seg { double dur, v_end; };
const std::vector<Seg> kPattern = {
    {10, 0},  {15, 50}, {30, 50}, {10, 0},  {10, 0},  {12, 35}, {20, 35}, {8, 0},
    {8, 0},   {25, 80}, {60, 80}, {20, 0},  {15, 0},
};
double pattern_len() { double s = 0; for (auto& g : kPattern) s += g.dur; return s; }
}  // namespace

double drive_cycle_length_s(int repeats) { return pattern_len() * repeats; }

double drive_cycle_kmh(double t, int repeats) {
    if (t < 0 || t >= drive_cycle_length_s(repeats)) return 0;
    t = std::fmod(t, pattern_len());
    double v0 = 0;
    for (const auto& g : kPattern) {
        if (t < g.dur) return v0 + (g.v_end - v0) * t / g.dur;
        t -= g.dur;
        v0 = g.v_end;
    }
    return 0;
}

SimResult run(Scenario sc) {
    const double dt = 0.01;
    Powertrain plant(sc.plant, sc.soc0);
    Vcu vcu(sc.vcu_cfg);
    DriverModel driver;
    VirtualCanBus bus;
    SimResult r;
    r.soc_start = sc.soc0;

    const double cycle_len = sc.drive ? drive_cycle_length_s(sc.cycle_repeats) : 0;
    const double key_off_t = sc.start_delay_s + cycle_len + 5.0;
    const double t_end = sc.max_time_s > 0 ? sc.max_time_s : key_off_t + 20.0;

    double err2 = 0;
    long n_err = 0;
    double prev_fc = 0;
    double off_since = -1;
    double t = 0;
    for (long k = 0; t <= t_end; ++k, t = static_cast<double>(k) * dt) {
        SimContext ctx{plant, vcu, driver, t};
        for (auto& e : sc.events)
            if (!e.done && t + 1e-9 >= e.t) { e.action(ctx); e.done = true; }

        driver.key_on = !(sc.key_off_at_end && t >= key_off_t);
        const double target = sc.drive ? drive_cycle_kmh(t - sc.start_delay_s, sc.cycle_repeats) : 0;
        const auto snap = plant.snapshot(t);
        driver.update(dt, target, snap.speed_kmh);

        driver.publish(bus, t, plant.faults.force_pedal_out_of_range);
        plant.publish(bus, t);
        vcu.publish(bus, t);
        bus.deliver();

        vcu.receive(bus, t);
        plant.receive(bus);
        vcu.step(t, dt);
        plant.step(dt, driver.brake_pct());

        const auto s = plant.snapshot(t);
        r.soc_min = std::min(r.soc_min, s.soc);
        r.soc_max = std::max(r.soc_max, s.soc);
        r.max_temp_c = std::max(r.max_temp_c, s.batt_temp);
        r.fc_energy_kwh += s.fc_kw * dt / 3600.0;
        if (s.motor_kw_elec < 0) r.regen_kwh += -s.motor_kw_elec * dt / 3600.0;
        r.batt_throughput_kwh += std::abs(s.batt_kw) * dt / 3600.0;
        if (k > 0) r.max_fc_ramp_kw_s = std::max(r.max_fc_ramp_kw_s, std::abs(s.fc_kw - prev_fc) / dt);
        prev_fc = s.fc_kw;
        if (sc.drive && t > sc.start_delay_s && t < sc.start_delay_s + cycle_len && vcu.state() == VcuState::READY) {
            err2 += std::pow(target - s.speed_kmh, 2);
            ++n_err;
        }
        if (vcu.state() == VcuState::SAFE_STATE) {
            if (r.first_safe_state_t < 0) r.first_safe_state_t = t;
            r.max_abs_torque_in_safe = std::max(r.max_abs_torque_in_safe, std::abs(vcu.outputs().torque_req_nm));
        }
        if (k % 10 == 0)
            r.trace.push_back({s, vcu.state(), target, driver.accel_pct(), driver.brake_pct(), vcu.outputs().torque_req_nm,
                               vcu.outputs().fc_req_kw});
        if (sc.key_off_at_end && t > key_off_t + 1.0 && vcu.state() == VcuState::OFF) {
            if (off_since < 0) off_since = t;
            if (t - off_since >= 0.5) break;  // let the opened contactors settle
        }
    }
    const auto s = plant.snapshot(t);
    r.distance_km = s.distance_km;
    r.h2_kg = s.h2_used_kg;
    r.h2_kg_per_100km = r.distance_km > 0.1 ? r.h2_kg / r.distance_km * 100 : 0;
    r.soc_end = s.soc;
    // Battery energy difference converted to the hydrogen the fuel cell would need
    // to (re)supply it at the average efficiency it achieved in this run.
    {
        const auto& pp = sc.plant;
        const double batt_kwh = pp.batt_capacity_ah * 0.5 * (pp.batt_v_min + pp.batt_v_max) / 1000.0;
        r.fc_avg_eff = r.h2_kg > 0 ? r.fc_energy_kwh * 3.6e6 / (r.h2_kg * 120e6) : 0;
        const double d_kwh = (r.soc_start - r.soc_end) * batt_kwh;
        r.h2_corrected_kg = r.h2_kg + (r.fc_avg_eff > 0 ? d_kwh * 3.6e6 / (r.fc_avg_eff * 120e6) : 0);
        r.h2_corrected_per_100km = r.distance_km > 0.1 ? r.h2_corrected_kg / r.distance_km * 100 : 0;
    }
    r.speed_rms_err_kmh = n_err ? std::sqrt(err2 / static_cast<double>(n_err)) : 0;
    r.fc_starts = vcu.fc_start_requests();
    r.frames_sent = bus.total_sent();
    r.frames_rejected = vcu.rejected_frames();
    r.transitions = vcu.transitions();
    r.dtcs = vcu.dtcs();
    r.end_time = t;
    r.final_state = vcu.state();
    return r;
}

void write_trace_csv(const SimResult& r, const std::string& path) {
    std::ofstream f(path);
    f << "t,state,target_kmh,speed_kmh,accel_pct,brake_pct,torque_req_nm,motor_torque_nm,motor_kw,"
         "fc_req_kw,fc_kw,fc_state,batt_kw,soc,pack_v,pack_i,batt_temp_c,h2_used_kg,h2_bar,dclink_v,precharge,main\n";
    for (const auto& x : r.trace) {
        const auto& p = x.p;
        f << p.t << ',' << to_string(x.state) << ',' << x.target_kmh << ',' << p.speed_kmh << ',' << x.accel << ','
          << x.brake << ',' << x.torque_req << ',' << p.motor_torque << ',' << p.motor_kw_elec << ',' << x.fc_req << ','
          << p.fc_kw << ',' << int(p.fc_state) << ',' << p.batt_kw << ',' << p.soc << ',' << p.pack_v << ',' << p.pack_i
          << ',' << p.batt_temp << ',' << p.h2_used_kg << ',' << p.h2_bar << ',' << p.dclink_v << ',' << p.precharge
          << ',' << p.main << '\n';
    }
}

}  // namespace vcu
