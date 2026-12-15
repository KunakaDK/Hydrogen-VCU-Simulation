// Simplified powertrain models acting as CAN nodes around the VCU.
// Illustrative parameters for a light utility vehicle; not a validated model.
#pragma once
#include "vcu/can.hpp"

namespace vcu {

struct PlantParams {
    // vehicle
    double mass_kg = 2500, cd = 0.35, area_m2 = 3.0, crr = 0.012;
    double wheel_r_m = 0.33, gear_ratio = 9.0, friction_brake_max_n = 9000;
    // motor + inverter
    double motor_tmax_nm = 250, motor_pmax_kw = 100, motor_eff = 0.92;
    // battery: 96 series cells, equivalent pack parameters
    double batt_capacity_ah = 40, batt_r_ohm = 0.10, batt_v_min = 320, batt_v_max = 400;
    double batt_heat_cap_j_per_k = 60000, batt_h_w_per_k = 60, ambient_c = 25;
    double batt_discharge_kw = 80, batt_charge_kw = 40;
    double precharge_tau_s = 0.25;
    // fuel cell
    double fc_pmax_kw = 30, fc_pmin_kw = 3, fc_ramp_up_kw_s = 3, fc_ramp_down_kw_s = 6;
    double fc_start_s = 5, fc_shutdown_s = 4;
    double h2_capacity_kg = 4.0, h2_full_bar = 350;
    // auxiliaries
    double aux_kw = 1.5;
};

// Fault injection switches used by the test scenarios.
struct PlantFaults {
    bool mute_bms = false;          // BMS stops transmitting
    bool mute_fc = false;           // FC controller stops transmitting
    bool mute_inverter = false;
    bool freeze_bms_counter = false;
    bool precharge_open_circuit = false;  // DC link never charges
    bool fc_internal_fault = false;
    bool battery_cooling_failure = false; // no cooling, extra heating
    double extra_heat_w = 0;
    bool force_pedal_out_of_range = false;
};

struct PlantSnapshot {
    double t = 0, speed_kmh = 0, distance_km = 0;
    double soc = 0, pack_v = 0, pack_i = 0, batt_temp = 0, batt_kw = 0;
    double fc_kw = 0, fc_req_kw = 0, h2_used_kg = 0, h2_bar = 0;
    FcState fc_state = FcState::OFF;
    double motor_torque = 0, motor_kw_elec = 0, dclink_v = 0;
    bool precharge = false, main = false;
};

class Powertrain {
public:
    explicit Powertrain(PlantParams p = {}, double soc0 = 0.6);

    // Reads VCU commands from the bus (validating them like a real node would).
    void receive(const VirtualCanBus& bus);
    // Physics step; friction brake demand comes from the driver model directly.
    void step(double dt, double brake_pct);
    // Periodic status frames.
    void publish(VirtualCanBus& bus, double t);

    PlantFaults faults;
    const PlantParams& params() const { return p_; }
    PlantSnapshot snapshot(double t) const;
    double speed_mps() const { return v_; }
    double soc() const { return soc_; }
    void set_h2_kg(double kg) { h2_kg_ = kg; }
    void set_soc(double s) { soc_ = s; }
    void set_batt_temp(double c) { temp_ = c; }

private:
    double ocv(double soc) const;
    PlantParams p_;
    // battery
    double soc_, temp_, i_ = 0, v_pack_ = 0;
    double batt_kw_ = 0;
    // contactors / DC link
    bool precharge_ = false, main_ = false;
    double dclink_ = 0;
    // fuel cell
    FcState fc_state_ = FcState::OFF;
    double fc_timer_ = 0, fc_kw_ = 0, h2_kg_, h2_used_ = 0, fc_temp_ = 25;
    // latest commands
    FcCmdMsg fc_cmd_{};
    DcdcCmdMsg dcdc_cmd_{};
    InvCmdMsg inv_cmd_{};
    double dcdc_kw_ = 0;
    // motor / vehicle
    double torque_ = 0, motor_elec_kw_ = 0, v_ = 0, dist_m_ = 0;
    // transmit bookkeeping
    double next_bms_ = 0, next_fc_ = 0, next_dcdc_ = 0, next_inv_ = 0;
    uint8_t c_bms_ = 0, c_lim_ = 0, c_fc_ = 0, c_dcdc_ = 0, c_inv_ = 0;
};

// Simple PI driver that follows a target speed and sends the DRIVER frame.
class DriverModel {
public:
    void update(double dt, double target_kmh, double speed_kmh);
    void publish(VirtualCanBus& bus, double t, bool out_of_range = false);
    bool key_on = false;
    uint8_t gear = 1;  // D
    double accel_pct() const { return accel_; }
    double brake_pct() const { return brake_; }
    double force_brake = -1, force_accel = -1;  // test overrides (>=0 active)
private:
    double integ_ = 0, accel_ = 0, brake_ = 0;
    uint8_t c_ = 0;
};

}  // namespace vcu
