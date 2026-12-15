#include "vcu/plant.hpp"

#include <algorithm>
#include <cmath>

namespace vcu {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kH2LhvJPerKg = 120e6;
double clamp(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }

// Illustrative fuel-cell system efficiency curve, peak at 30 % load.
double fc_efficiency(double x) {
    if (x >= 0.3) return 0.56 - 0.20 * std::pow((x - 0.3) / 0.7, 2);
    return 0.56 - 0.15 * std::pow((0.3 - x) / 0.3, 2);
}
}  // namespace

Powertrain::Powertrain(PlantParams p, double soc0)
    : p_(p), soc_(soc0), temp_(p.ambient_c), h2_kg_(p.h2_capacity_kg) {
    v_pack_ = ocv(soc_);
}

double Powertrain::ocv(double soc) const { return p_.batt_v_min + (p_.batt_v_max - p_.batt_v_min) * clamp(soc, 0, 1); }

void Powertrain::receive(const VirtualCanBus& bus) {
    for (const auto& f : bus.frames()) {
        RejectReason why = RejectReason::NONE;
        if (f.id == id::VCU_FC_CMD) { if (auto m = decode_fc_cmd(f, why)) fc_cmd_ = *m; }
        else if (f.id == id::VCU_DCDC_CMD) { if (auto m = decode_dcdc_cmd(f, why)) dcdc_cmd_ = *m; }
        else if (f.id == id::VCU_INV_CMD) { if (auto m = decode_inv_cmd(f, why)) inv_cmd_ = *m; }
        else if (f.id == id::VCU_CONTACTOR_CMD) {
            if (auto m = decode_contactor_cmd(f, why)) { precharge_ = m->precharge; main_ = m->main; }
        }
    }
}

void Powertrain::step(double dt, double brake_pct) {
    const double v_oc = ocv(soc_);

    // ---- contactors and DC link ----
    if (main_) {
        dclink_ = v_pack_;
    } else if (precharge_ && !faults.precharge_open_circuit) {
        dclink_ += (v_oc - dclink_) * dt / p_.precharge_tau_s;
    } else {
        dclink_ *= std::exp(-dt / 2.0);
    }

    // ---- fuel cell system ----
    const bool h2_empty = h2_kg_ <= 0.0;
    if (faults.fc_internal_fault && fc_state_ != FcState::OFF) fc_state_ = FcState::FAULT;
    switch (fc_state_) {
        case FcState::OFF:
            fc_kw_ = 0;
            if (fc_cmd_.enable && !h2_empty) { fc_state_ = FcState::STARTING; fc_timer_ = 0; }
            break;
        case FcState::STARTING:
            fc_kw_ = 0;
            fc_timer_ += dt;
            if (!fc_cmd_.enable) fc_state_ = FcState::OFF;
            else if (fc_timer_ >= p_.fc_start_s) fc_state_ = FcState::RUNNING;
            break;
        case FcState::RUNNING: {
            if (!fc_cmd_.enable || h2_empty) { fc_state_ = FcState::SHUTDOWN; fc_timer_ = 0; break; }
            const double target = clamp(fc_cmd_.power_req_kw, p_.fc_pmin_kw, p_.fc_pmax_kw);
            const double up = p_.fc_ramp_up_kw_s * dt, down = p_.fc_ramp_down_kw_s * dt;
            fc_kw_ += clamp(target - fc_kw_, -down, up);
            break;
        }
        case FcState::SHUTDOWN:
            fc_kw_ = std::max(0.0, fc_kw_ - p_.fc_ramp_down_kw_s * 2 * dt);
            fc_timer_ += dt;
            if (fc_timer_ >= p_.fc_shutdown_s) fc_state_ = FcState::OFF;
            break;
        case FcState::FAULT:
            fc_kw_ = 0;
            if (!faults.fc_internal_fault && !fc_cmd_.enable) fc_state_ = FcState::OFF;
            break;
    }

    // ---- DC/DC: transfers fuel-cell power to the high-voltage bus ----
    if (dcdc_cmd_.enable && main_) dcdc_kw_ = std::min(fc_kw_, std::max(0.0, dcdc_cmd_.setpoint_kw));
    else dcdc_kw_ = 0;
    if (dcdc_kw_ > 0) {
        const double eff = fc_efficiency(dcdc_kw_ / p_.fc_pmax_kw);
        const double kg = dcdc_kw_ * 1000.0 / eff / kH2LhvJPerKg * dt;
        h2_kg_ = std::max(0.0, h2_kg_ - kg);
        h2_used_ += kg;
    }
    fc_temp_ += ((25 + 40 * fc_kw_ / p_.fc_pmax_kw) - fc_temp_) * dt / 30.0;

    // ---- motor and inverter ----
    const double omega = v_ / p_.wheel_r_m * p_.gear_ratio;  // motor rad/s
    double t_cmd = (inv_cmd_.enable && main_) ? inv_cmd_.torque_req_nm : 0.0;
    t_cmd = clamp(t_cmd, -p_.motor_tmax_nm, p_.motor_tmax_nm);
    if (omega > 1.0) t_cmd = clamp(t_cmd, -p_.motor_pmax_kw * 1000 / omega, p_.motor_pmax_kw * 1000 / omega);
    if (t_cmd < 0 && v_ < 5.0 / 3.6) t_cmd = 0;  // no regeneration near standstill
    torque_ = t_cmd;
    const double p_mech_kw = torque_ * omega / 1000.0;
    motor_elec_kw_ = p_mech_kw >= 0 ? p_mech_kw / p_.motor_eff : p_mech_kw * p_.motor_eff;

    // ---- battery ----
    if (main_) {
        batt_kw_ = motor_elec_kw_ + p_.aux_kw - dcdc_kw_;
        const double disc = v_oc * v_oc - 4 * p_.batt_r_ohm * batt_kw_ * 1000;
        i_ = disc > 0 ? (v_oc - std::sqrt(disc)) / (2 * p_.batt_r_ohm) : v_oc / (2 * p_.batt_r_ohm);
    } else {
        batt_kw_ = 0;
        i_ = 0;
    }
    v_pack_ = v_oc - i_ * p_.batt_r_ohm;
    soc_ = clamp(soc_ - i_ * dt / (3600.0 * p_.batt_capacity_ah), 0, 1);
    const double h = faults.battery_cooling_failure ? 0.0 : p_.batt_h_w_per_k;
    // injected extra heating only while current flows (internal fault heating)
    const double heat = i_ * i_ * p_.batt_r_ohm + (std::abs(i_) > 1.0 ? faults.extra_heat_w : 0.0);
    temp_ += (heat - h * (temp_ - p_.ambient_c)) * dt / p_.batt_heat_cap_j_per_k;

    // ---- vehicle longitudinal dynamics ----
    const double f_trac = torque_ * p_.gear_ratio / p_.wheel_r_m;
    const double f_aero = 0.5 * 1.2 * p_.cd * p_.area_m2 * v_ * v_;
    const double f_roll = v_ > 0.05 ? p_.mass_kg * 9.81 * p_.crr : 0.0;
    const double f_brake = v_ > 0.05 ? clamp(brake_pct, 0, 100) / 100.0 * p_.friction_brake_max_n : 0.0;
    double a = (f_trac - f_aero - f_roll - f_brake) / p_.mass_kg;
    if (v_ <= 0.05 && a < 0) a = 0;
    v_ = std::max(0.0, v_ + a * dt);
    if (v_ < 0.05 && torque_ <= 0.0) v_ = 0.0;  // vehicle held at standstill
    dist_m_ += v_ * dt;
}

void Powertrain::publish(VirtualCanBus& bus, double t) {
    std::size_t n = 0;
    if (t + 1e-9 >= next_bms_) {
        next_bms_ = t + 0.1;
        if (!faults.mute_bms) {
            BmsStatusMsg s;
            s.pack_v = v_pack_;
            s.current_a = i_;
            s.soc = soc_;
            s.temp_c = temp_;
            s.overtemp_warn = temp_ > 50;
            s.crit_fault = temp_ > 60;
            s.cell_uv = v_pack_ < 300;
            s.cell_ov = v_pack_ > 410;
            const uint8_t c = faults.freeze_bms_counter ? c_bms_ : c_bms_++;
            bus.send(encode(s, c, t));
            const double f_temp = temp_ > 50 ? 0.5 : 1.0;
            BmsLimitsMsg l;
            l.discharge_kw = p_.batt_discharge_kw * clamp((soc_ - 0.10) / 0.10, 0, 1) * f_temp;
            l.charge_kw = p_.batt_charge_kw * clamp((0.95 - soc_) / 0.10, 0, 1) * f_temp;
            bus.send(encode(l, c_lim_++, t));
            n += 2;
        }
    }
    if (t + 1e-9 >= next_fc_) {
        next_fc_ = t + 0.1;
        if (!faults.mute_fc) {
            FcStatusMsg s{fc_state_, fc_kw_, fc_temp_, p_.h2_full_bar * h2_kg_ / p_.h2_capacity_kg, fc_state_ == FcState::FAULT};
            bus.send(encode(s, c_fc_++, t));
            ++n;
        }
    }
    if (t + 1e-9 >= next_dcdc_) {
        next_dcdc_ = t + 0.05;
        bus.send(encode(DcdcStatusMsg{dcdc_kw_, false}, c_dcdc_++, t));
        ++n;
    }
    if (t + 1e-9 >= next_inv_) {
        next_inv_ = t + 0.01;
        if (!faults.mute_inverter) {
            const double rpm = v_ / p_.wheel_r_m * p_.gear_ratio * 60.0 / (2 * kPi);
            bus.send(encode(InvStatusMsg{rpm, torque_, dclink_, false}, c_inv_++, t));
            ++n;
        }
    }
    bus.count_sent(n);
}

PlantSnapshot Powertrain::snapshot(double t) const {
    PlantSnapshot s;
    s.t = t;
    s.speed_kmh = v_ * 3.6;
    s.distance_km = dist_m_ / 1000.0;
    s.soc = soc_;
    s.pack_v = v_pack_;
    s.pack_i = i_;
    s.batt_temp = temp_;
    s.batt_kw = batt_kw_;
    s.fc_kw = dcdc_kw_;
    s.fc_req_kw = fc_cmd_.enable ? fc_cmd_.power_req_kw : 0.0;
    s.h2_used_kg = h2_used_;
    s.h2_bar = p_.h2_full_bar * h2_kg_ / p_.h2_capacity_kg;
    s.fc_state = fc_state_;
    s.motor_torque = torque_;
    s.motor_kw_elec = motor_elec_kw_;
    s.dclink_v = dclink_;
    s.precharge = precharge_;
    s.main = main_;
    return s;
}

// ---------------- driver ----------------
void DriverModel::update(double dt, double target_kmh, double speed_kmh) {
    const double e = target_kmh - speed_kmh;
    integ_ = clamp(integ_ + e * dt, -40, 40);
    double u = 6.0 * e + 1.5 * integ_;
    if (target_kmh <= 0.1 && speed_kmh < 0.5) { u = -20; integ_ = 0; }  // hold at standstill
    accel_ = clamp(u, 0, 100);
    brake_ = clamp(-u, 0, 100);
    if (force_accel >= 0) accel_ = force_accel;
    if (force_brake >= 0) brake_ = force_brake;
}

void DriverModel::publish(VirtualCanBus& bus, double t, bool out_of_range) {
    DriverMsg m{accel_, brake_, key_on, gear};
    auto f = encode(m, c_++, t);
    if (out_of_range) f.data[0] = 180;  // 180 % pedal: impossible value
    bus.send(f);
    bus.count_sent(1);
}

}  // namespace vcu
