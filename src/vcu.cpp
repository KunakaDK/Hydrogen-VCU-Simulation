#include "vcu/vcu.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace vcu {
namespace {
constexpr double kPi = 3.14159265358979323846;
double clamp(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }
}  // namespace

std::string to_string(VcuState s) {
    switch (s) {
        case VcuState::OFF: return "OFF";
        case VcuState::PRECHARGE: return "PRECHARGE";
        case VcuState::CLOSE_MAIN: return "CLOSE_MAIN";
        case VcuState::READY: return "READY";
        case VcuState::LIMP: return "LIMP";
        case VcuState::SHUTDOWN: return "SHUTDOWN";
        case VcuState::SAFE_STATE: return "SAFE_STATE";
    }
    return "?";
}

bool Vcu::has_dtc(const std::string& code) const {
    return std::any_of(dtcs_.begin(), dtcs_.end(), [&](const DtcEvent& d) { return d.code == code; });
}

void Vcu::dtc(double t, const std::string& code, const std::string& text) {
    if (active_[code]) return;  // log each fault once until cleared
    active_[code] = true;
    dtcs_.push_back({t, code, text});
}

void Vcu::go(VcuState s, double t, const std::string& why) {
    if (s == state_) return;
    std::ostringstream o;
    o << to_string(state_) << " -> " << to_string(s) << " (" << why << ")";
    transitions_.emplace_back(t, o.str());
    state_ = s;
    state_t0_ = t;
}

template <typename T>
void Vcu::accept(Rx<T>& r, const T& m, const CanFrame& f, double t) {
    const int c = counter_of(f);
    const bool counter_ok = r.last_counter < 0 || c == ((r.last_counter + 1) & 0x0F);
    r.last_counter = c;
    if (!counter_ok) { ++r.counter_err; return; }  // frozen or skipped counter: data not refreshed
    r.counter_err = 0;
    r.msg = m;
    r.last_t = t;
    r.seen = true;
}

void Vcu::receive(const VirtualCanBus& bus, double t) {
    for (const auto& f : bus.frames()) {
        if (f.id >= id::VCU_FC_CMD && f.id <= id::VCU_CONTACTOR_CMD) continue;  // own frames
        RejectReason why = RejectReason::NONE;
        bool ok = true;
        switch (f.id) {
            case id::DRIVER: if (auto m = decode_driver(f, why)) accept(driver_, *m, f, t); else ok = false; break;
            case id::BMS_STATUS: if (auto m = decode_bms_status(f, why)) accept(bms_, *m, f, t); else ok = false; break;
            case id::BMS_LIMITS: if (auto m = decode_bms_limits(f, why)) accept(lim_, *m, f, t); else ok = false; break;
            case id::FC_STATUS: if (auto m = decode_fc_status(f, why)) accept(fc_, *m, f, t); else ok = false; break;
            case id::DCDC_STATUS: if (auto m = decode_dcdc_status(f, why)) accept(dcdc_, *m, f, t); else ok = false; break;
            case id::INV_STATUS: if (auto m = decode_inv_status(f, why)) accept(inv_, *m, f, t); else ok = false; break;
            default: why = RejectReason::UNKNOWN_ID; ok = false; break;
        }
        if (!ok) {
            ++rejected_;
            std::ostringstream o;
            o << "frame 0x" << std::hex << f.id << " rejected: " << to_string(why);
            dtc(t, "U0400", o.str());
        }
    }
}

bool Vcu::check_critical(double t) {
    std::string code, text;
    if (!alive(driver_, t, cfg_.to_driver_s)) { code = "U0100"; text = "driver input frame timeout"; }
    else if (!alive(bms_, t, cfg_.to_bms_s)) { code = "U0111"; text = "BMS frame timeout"; }
    else if (!alive(inv_, t, cfg_.to_inv_s)) { code = "U0115"; text = "inverter frame timeout"; }
    else if (bms_.counter_err >= 3) { code = "U0401"; text = "BMS rolling counter error"; }
    else if (bms_.msg.crit_fault) { code = "P0A7F"; text = "battery critical fault (temperature)"; }
    else if (bms_.msg.cell_uv || bms_.msg.cell_ov) { code = "P0A80"; text = "cell voltage out of limits"; }
    if (code.empty()) return false;
    dtc(t, code, text);
    go(VcuState::SAFE_STATE, t, code);
    out_ = VcuOutputs{};  // effective in the same control cycle
    torque_prev_ = 0;
    fc_on_ = false;
    return true;
}

bool Vcu::check_limp(double t) {
    bool limp = false;
    if (fc_.seen && (fc_.msg.state == FcState::FAULT || fc_.msg.fault)) { dtc(t, "P1F01", "fuel-cell system fault"); limp = true; }
    if (!alive(fc_, t, cfg_.to_fc_s)) { dtc(t, "U0120", "fuel-cell frame timeout"); limp = true; }
    if (!alive(dcdc_, t, cfg_.to_dcdc_s)) { dtc(t, "U0121", "DC/DC frame timeout"); limp = true; }
    if (fc_.seen && fc_.msg.h2_bar < cfg_.h2_low_bar) { dtc(t, "P1F03", "hydrogen pressure low"); limp = true; }
    if (fc_on_ && fc_enable_t_ >= 0 && t - fc_enable_t_ > cfg_.fc_start_s + 3 &&
        (fc_.msg.state == FcState::OFF || fc_.msg.state == FcState::STARTING)) {
        dtc(t, "P1F02", "fuel-cell start timeout");
        limp = true;
    }
    return limp;
}

void Vcu::run_ems(double t, double dt, bool allowed) {
    const double omega = inv_.msg.speed_rpm * 2 * kPi / 60.0;
    const double p_mech = inv_.msg.torque_nm * omega / 1000.0;
    const double p_elec = p_mech >= 0 ? p_mech / cfg_.motor_eff : p_mech * cfg_.motor_eff;
    const double demand = std::max(0.0, p_elec + cfg_.aux_kw);
    demand_filt_kw_ += (demand - demand_filt_kw_) * dt / cfg_.demand_tau_s;

    const bool was_on = fc_on_;
    double req = 0;
    const double soc = bms_.msg.soc;
    if (!allowed) {
        fc_on_ = false;
    } else if (cfg_.ems == EmsStrategy::POWER_FOLLOWER) {
        // Fuel cell follows the filtered demand, corrected toward the SOC target.
        if (!fc_on_ && (soc < cfg_.soc_target + 0.05 || demand_filt_kw_ > 8)) fc_on_ = true;
        if (fc_on_ && soc > cfg_.soc_target + 0.12 && demand_filt_kw_ < 3) fc_on_ = false;
        req = demand_filt_kw_ + cfg_.k_soc_kw * (cfg_.soc_target - soc);
    } else {
        // Thermostat: fixed efficient operating point, SOC hysteresis.
        if (!fc_on_ && soc < cfg_.thermo_on_soc) fc_on_ = true;
        if (fc_on_ && soc > cfg_.thermo_off_soc) fc_on_ = false;
        req = cfg_.thermo_kw;
    }
    if (fc_on_ && !was_on) { ++fc_starts_; fc_enable_t_ = t; }
    if (!fc_on_) fc_enable_t_ = -1;
    out_.fc_enable = fc_on_;
    out_.fc_req_kw = fc_on_ ? clamp(req, cfg_.fc_pmin_kw, cfg_.fc_pmax_kw) : 0.0;
    out_.dcdc_enable = fc_on_;
    out_.dcdc_setpoint_kw = out_.fc_req_kw;
}

double Vcu::arbitrate_torque(double t, double dt) {
    const auto& d = driver_.msg;
    const double tmax = cfg_.motor_tmax_nm;
    double t_req = 0;
    const bool both = d.accel_pct > 5 && d.brake_pct > 5;
    if (both) dtc(t, "C0001", "accelerator and brake pressed together: brake override");
    else active_["C0001"] = false;
    if (d.gear == 1 && !both) t_req = d.accel_pct / 100.0 * tmax;
    if (d.brake_pct > 0) t_req = -d.brake_pct / 100.0 * tmax * 0.6;  // regenerative share of braking

    const double speed_kmh = std::abs(inv_.msg.speed_rpm) * 2 * kPi / 60.0 / cfg_.gear_ratio * cfg_.wheel_r_m * 3.6;
    if (t_req < 0 && speed_kmh < 5.0) t_req = 0;  // no regeneration near standstill

    // battery power limits seen from the motor shaft
    const double omega = std::abs(inv_.msg.speed_rpm) * 2 * kPi / 60.0;
    const double fc_kw = dcdc_.msg.out_kw;
    if (omega > 1.0) {
        const double p_drive = std::max(0.0, lim_.msg.discharge_kw + fc_kw - cfg_.aux_kw);
        const double p_regen = std::max(0.0, lim_.msg.charge_kw - fc_kw + cfg_.aux_kw);
        t_req = clamp(t_req, -p_regen * 1000 / (omega * cfg_.motor_eff), p_drive * 1000 * cfg_.motor_eff / omega);
    }
    // derating
    limit_factor_ = 1.0;
    if (bms_.msg.overtemp_warn) { dtc(t, "P0A7E", "battery over-temperature: torque derated"); limit_factor_ = cfg_.derate_overtemp; }
    if (state_ == VcuState::LIMP) limit_factor_ = std::min(limit_factor_, cfg_.limp_torque);
    t_req = clamp(t_req, -tmax * limit_factor_, tmax * limit_factor_);
    // slew-rate limit
    const double step = cfg_.torque_slew_nm_s * dt;
    t_req = clamp(t_req, torque_prev_ - step, torque_prev_ + step);
    torque_prev_ = t_req;
    return t_req;
}

void Vcu::step(double t, double dt) {
    const double speed_kmh = std::abs(inv_.msg.speed_rpm) * 2 * kPi / 60.0 / cfg_.gear_ratio * cfg_.wheel_r_m * 3.6;
    switch (state_) {
        case VcuState::OFF:
            out_ = VcuOutputs{};
            torque_prev_ = 0;
            if (alive(driver_, t, cfg_.to_driver_s) && driver_.msg.key_on && alive(bms_, t, cfg_.to_bms_s) &&
                alive(inv_, t, cfg_.to_inv_s) && !bms_.msg.crit_fault) {
                go(VcuState::PRECHARGE, t, "key on, BMS and inverter alive");
            }
            break;
        case VcuState::PRECHARGE:
            if (check_critical(t)) break;
            out_.precharge = true;
            out_.main = false;
            if (bms_.msg.pack_v > 0 && inv_.msg.dclink_v >= cfg_.precharge_ratio * bms_.msg.pack_v) {
                go(VcuState::CLOSE_MAIN, t, "DC link >= 95 % of pack voltage");
            } else if (t - state_t0_ > cfg_.precharge_max_s) {
                dtc(t, "P0A0A", "precharge failed: DC link did not reach 95 % of pack voltage");
                go(VcuState::SAFE_STATE, t, "P0A0A");
                out_ = VcuOutputs{};
            }
            break;
        case VcuState::CLOSE_MAIN:
            if (check_critical(t)) break;
            out_.main = true;
            out_.precharge = true;
            if (t - state_t0_ >= 0.1) { out_.precharge = false; go(VcuState::READY, t, "main contactor closed"); }
            break;
        case VcuState::READY:
        case VcuState::LIMP: {
            if (check_critical(t)) break;
            if (!driver_.msg.key_on && speed_kmh < 1.0) { go(VcuState::SHUTDOWN, t, "key off at standstill"); break; }
            if (state_ == VcuState::READY && check_limp(t)) go(VcuState::LIMP, t, "fuel-cell path unavailable");
            run_ems(t, dt, state_ == VcuState::READY);
            out_.inv_enable = true;
            out_.torque_req_nm = arbitrate_torque(t, dt);
            break;
        }
        case VcuState::SHUTDOWN: {
            if (check_critical(t)) break;
            run_ems(t, dt, false);  // fuel cell off, DC/DC off
            const double step = cfg_.torque_slew_nm_s * dt;
            torque_prev_ = clamp(0.0, torque_prev_ - step, torque_prev_ + step);
            out_.torque_req_nm = torque_prev_;
            out_.inv_enable = std::abs(torque_prev_) > 1e-6;
            const bool fc_down = !alive(fc_, t, cfg_.to_fc_s) || fc_.msg.state == FcState::OFF || fc_.msg.state == FcState::FAULT;
            if ((fc_down && !out_.inv_enable) || t - state_t0_ > 8.0) {
                out_ = VcuOutputs{};
                go(VcuState::OFF, t, "fuel cell off, contactors opened");
            }
            break;
        }
        case VcuState::SAFE_STATE:
            out_ = VcuOutputs{};  // torque 0, inverter off, fuel cell off, contactors open
            torque_prev_ = 0;
            fc_on_ = false;
            if (alive(driver_, t, cfg_.to_driver_s) && !driver_.msg.key_on) {
                active_.clear();
                go(VcuState::OFF, t, "key cycle");
            }
            break;
    }
}

void Vcu::publish(VirtualCanBus& bus, double t) {
    bus.send(encode(FcCmdMsg{out_.fc_enable, out_.fc_req_kw}, c_fc_++, t));
    bus.send(encode(DcdcCmdMsg{out_.dcdc_enable, out_.dcdc_setpoint_kw}, c_dcdc_++, t));
    bus.send(encode(InvCmdMsg{out_.inv_enable, out_.torque_req_nm}, c_inv_++, t));
    bus.send(encode(ContactorCmdMsg{out_.precharge, out_.main}, c_con_++, t));
    bus.count_sent(4);
}

}  // namespace vcu
