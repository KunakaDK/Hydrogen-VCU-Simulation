// Vehicle Control Unit: input validation, supervision state machine,
// energy management between fuel cell and battery, torque arbitration,
// diagnostics and safe-state handling. Simulation only.
#pragma once
#include <map>
#include <string>
#include <vector>

#include "vcu/can.hpp"

namespace vcu {

enum class VcuState { OFF, PRECHARGE, CLOSE_MAIN, READY, LIMP, SHUTDOWN, SAFE_STATE };
std::string to_string(VcuState s);

enum class EmsStrategy { POWER_FOLLOWER, THERMOSTAT };

struct VcuConfig {
    double motor_tmax_nm = 250, motor_eff = 0.92, wheel_r_m = 0.33, gear_ratio = 9.0, aux_kw = 1.5;
    double fc_pmin_kw = 3, fc_pmax_kw = 30, fc_start_s = 5;
    // timeouts = 3 missed periods of each sender
    double to_driver_s = 0.05, to_bms_s = 0.3, to_fc_s = 0.3, to_dcdc_s = 0.15, to_inv_s = 0.05;
    double precharge_max_s = 2.0, precharge_ratio = 0.95;
    double h2_low_bar = 20;
    double derate_overtemp = 0.5, limp_torque = 0.4;
    double torque_slew_nm_s = 2000;
    // energy management
    EmsStrategy ems = EmsStrategy::POWER_FOLLOWER;
    double soc_target = 0.60, k_soc_kw = 150, demand_tau_s = 20;
    double thermo_on_soc = 0.50, thermo_off_soc = 0.70, thermo_kw = 12;
};

struct DtcEvent { double t; std::string code; std::string text; };

struct VcuOutputs {
    bool precharge = false, main = false;
    bool inv_enable = false; double torque_req_nm = 0;
    bool fc_enable = false; double fc_req_kw = 0;
    bool dcdc_enable = false; double dcdc_setpoint_kw = 0;
};

class Vcu {
public:
    explicit Vcu(VcuConfig c = {}) : cfg_(c) {}

    void receive(const VirtualCanBus& bus, double t);
    void step(double t, double dt);
    void publish(VirtualCanBus& bus, double t);

    VcuState state() const { return state_; }
    const VcuOutputs& outputs() const { return out_; }
    const std::vector<DtcEvent>& dtcs() const { return dtcs_; }
    const std::vector<std::pair<double, std::string>>& transitions() const { return transitions_; }
    bool has_dtc(const std::string& code) const;
    std::size_t rejected_frames() const { return rejected_; }
    double torque_limit_factor() const { return limit_factor_; }
    int fc_start_requests() const { return fc_starts_; }

private:
    template <typename T>
    struct Rx { T msg{}; double last_t = -1e9; bool seen = false; int last_counter = -1; int counter_err = 0; };

    template <typename T>
    bool alive(const Rx<T>& r, double t, double timeout) const { return r.seen && (t - r.last_t) <= timeout + 1e-9; }
    template <typename T>
    void accept(Rx<T>& r, const T& m, const CanFrame& f, double t);

    void go(VcuState s, double t, const std::string& why);
    void dtc(double t, const std::string& code, const std::string& text);
    bool check_critical(double t);   // true if SAFE_STATE was entered
    bool check_limp(double t);       // true if LIMP is required
    void run_ems(double t, double dt, bool allowed);
    double arbitrate_torque(double t, double dt);

    VcuConfig cfg_;
    VcuState state_ = VcuState::OFF;
    double state_t0_ = 0;
    VcuOutputs out_;

    Rx<DriverMsg> driver_;
    Rx<BmsStatusMsg> bms_;
    Rx<BmsLimitsMsg> lim_;
    Rx<FcStatusMsg> fc_;
    Rx<DcdcStatusMsg> dcdc_;
    Rx<InvStatusMsg> inv_;

    std::vector<DtcEvent> dtcs_;
    std::map<std::string, bool> active_;
    std::vector<std::pair<double, std::string>> transitions_;
    std::size_t rejected_ = 0;

    double demand_filt_kw_ = 0;
    bool fc_on_ = false;
    double fc_enable_t_ = -1;
    int fc_starts_ = 0;
    double limit_factor_ = 1.0;
    double torque_prev_ = 0;
    bool key_seen_off_ = true;
    uint8_t c_fc_ = 0, c_dcdc_ = 0, c_inv_ = 0, c_con_ = 0;
};

}  // namespace vcu
