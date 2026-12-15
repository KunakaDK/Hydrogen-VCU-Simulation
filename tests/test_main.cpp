// Test suite without external dependencies. Each test is registered with CTest
// by name (see tests.cmake); `vcu_tests --list` prints the names.
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <string>

#include "scenarios.hpp"

using namespace vcu;

namespace {
int g_fail = 0;
#define CHECK(cond)                                                                     \
    do {                                                                                \
        if (!(cond)) { std::cerr << "  FAIL " << __LINE__ << ": " #cond "\n"; ++g_fail; } \
    } while (0)

double first_time(const SimResult& r, const std::string& needle) {
    for (const auto& [t, s] : r.transitions)
        if (s.find(needle) != std::string::npos) return t;
    return -1;
}
bool has_dtc(const SimResult& r, const std::string& c) {
    for (const auto& d : r.dtcs) if (d.code == c) return true;
    return false;
}
double dtc_time(const SimResult& r, const std::string& c) {
    for (const auto& d : r.dtcs) if (d.code == c) return d.t;
    return -1;
}

std::map<std::string, std::function<void()>>& registry() {
    static std::map<std::string, std::function<void()>> m;
    return m;
}
struct Reg { Reg(const char* n, std::function<void()> f) { registry()[n] = std::move(f); } };
#define TEST(name) static void name(); static Reg reg_##name(#name, name); static void name()

// ---------------- CAN codec ----------------
TEST(codec_roundtrip) {
    RejectReason w{};
    BmsStatusMsg b; b.pack_v = 356.7; b.current_a = -123.4; b.soc = 0.615; b.temp_c = 31; b.overtemp_warn = true;
    auto db = decode_bms_status(encode(b, 3, 0), w);
    CHECK(db && std::abs(db->pack_v - 356.7) < 0.051 && std::abs(db->current_a + 123.4) < 0.051);
    CHECK(db && std::abs(db->soc - 0.615) <= 0.0026 && db->temp_c == 31 && db->overtemp_warn && !db->crit_fault);
    FcStatusMsg f{FcState::RUNNING, 12.3, 55, 300, false};
    auto df = decode_fc_status(encode(f, 1, 0), w);
    CHECK(df && df->state == FcState::RUNNING && std::abs(df->net_kw - 12.3) < 0.051 && df->h2_bar == 300);
    InvStatusMsg i{-2500, -87.5, 361.2, false};
    auto di = decode_inv_status(encode(i, 1, 0), w);
    CHECK(di && di->speed_rpm == -2500 && std::abs(di->torque_nm + 87.5) < 0.051 && std::abs(di->dclink_v - 361.2) < 0.051);
    auto dc = decode_contactor_cmd(encode(ContactorCmdMsg{true, false}, 0, 0), w);
    CHECK(dc && dc->precharge && !dc->main);
}

TEST(codec_rejects_bad_structure) {
    RejectReason w{};
    auto f = encode(DriverMsg{20, 0, true, 1}, 0, 0);
    auto g = f; g.extended = true;
    CHECK(!decode_driver(g, w) && w == RejectReason::EXTENDED_ID);
    g = f; g.dlc = 6;
    CHECK(!decode_driver(g, w) && w == RejectReason::BAD_DLC);
    g = f; g.id = 0x1FF;
    CHECK(!decode_driver(g, w) && w == RejectReason::UNKNOWN_ID);
}

TEST(codec_rejects_out_of_range) {
    RejectReason w{};
    auto f = encode(DriverMsg{20, 0, true, 1}, 0, 0);
    f.data[0] = 180;  // 180 % accelerator
    CHECK(!decode_driver(f, w) && w == RejectReason::OUT_OF_RANGE);
    auto b = encode(BmsStatusMsg{}, 0, 0);
    b.data[4] = 250;  // SOC 125 %
    CHECK(!decode_bms_status(b, w) && w == RejectReason::OUT_OF_RANGE);
}

// ---------------- start-up and shutdown ----------------
TEST(startup_sequence_order) {
    auto r = run(nominal());
    const double tp = first_time(r, "OFF -> PRECHARGE"), tm = first_time(r, "PRECHARGE -> CLOSE_MAIN"),
                 tr = first_time(r, "CLOSE_MAIN -> READY");
    CHECK(tp >= 0 && tm > tp && tr > tm);
    // main contactor only closes once the DC link is pre-charged
    for (const auto& x : r.trace)
        if (x.p.main) { CHECK(x.p.dclink_v >= 0.9 * x.p.pack_v); break; }
    // fuel cell is only requested once the VCU is READY
    for (const auto& x : r.trace)
        if (x.fc_req > 0) { CHECK(x.state == VcuState::READY); break; }
}

TEST(shutdown_sequence_order) {
    auto r = run(nominal());
    CHECK(r.final_state == VcuState::OFF);
    const double ts = first_time(r, "READY -> SHUTDOWN"), to = first_time(r, "SHUTDOWN -> OFF");
    CHECK(ts > 0 && to > ts);
    // contactors stay closed until the fuel cell has stopped
    for (const auto& x : r.trace)
        if (x.state == VcuState::SHUTDOWN && x.p.fc_state != FcState::OFF) CHECK(x.p.main);
    CHECK(r.trace.back().p.main == false && r.trace.back().p.precharge == false);
}

TEST(precharge_failure_enters_safe_state) {
    auto r = run(precharge_failure());
    CHECK(r.final_state == VcuState::SAFE_STATE);
    CHECK(has_dtc(r, "P0A0A"));
    CHECK(r.first_safe_state_t > 1.9 && r.first_safe_state_t < 2.2);
    for (const auto& x : r.trace) CHECK(!x.p.main);
}

// ---------------- communication faults ----------------
TEST(bms_timeout_enters_safe_state) {
    auto r = run(bms_timeout());
    CHECK(has_dtc(r, "U0111"));
    CHECK(r.first_safe_state_t >= 200.0 && r.first_safe_state_t <= 200.0 + 0.3 + 0.1);
    CHECK(r.max_abs_torque_in_safe == 0.0);
    for (const auto& x : r.trace)
        if (x.p.t > r.first_safe_state_t + 0.05) { CHECK(!x.p.main && !x.p.precharge && x.p.motor_torque == 0.0); }
}

TEST(safe_state_is_latched) {
    auto sc = bms_timeout();
    sc.events.push_back({210, [](SimContext& c) { c.plant.faults.mute_bms = false; }});  // BMS comes back
    auto r = run(sc);
    CHECK(r.final_state == VcuState::SAFE_STATE);  // no automatic recovery without a key cycle
}

TEST(safe_state_cleared_by_key_cycle) {
    auto r = run(battery_overtemp());
    CHECK(first_time(r, "READY -> SAFE_STATE") > 0);
    CHECK(first_time(r, "SAFE_STATE -> OFF (key cycle)") > first_time(r, "READY -> SAFE_STATE"));
}

TEST(frozen_counter_detected) {
    auto r = run(bms_counter_frozen());
    CHECK(has_dtc(r, "U0401"));
    CHECK(r.first_safe_state_t >= 150.0 && r.first_safe_state_t < 150.6);
}

TEST(out_of_range_pedal_never_reaches_torque) {
    auto r = run(pedal_out_of_range());
    CHECK(r.frames_rejected > 0 && has_dtc(r, "U0400"));
    CHECK(has_dtc(r, "U0100") && r.final_state == VcuState::SAFE_STATE);
    double before = 0;
    for (const auto& x : r.trace) if (x.p.t < 149.95) before = x.torque_req;
    for (const auto& x : r.trace) {
        if (x.p.t >= 150.0) CHECK(x.torque_req <= before + 2000 * 0.05 + 1e-6);  // last valid value held, never 180 %
        if (x.p.t >= 150.1) CHECK(x.torque_req == 0.0);                        // zero after the 50 ms timeout
    }
}

// ---------------- torque arbitration ----------------
TEST(brake_override_cancels_drive_torque) {
    auto r = run(brake_override());
    CHECK(has_dtc(r, "C0001"));
    for (const auto& x : r.trace) if (x.p.t >= 100.2 && x.p.t < 103.0) CHECK(x.torque_req <= 1e-9);
    CHECK(r.final_state == VcuState::READY);  // a plausibility event, not a safe-state fault
}

TEST(overtemp_warning_derates_torque) {
    auto r = run(battery_overtemp());
    const double tw = dtc_time(r, "P0A7E"), tc = dtc_time(r, "P0A7F");
    CHECK(tw > 0 && tc > tw);
    for (const auto& x : r.trace)
        if (x.p.t > tw + 0.2 && x.p.t < tc) CHECK(std::abs(x.torque_req) <= 0.5 * 250 + 1e-6);
}

TEST(overtemp_derate_limits_full_pedal) {
    // Battery already above the 50 C warning; full pedal from standstill.
    Scenario sc = nominal();
    sc.name = "overtemp_full_pedal";
    sc.drive = false;
    sc.max_time_s = 16;
    sc.events.push_back({5, [](SimContext& c) { c.plant.set_batt_temp(52); }});
    sc.events.push_back({10, [](SimContext& c) { c.driver.force_accel = 100; c.driver.force_brake = 0; }});
    auto r = run(sc);
    CHECK(has_dtc(r, "P0A7E"));
    double peak = 0;
    for (const auto& x : r.trace) if (x.p.t > 10.5) peak = std::max(peak, x.torque_req);
    CHECK(peak > 100);               // the demand is really there
    CHECK(peak <= 0.5 * 250 + 1e-6); // and it is derated to 50 %
}

TEST(full_pedal_without_derate_reaches_max_torque) {
    Scenario sc = nominal();
    sc.drive = false;
    sc.max_time_s = 16;
    sc.events.push_back({10, [](SimContext& c) { c.driver.force_accel = 100; c.driver.force_brake = 0; }});
    auto r = run(sc);
    double peak = 0;
    for (const auto& x : r.trace) if (x.p.t > 10.5) peak = std::max(peak, x.torque_req);
    CHECK(peak >= 250 - 1e-6);
}

TEST(regen_respects_battery_charge_limit) {
    auto r = run(high_soc_regen());
    for (const auto& x : r.trace) {
        const double lim = 40.0 * std::max(0.0, std::min(1.0, (0.95 - x.p.soc) / 0.10));
        if (x.p.batt_kw < 0) CHECK(-x.p.batt_kw <= lim + 2.0);
    }
}

// ---------------- fuel-cell path ----------------
TEST(fc_fault_enters_limp_mode) {
    auto r = run(fc_fault());
    CHECK(has_dtc(r, "P1F01"));
    const double tl = first_time(r, "READY -> LIMP");
    CHECK(tl >= 300.0 && tl < 300.5);
    for (const auto& x : r.trace)
        if (x.p.t > tl + 0.1 && x.state == VcuState::LIMP) {
            CHECK(x.fc_req == 0.0);
            CHECK(std::abs(x.torque_req) <= 0.4 * 250 + 1e-6);
        }
    CHECK(r.distance_km > 20.0);  // vehicle can still complete the trip on the battery
}

TEST(hydrogen_low_enters_limp_mode) {
    auto r = run(h2_low());
    CHECK(has_dtc(r, "P1F03") && first_time(r, "READY -> LIMP") > 0);
}

TEST(fc_power_ramp_respected) {
    auto r = run(nominal());
    for (std::size_t i = 1; i < r.trace.size(); ++i) {
        const double rise = r.trace[i].p.fc_kw - r.trace[i - 1].p.fc_kw;
        CHECK(rise <= 3.0 * 0.1 + 1e-6);  // 3 kW/s, rows every 0.1 s
    }
}

// ---------------- energy management ----------------
TEST(power_follower_is_charge_sustaining) {
    auto r = run(nominal(EmsStrategy::POWER_FOLLOWER));
    CHECK(std::abs(r.soc_end - r.soc_start) <= 0.03);
    CHECK(r.soc_min >= 0.55 && r.soc_max <= 0.65);
}

TEST(thermostat_stays_in_soc_band) {
    auto r = run(nominal(EmsStrategy::THERMOSTAT));
    CHECK(r.soc_min >= 0.45 && r.soc_max <= 0.75);
}

TEST(speed_tracking) {
    auto r = run(nominal());
    CHECK(r.speed_rms_err_kmh < 3.0);
    CHECK(r.distance_km > 20.0);
}
}  // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::string(argv[1]) == "--list") {
        for (const auto& [n, f] : registry()) std::cout << n << '\n';
        return 0;
    }
    int run_count = 0;
    for (const auto& [n, f] : registry()) {
        if (argc > 1 && n != argv[1]) continue;
        const int before = g_fail;
        f();
        ++run_count;
        std::cout << (g_fail == before ? "[PASS] " : "[FAIL] ") << n << '\n';
    }
    if (run_count == 0) { std::cerr << "no test named " << (argc > 1 ? argv[1] : "") << '\n'; return 2; }
    return g_fail == 0 ? 0 : 1;
}
