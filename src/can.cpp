#include "vcu/can.hpp"

#include <cmath>

namespace vcu {
namespace {

void put_u16(CanFrame& f, int at, uint16_t v) {
    f.data[static_cast<std::size_t>(at)] = static_cast<uint8_t>(v & 0xFF);
    f.data[static_cast<std::size_t>(at + 1)] = static_cast<uint8_t>(v >> 8);
}
uint16_t get_u16(const CanFrame& f, int at) {
    return static_cast<uint16_t>(f.data[static_cast<std::size_t>(at)] | (f.data[static_cast<std::size_t>(at + 1)] << 8));
}
void put_i16(CanFrame& f, int at, int16_t v) { put_u16(f, at, static_cast<uint16_t>(v)); }
int16_t get_i16(const CanFrame& f, int at) { return static_cast<int16_t>(get_u16(f, at)); }

uint16_t u16(double x) {
    if (x < 0) x = 0;
    if (x > 65535) x = 65535;
    return static_cast<uint16_t>(std::lround(x));
}
int16_t i16(double x) {
    if (x < -32768) x = -32768;
    if (x > 32767) x = 32767;
    return static_cast<int16_t>(std::lround(x));
}
uint8_t u8(double x) {
    if (x < 0) x = 0;
    if (x > 255) x = 255;
    return static_cast<uint8_t>(std::lround(x));
}

CanFrame frame(uint32_t id, uint8_t counter, double t) {
    CanFrame f;
    f.id = id;
    f.dlc = 8;
    f.t = t;
    f.data[7] = counter & 0x0F;
    return f;
}

// Common structural checks for the receiver.
bool structure_ok(const CanFrame& f, uint32_t expected_id, RejectReason& why) {
    if (f.extended) { why = RejectReason::EXTENDED_ID; return false; }
    if (f.id != expected_id) { why = RejectReason::UNKNOWN_ID; return false; }
    if (f.dlc != 8) { why = RejectReason::BAD_DLC; return false; }
    return true;
}
bool in(double v, double lo, double hi) { return v >= lo && v <= hi; }

}  // namespace

std::string to_string(RejectReason r) {
    switch (r) {
        case RejectReason::NONE: return "NONE";
        case RejectReason::UNKNOWN_ID: return "UNKNOWN_ID";
        case RejectReason::EXTENDED_ID: return "EXTENDED_ID";
        case RejectReason::BAD_DLC: return "BAD_DLC";
        case RejectReason::OUT_OF_RANGE: return "OUT_OF_RANGE";
    }
    return "?";
}

// ---------------- encoders ----------------
CanFrame encode(const DriverMsg& m, uint8_t c, double t) {
    auto f = frame(id::DRIVER, c, t);
    f.data[0] = u8(m.accel_pct);
    f.data[1] = u8(m.brake_pct);
    f.data[2] = m.key_on ? 1 : 0;
    f.data[3] = m.gear;
    return f;
}
CanFrame encode(const BmsStatusMsg& m, uint8_t c, double t) {
    auto f = frame(id::BMS_STATUS, c, t);
    put_u16(f, 0, u16(m.pack_v * 10));
    put_i16(f, 2, i16(m.current_a * 10));
    f.data[4] = u8(m.soc * 200);          // 0.5 % per bit
    f.data[5] = u8(m.temp_c + 40);
    f.data[6] = (m.crit_fault ? 1 : 0) | (m.overtemp_warn ? 2 : 0) | (m.cell_uv ? 4 : 0) | (m.cell_ov ? 8 : 0);
    return f;
}
CanFrame encode(const BmsLimitsMsg& m, uint8_t c, double t) {
    auto f = frame(id::BMS_LIMITS, c, t);
    put_u16(f, 0, u16(m.discharge_kw * 10));
    put_u16(f, 2, u16(m.charge_kw * 10));
    return f;
}
CanFrame encode(const FcStatusMsg& m, uint8_t c, double t) {
    auto f = frame(id::FC_STATUS, c, t);
    f.data[0] = static_cast<uint8_t>(m.state);
    put_u16(f, 1, u16(m.net_kw * 10));
    f.data[3] = u8(m.stack_temp_c + 40);
    f.data[4] = u8(m.h2_bar / 2);         // 2 bar per bit
    f.data[5] = m.fault ? 1 : 0;
    return f;
}
CanFrame encode(const DcdcStatusMsg& m, uint8_t c, double t) {
    auto f = frame(id::DCDC_STATUS, c, t);
    put_u16(f, 0, u16(m.out_kw * 10));
    f.data[2] = m.fault ? 1 : 0;
    return f;
}
CanFrame encode(const InvStatusMsg& m, uint8_t c, double t) {
    auto f = frame(id::INV_STATUS, c, t);
    put_i16(f, 0, i16(m.speed_rpm));
    put_i16(f, 2, i16(m.torque_nm * 10));
    put_u16(f, 4, u16(m.dclink_v * 10));
    f.data[6] = m.fault ? 1 : 0;
    return f;
}
CanFrame encode(const FcCmdMsg& m, uint8_t c, double t) {
    auto f = frame(id::VCU_FC_CMD, c, t);
    f.data[0] = m.enable ? 1 : 0;
    put_u16(f, 1, u16(m.power_req_kw * 10));
    return f;
}
CanFrame encode(const DcdcCmdMsg& m, uint8_t c, double t) {
    auto f = frame(id::VCU_DCDC_CMD, c, t);
    f.data[0] = m.enable ? 1 : 0;
    put_u16(f, 1, u16(m.setpoint_kw * 10));
    return f;
}
CanFrame encode(const InvCmdMsg& m, uint8_t c, double t) {
    auto f = frame(id::VCU_INV_CMD, c, t);
    f.data[0] = m.enable ? 1 : 0;
    put_i16(f, 1, i16(m.torque_req_nm * 10));
    return f;
}
CanFrame encode(const ContactorCmdMsg& m, uint8_t c, double t) {
    auto f = frame(id::VCU_CONTACTOR_CMD, c, t);
    f.data[0] = m.precharge ? 1 : 0;
    f.data[1] = m.main ? 1 : 0;
    return f;
}

// ---------------- validating decoders ----------------
std::optional<DriverMsg> decode_driver(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::DRIVER, why)) return std::nullopt;
    DriverMsg m{double(f.data[0]), double(f.data[1]), f.data[2] == 1, f.data[3]};
    if (!in(m.accel_pct, 0, 100) || !in(m.brake_pct, 0, 100) || f.data[2] > 1 || m.gear > 2) {
        why = RejectReason::OUT_OF_RANGE;
        return std::nullopt;
    }
    return m;
}
std::optional<BmsStatusMsg> decode_bms_status(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::BMS_STATUS, why)) return std::nullopt;
    BmsStatusMsg m;
    m.pack_v = get_u16(f, 0) / 10.0;
    m.current_a = get_i16(f, 2) / 10.0;
    m.soc = f.data[4] / 200.0;
    m.temp_c = f.data[5] - 40.0;
    m.crit_fault = f.data[6] & 1;
    m.overtemp_warn = f.data[6] & 2;
    m.cell_uv = f.data[6] & 4;
    m.cell_ov = f.data[6] & 8;
    if (!in(m.pack_v, 0, 600) || !in(m.current_a, -500, 500) || !in(m.soc, 0, 1) || !in(m.temp_c, -40, 120)) {
        why = RejectReason::OUT_OF_RANGE;
        return std::nullopt;
    }
    return m;
}
std::optional<BmsLimitsMsg> decode_bms_limits(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::BMS_LIMITS, why)) return std::nullopt;
    BmsLimitsMsg m{get_u16(f, 0) / 10.0, get_u16(f, 2) / 10.0};
    if (!in(m.discharge_kw, 0, 300) || !in(m.charge_kw, 0, 300)) { why = RejectReason::OUT_OF_RANGE; return std::nullopt; }
    return m;
}
std::optional<FcStatusMsg> decode_fc_status(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::FC_STATUS, why)) return std::nullopt;
    if (f.data[0] > 4) { why = RejectReason::OUT_OF_RANGE; return std::nullopt; }
    FcStatusMsg m{static_cast<FcState>(f.data[0]), get_u16(f, 1) / 10.0, f.data[3] - 40.0, f.data[4] * 2.0, (f.data[5] & 1) != 0};
    if (!in(m.net_kw, 0, 200) || !in(m.stack_temp_c, -40, 120)) { why = RejectReason::OUT_OF_RANGE; return std::nullopt; }
    return m;
}
std::optional<DcdcStatusMsg> decode_dcdc_status(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::DCDC_STATUS, why)) return std::nullopt;
    DcdcStatusMsg m{get_u16(f, 0) / 10.0, (f.data[2] & 1) != 0};
    if (!in(m.out_kw, 0, 200)) { why = RejectReason::OUT_OF_RANGE; return std::nullopt; }
    return m;
}
std::optional<InvStatusMsg> decode_inv_status(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::INV_STATUS, why)) return std::nullopt;
    InvStatusMsg m{double(get_i16(f, 0)), get_i16(f, 2) / 10.0, get_u16(f, 4) / 10.0, (f.data[6] & 1) != 0};
    if (!in(m.speed_rpm, -15000, 15000) || !in(m.torque_nm, -1000, 1000) || !in(m.dclink_v, 0, 600)) {
        why = RejectReason::OUT_OF_RANGE;
        return std::nullopt;
    }
    return m;
}
std::optional<FcCmdMsg> decode_fc_cmd(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::VCU_FC_CMD, why)) return std::nullopt;
    return FcCmdMsg{f.data[0] == 1, get_u16(f, 1) / 10.0};
}
std::optional<DcdcCmdMsg> decode_dcdc_cmd(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::VCU_DCDC_CMD, why)) return std::nullopt;
    return DcdcCmdMsg{f.data[0] == 1, get_u16(f, 1) / 10.0};
}
std::optional<InvCmdMsg> decode_inv_cmd(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::VCU_INV_CMD, why)) return std::nullopt;
    return InvCmdMsg{f.data[0] == 1, get_i16(f, 1) / 10.0};
}
std::optional<ContactorCmdMsg> decode_contactor_cmd(const CanFrame& f, RejectReason& why) {
    if (!structure_ok(f, id::VCU_CONTACTOR_CMD, why)) return std::nullopt;
    return ContactorCmdMsg{f.data[0] == 1, f.data[1] == 1};
}

}  // namespace vcu
