// CAN frames, demonstration message set and validating codec.
// The identifiers and encodings below are a protocol defined for this
// simulation only; they are not a manufacturer's CAN database.
#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

namespace vcu {

struct CanFrame {
    uint32_t id = 0;
    bool extended = false;
    uint8_t dlc = 8;
    std::array<uint8_t, 8> data{};
    double t = 0.0;  // timestamp [s]
};

// ---- message identifiers ------------------------------------------------
namespace id {
constexpr uint32_t DRIVER = 0x100;      // pedal / brake / key / gear   (10 ms)
constexpr uint32_t BMS_STATUS = 0x200;  // pack V, I, SOC, temp, flags (100 ms)
constexpr uint32_t BMS_LIMITS = 0x201;  // power limits                (100 ms)
constexpr uint32_t FC_STATUS = 0x210;   // fuel-cell state and power   (100 ms)
constexpr uint32_t DCDC_STATUS = 0x220; // DC/DC output                 (50 ms)
constexpr uint32_t INV_STATUS = 0x230;  // motor speed, torque, DC link (10 ms)
constexpr uint32_t VCU_FC_CMD = 0x300;
constexpr uint32_t VCU_DCDC_CMD = 0x301;
constexpr uint32_t VCU_INV_CMD = 0x310;
constexpr uint32_t VCU_CONTACTOR_CMD = 0x320;
}  // namespace id

// ---- decoded signals ----------------------------------------------------
struct DriverMsg { double accel_pct = 0, brake_pct = 0; bool key_on = false; uint8_t gear = 0; };
struct BmsStatusMsg {
    double pack_v = 0, current_a = 0, soc = 0, temp_c = 0;
    bool crit_fault = false, overtemp_warn = false, cell_uv = false, cell_ov = false;
};
struct BmsLimitsMsg { double discharge_kw = 0, charge_kw = 0; };
enum class FcState : uint8_t { OFF = 0, STARTING = 1, RUNNING = 2, SHUTDOWN = 3, FAULT = 4 };
struct FcStatusMsg { FcState state = FcState::OFF; double net_kw = 0, stack_temp_c = 0, h2_bar = 0; bool fault = false; };
struct DcdcStatusMsg { double out_kw = 0; bool fault = false; };
struct InvStatusMsg { double speed_rpm = 0, torque_nm = 0, dclink_v = 0; bool fault = false; };
struct FcCmdMsg { bool enable = false; double power_req_kw = 0; };
struct DcdcCmdMsg { bool enable = false; double setpoint_kw = 0; };
struct InvCmdMsg { bool enable = false; double torque_req_nm = 0; };
struct ContactorCmdMsg { bool precharge = false; bool main = false; };

enum class RejectReason { NONE, UNKNOWN_ID, EXTENDED_ID, BAD_DLC, OUT_OF_RANGE };
std::string to_string(RejectReason r);

// ---- encoders (sender side) ---------------------------------------------
CanFrame encode(const DriverMsg&, uint8_t counter, double t);
CanFrame encode(const BmsStatusMsg&, uint8_t counter, double t);
CanFrame encode(const BmsLimitsMsg&, uint8_t counter, double t);
CanFrame encode(const FcStatusMsg&, uint8_t counter, double t);
CanFrame encode(const DcdcStatusMsg&, uint8_t counter, double t);
CanFrame encode(const InvStatusMsg&, uint8_t counter, double t);
CanFrame encode(const FcCmdMsg&, uint8_t counter, double t);
CanFrame encode(const DcdcCmdMsg&, uint8_t counter, double t);
CanFrame encode(const InvCmdMsg&, uint8_t counter, double t);
CanFrame encode(const ContactorCmdMsg&, uint8_t counter, double t);

// ---- validating decoders (receiver side) --------------------------------
// Each returns the decoded message or sets `why` and returns nullopt.
// Structure (ID type, DLC) and physical ranges are checked.
std::optional<DriverMsg> decode_driver(const CanFrame&, RejectReason& why);
std::optional<BmsStatusMsg> decode_bms_status(const CanFrame&, RejectReason& why);
std::optional<BmsLimitsMsg> decode_bms_limits(const CanFrame&, RejectReason& why);
std::optional<FcStatusMsg> decode_fc_status(const CanFrame&, RejectReason& why);
std::optional<DcdcStatusMsg> decode_dcdc_status(const CanFrame&, RejectReason& why);
std::optional<InvStatusMsg> decode_inv_status(const CanFrame&, RejectReason& why);
std::optional<FcCmdMsg> decode_fc_cmd(const CanFrame&, RejectReason& why);
std::optional<DcdcCmdMsg> decode_dcdc_cmd(const CanFrame&, RejectReason& why);
std::optional<InvCmdMsg> decode_inv_cmd(const CanFrame&, RejectReason& why);
std::optional<ContactorCmdMsg> decode_contactor_cmd(const CanFrame&, RejectReason& why);

inline uint8_t counter_of(const CanFrame& f) { return f.data[7] & 0x0F; }

// ---- virtual bus: FIFO in RAM, every node reads every frame --------------
class VirtualCanBus {
public:
    void send(const CanFrame& f) { pending_.push_back(f); }
    // Moves frames sent during this step to the delivered list.
    void deliver() { delivered_.assign(pending_.begin(), pending_.end()); pending_.clear(); }
    const std::deque<CanFrame>& frames() const { return delivered_; }
    std::size_t total_sent() const { return sent_count_; }
    void count_sent(std::size_t n) { sent_count_ += n; }
private:
    std::deque<CanFrame> pending_, delivered_;
    std::size_t sent_count_ = 0;
};

}  // namespace vcu
