#pragma once
#include <array>
#include <cstdint>
#include <cstddef>

namespace robot_supervised_control
{
constexpr size_t kNumJoints        = 6;
constexpr size_t kDbProposalSize   = 72;
constexpr size_t kDbFeedbackSize   = 192;
constexpr uint8_t kProtocolVersion = 2;
constexpr double kDegToRad         = 0.017453292519943295;
constexpr double kRadToDeg         = 57.29577951308232;

enum class PlcState : uint16_t {
  Boot = 0, CommWait = 1, Idle = 2, Enabling = 3,
  Ready = 4, Running = 5, Fault = 6, Estop = 7, Lost = 8
};
enum class Decision : uint16_t {
  Pending = 0, Accepted = 1, Rejected = 2, Done = 3, Aborted = 4
};
enum class StateRequest : uint16_t {
  Idle = 0, Run = 1, Reset = 3, Estop = 4
};

constexpr uint8_t RosFlagRequestEnable = 0x01;
constexpr uint8_t RosFlagRequestEstop  = 0x02;
constexpr uint8_t RosFlagProposalValid = 0x04;

constexpr uint8_t PlcFlagAxisEnable  = 0x01;
constexpr uint8_t PlcFlagEstopActive = 0x02;
constexpr uint8_t PlcFlagRosAlive    = 0x04;
constexpr uint8_t PlcFlagPlantFault  = 0x10;
constexpr uint8_t PlcFlagPlantReady  = 0x20;

constexpr uint16_t RejBadState      = 0x0001;
constexpr uint16_t RejSoftLimit     = 0x0002;
constexpr uint16_t RejStepLimit     = 0x0004;
constexpr uint16_t RejVelLimit      = 0x0008;
constexpr uint16_t RejNotBumpless   = 0x0010;
constexpr uint16_t RejStaleSeq      = 0x0020;
constexpr uint16_t RejCrcError      = 0x0040;
constexpr uint16_t RejEstopActive   = 0x0080;
constexpr uint16_t RejFaultActive   = 0x0100;
constexpr uint16_t RejTrackingError = 0x0200;
constexpr uint16_t RejHwLimit       = 0x0400;
constexpr uint16_t RejSwLimit       = 0x0800;

namespace be {
inline void put_u16(uint8_t* p, uint16_t v) { *(p) = uint8_t(v >> 8); *(p + 1) = uint8_t(v); }
inline void put_u32(uint8_t* p, uint32_t v) {
  *(p) = uint8_t(v >> 24); *(p + 1) = uint8_t(v >> 16); *(p + 2) = uint8_t(v >> 8); *(p + 3) = uint8_t(v);
}
inline void put_i32(uint8_t* p, int32_t v) { put_u32(p, static_cast<uint32_t>(v)); }
inline void put_f32(uint8_t* p, float v)   { uint32_t u; __builtin_memcpy(&u, &v, 4); put_u32(p, u); }
inline void put_f64(uint8_t* p, double v)  {
  uint64_t u; __builtin_memcpy(&u, &v, 8);
  *(p)     = uint8_t(u >> 56); *(p + 1) = uint8_t(u >> 48); *(p + 2) = uint8_t(u >> 40); *(p + 3) = uint8_t(u >> 32);
  *(p + 4) = uint8_t(u >> 24); *(p + 5) = uint8_t(u >> 16); *(p + 6) = uint8_t(u >> 8);  *(p + 7) = uint8_t(u);
}

inline uint16_t get_u16(const uint8_t* p) { return uint16_t((uint16_t(*(p)) << 8) | *(p + 1)); }
inline uint32_t get_u32(const uint8_t* p) {
  return (uint32_t(*(p)) << 24) | (uint32_t(*(p + 1)) << 16) | (uint32_t(*(p + 2)) << 8) | *(p + 3);
}
inline int32_t  get_i32(const uint8_t* p) { return static_cast<int32_t>(get_u32(p)); }
inline float    get_f32(const uint8_t* p) { uint32_t u = get_u32(p); float v; __builtin_memcpy(&v, &u, 4); return v; }
inline double   get_f64(const uint8_t* p) {
  uint64_t u = (uint64_t(*(p)) << 56) | (uint64_t(*(p + 1)) << 48) | (uint64_t(*(p + 2)) << 40) | (uint64_t(*(p + 3)) << 32) |
               (uint64_t(*(p + 4)) << 24) | (uint64_t(*(p + 5)) << 16) | (uint64_t(*(p + 6)) << 8)  | *(p + 7);
  double v; __builtin_memcpy(&v, &u, 8); return v;
}
}  // namespace be

uint32_t crc32_ieee(const uint8_t* data, size_t len);

struct ProposalMsg {
  std::array<double, kNumJoints> proposed_pos_deg{};
  uint32_t seq = 0;
  int32_t  hb_echo = 0;
  uint32_t proposal_id = 0;
  uint16_t state_request = 0;
  uint8_t  flags = 0;
  uint16_t session_id = 0;

  void encode(uint8_t* out) const;
  static bool decode(const uint8_t* in, ProposalMsg& out);
};

struct FeedbackMsg {
  std::array<double, kNumJoints> actual_pos_deg{};
  std::array<double, kNumJoints> actual_vel_deg_s{};
  int32_t  plc_heartbeat = 0;
  uint16_t plc_state = 0;
  uint16_t decision = 0;
  uint16_t reject_reason = 0;
  uint32_t ack_proposal_id = 0;
  uint32_t ack_seq = 0;
  uint8_t  plc_flags = 0;
  uint16_t session_id = 0;
  std::array<double, kNumJoints> max_step_deg{};
  float    max_vel_deg_s = 0.0f;

  void encode(uint8_t* out) const;
  static bool decode(const uint8_t* in, FeedbackMsg& out);
};

const char* to_string(PlcState s);
const char* to_string(Decision d);
void reject_reason_strings(uint16_t mask, char* out, size_t cap);

}  // namespace robot_supervised_control
