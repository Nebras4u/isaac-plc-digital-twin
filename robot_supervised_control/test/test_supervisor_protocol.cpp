#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>

#include "robot_supervised_control/supervisor_protocol.hpp"

using namespace robot_supervised_control;

namespace robot_supervised_control
{
// Defined in supervisor_protocol.cpp; redeclared so the test does not depend on header exposure.
uint32_t crc32_ieee(const uint8_t * data, size_t len);
}

namespace
{
// ─────────────────────────────────────────────────────────────────────────
// GOLDEN VECTORS: copy these byte-for-byte into the PLC (SCL) test as well.
// Generated with Python: struct.pack(">...") + zlib.crc32. Layout (big-endian):
//   Proposal 72 B: 6xf64 | seq u32 | hb_echo i32 | proposal_id u32 | state_req u16 |
//                  flags u8 | version u8 | session u16 | pad u16 | crc32 u32 (over bytes 0..67)
// ─────────────────────────────────────────────────────────────────────────
constexpr std::array<uint8_t, 72> kGoldenProposal{{
  0x40, 0x25, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x34, 0x40, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x40, 0x46, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00,
  0xC0, 0x56, 0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x2F, 0x80, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x40, 0x66, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x01, 0xE2, 0x40, 0xFF, 0xFF, 0xFF, 0xD6, 0x3A, 0xDE, 0x68, 0xB1,
  0x00, 0x02, 0x03, 0x02, 0xAB, 0xCD, 0x00, 0x00, 0x2A, 0xB3, 0x13, 0x91}};

//   Feedback 192 B: 6xf64 pos | 6xf64 vel | hb i32 | state u16 | decision u16 | reject u16 | pad u16 |
//                   ack_id u32 | ack_seq u32 | flags u8 | version u8 | session u16 |
//                   6xf64 max_step | max_vel f32 | crc32 u32 (over bytes 0..171) | zero padding
constexpr std::array<uint8_t, 192> kGoldenFeedback{{
  0x3F, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x40, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0xC0, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x14, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0xC0, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x40, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x34, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x40, 0x3E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x40, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x49, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x40, 0x4E, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x03, 0x09, 0x00, 0x05, 0x00, 0x01, 0x00, 0x03, 0x00, 0x00,
  0xEE, 0x6B, 0x28, 0x00, 0x00, 0x00, 0x03, 0x78, 0x05, 0x02, 0x55, 0xAA,
  0x3F, 0xFC, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC, 0xCD, 0x3F, 0xFC, 0xCC, 0xCC,
  0xCC, 0xCC, 0xCC, 0xCD, 0x3F, 0xFE, 0x66, 0x66, 0x66, 0x66, 0x66, 0x66,
  0x40, 0x06, 0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x40, 0x05, 0x99, 0x99,
  0x99, 0x99, 0x99, 0x9A, 0x40, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x42, 0xE6, 0x00, 0x00, 0x00, 0x81, 0x2A, 0x84, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};

constexpr size_t kProposalCrcOffset = 68;
constexpr size_t kProposalVersionOffset = 63;
constexpr size_t kFeedbackCrcOffset = 172;
constexpr size_t kFeedbackVersionOffset = 117;

ProposalMsg golden_proposal_fields()
{
  ProposalMsg m;
  m.proposed_pos_deg = {{10.5, -20.25, 45.0, -90.125, 15.75, 180.0}};
  m.seq = 123456;
  m.hb_echo = -42;
  m.proposal_id = 987654321u;
  m.state_request = 2;
  m.flags = 0x03;
  m.session_id = 0xABCD;
  return m;
}

FeedbackMsg golden_feedback_fields()
{
  FeedbackMsg m;
  m.actual_pos_deg = {{1.0, -2.0, 3.0, -4.0, 5.0, -6.0}};
  m.actual_vel_deg_s = {{10.0, 20.0, 30.0, 40.0, 50.0, 60.0}};
  m.plc_heartbeat = 777;
  m.plc_state = 5;
  m.decision = 1;
  m.reject_reason = 0x0003;
  m.ack_proposal_id = 4000000000u;
  m.ack_seq = 888;
  m.plc_flags = 0x05;
  m.session_id = 0x55AA;
  m.max_step_deg = {{1.8, 1.8, 1.9, 2.8, 2.7, 3.5}};
  m.max_vel_deg_s = 115.0f;
  return m;
}

// Recomputes the big-endian CRC after a deliberate edit, so a test can isolate ONE defect.
void refresh_crc(uint8_t * buf, size_t crc_offset)
{
  const uint32_t c = crc32_ieee(buf, crc_offset);
  buf[crc_offset + 0] = static_cast<uint8_t>(c >> 24);
  buf[crc_offset + 1] = static_cast<uint8_t>(c >> 16);
  buf[crc_offset + 2] = static_cast<uint8_t>(c >> 8);
  buf[crc_offset + 3] = static_cast<uint8_t>(c);
}
}  // namespace

// ───────────────────────── CRC ─────────────────────────

TEST(SupervisorProtocolTest, Crc32MatchesStandardCheckValue)
{
  const char * s = "123456789";
  EXPECT_EQ(crc32_ieee(reinterpret_cast<const uint8_t *>(s), 9), 0xCBF43926u);
}

// ───────────────────────── Golden vectors ─────────────────────────

TEST(SupervisorProtocolTest, WireVersionIsTwo)
{
  // The golden frames were generated with version 2. Bumping the protocol
  // version must be a conscious act that regenerates the vectors (and the PLC side).
  ASSERT_EQ(kProtocolVersion, 2);
  ASSERT_EQ(kDbProposalSize, 72u);
  ASSERT_EQ(kDbFeedbackSize, 192u);
}

TEST(SupervisorProtocolTest, GoldenProposalEncodeMatchesBytes)
{
  std::array<uint8_t, kDbProposalSize> buf{};
  golden_proposal_fields().encode(buf.data());
  for (size_t i = 0; i < buf.size(); ++i) {
    EXPECT_EQ(buf.at(i), kGoldenProposal.at(i)) << "byte " << i;
  }
}

TEST(SupervisorProtocolTest, GoldenProposalDecodeMatchesFields)
{
  ProposalMsg out;
  ASSERT_TRUE(ProposalMsg::decode(kGoldenProposal.data(), out));
  const ProposalMsg exp = golden_proposal_fields();
  EXPECT_EQ(out.seq, exp.seq);
  EXPECT_EQ(out.hb_echo, exp.hb_echo);
  EXPECT_EQ(out.proposal_id, exp.proposal_id);
  EXPECT_EQ(out.state_request, exp.state_request);
  EXPECT_EQ(out.flags, exp.flags);
  EXPECT_EQ(out.session_id, exp.session_id);
  for (size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_DOUBLE_EQ(out.proposed_pos_deg.at(i), exp.proposed_pos_deg.at(i));
  }
}

TEST(SupervisorProtocolTest, GoldenFeedbackEncodeMatchesBytes)
{
  std::array<uint8_t, kDbFeedbackSize> buf{};
  golden_feedback_fields().encode(buf.data());
  for (size_t i = 0; i < buf.size(); ++i) {
    EXPECT_EQ(buf.at(i), kGoldenFeedback.at(i)) << "byte " << i;
  }
}

TEST(SupervisorProtocolTest, GoldenFeedbackDecodeMatchesFields)
{
  FeedbackMsg out;
  ASSERT_TRUE(FeedbackMsg::decode(kGoldenFeedback.data(), out));
  const FeedbackMsg exp = golden_feedback_fields();
  EXPECT_EQ(out.plc_heartbeat, exp.plc_heartbeat);
  EXPECT_EQ(out.plc_state, exp.plc_state);
  EXPECT_EQ(out.decision, exp.decision);
  EXPECT_EQ(out.reject_reason, exp.reject_reason);
  EXPECT_EQ(out.ack_proposal_id, exp.ack_proposal_id);
  EXPECT_EQ(out.ack_seq, exp.ack_seq);
  EXPECT_EQ(out.plc_flags, exp.plc_flags);
  EXPECT_EQ(out.session_id, exp.session_id);
  EXPECT_FLOAT_EQ(out.max_vel_deg_s, exp.max_vel_deg_s);
  for (size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_DOUBLE_EQ(out.actual_pos_deg.at(i), exp.actual_pos_deg.at(i));
    EXPECT_DOUBLE_EQ(out.actual_vel_deg_s.at(i), exp.actual_vel_deg_s.at(i));
    EXPECT_DOUBLE_EQ(out.max_step_deg.at(i), exp.max_step_deg.at(i));
  }
}

// ───────────────────────── Round trips ─────────────────────────

TEST(SupervisorProtocolTest, RoundTripProposalV2)
{
  ProposalMsg in;
  in.proposed_pos_deg = {{10.5, -20.25, 45.0, -90.125, 15.75, 180.0}};
  in.seq = 123456;
  in.hb_echo = -42;
  in.proposal_id = 987654321u;
  in.state_request = static_cast<uint16_t>(StateRequest::Run);
  in.flags = RosFlagRequestEnable | RosFlagProposalValid;
  in.session_id = 0xABCD;

  std::array<uint8_t, kDbProposalSize> buf{};
  in.encode(buf.data());

  ProposalMsg out;
  ASSERT_TRUE(ProposalMsg::decode(buf.data(), out));
  EXPECT_EQ(out.seq, in.seq);
  EXPECT_EQ(out.hb_echo, in.hb_echo);
  EXPECT_EQ(out.proposal_id, in.proposal_id);
  EXPECT_EQ(out.state_request, in.state_request);
  EXPECT_EQ(out.flags, in.flags);
  EXPECT_EQ(out.session_id, in.session_id);
  for (size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_DOUBLE_EQ(out.proposed_pos_deg.at(i), in.proposed_pos_deg.at(i));
  }
}

TEST(SupervisorProtocolTest, RoundTripFeedbackV2)
{
  FeedbackMsg in;
  in.actual_pos_deg = {{1.0, -2.0, 3.0, -4.0, 5.0, -6.0}};
  in.actual_vel_deg_s = {{10.0, 20.0, 30.0, 40.0, 50.0, 60.0}};
  in.plc_heartbeat = 777;
  in.plc_state = static_cast<uint16_t>(PlcState::Running);
  in.decision = static_cast<uint16_t>(Decision::Accepted);
  in.reject_reason = RejSoftLimit | RejStepLimit;
  in.ack_proposal_id = 4000000000u;
  in.ack_seq = 888;
  in.plc_flags = PlcFlagAxisEnable | PlcFlagRosAlive;
  in.session_id = 0x55AA;
  in.max_step_deg = {{1.8, 1.8, 1.9, 2.8, 2.7, 3.5}};
  in.max_vel_deg_s = 115.0f;

  std::array<uint8_t, kDbFeedbackSize> buf{};
  in.encode(buf.data());

  FeedbackMsg out;
  ASSERT_TRUE(FeedbackMsg::decode(buf.data(), out));
  EXPECT_EQ(out.plc_heartbeat, in.plc_heartbeat);
  EXPECT_EQ(out.ack_proposal_id, in.ack_proposal_id);
  EXPECT_EQ(out.session_id, in.session_id);
  EXPECT_FLOAT_EQ(out.max_vel_deg_s, in.max_vel_deg_s);
}

// ───────────────────────── Corruption detection ─────────────────────────

TEST(SupervisorProtocolTest, DetectEverySingleBitFlipInProposal)
{
  auto buf = kGoldenProposal;
  for (size_t byte = 0; byte < kProposalCrcOffset + 4; ++byte) {
    for (int bit = 0; bit < 8; ++bit) {
      buf.at(byte) ^= static_cast<uint8_t>(1u << bit);
      ProposalMsg out;
      EXPECT_FALSE(ProposalMsg::decode(buf.data(), out)) << "byte " << byte << " bit " << bit;
      buf.at(byte) ^= static_cast<uint8_t>(1u << bit);
    }
  }
}

TEST(SupervisorProtocolTest, DetectEverySingleBitFlipInFeedback)
{
  auto buf = kGoldenFeedback;
  for (size_t byte = 0; byte < kFeedbackCrcOffset + 4; ++byte) {
    for (int bit = 0; bit < 8; ++bit) {
      buf.at(byte) ^= static_cast<uint8_t>(1u << bit);
      FeedbackMsg out;
      EXPECT_FALSE(FeedbackMsg::decode(buf.data(), out)) << "byte " << byte << " bit " << bit;
      buf.at(byte) ^= static_cast<uint8_t>(1u << bit);
    }
  }
}

TEST(SupervisorProtocolTest, RejectsWrongProtocolVersionEvenWithValidCrc)
{
  auto p = kGoldenProposal;
  p.at(kProposalVersionOffset) = 3;
  refresh_crc(p.data(), kProposalCrcOffset);
  ProposalMsg po;
  EXPECT_FALSE(ProposalMsg::decode(p.data(), po));

  auto f = kGoldenFeedback;
  f.at(kFeedbackVersionOffset) = 3;
  refresh_crc(f.data(), kFeedbackCrcOffset);
  FeedbackMsg fo;
  EXPECT_FALSE(FeedbackMsg::decode(f.data(), fo));
}

TEST(SupervisorProtocolTest, AllZeroFrameIsRejected)
{
  // An empty DB (PLC just booted, wrong DB number) must never decode as a valid frame.
  std::array<uint8_t, kDbProposalSize> zp{};
  std::array<uint8_t, kDbFeedbackSize> zf{};
  ProposalMsg po;
  FeedbackMsg fo;
  EXPECT_FALSE(ProposalMsg::decode(zp.data(), po));
  EXPECT_FALSE(FeedbackMsg::decode(zf.data(), fo));
}
