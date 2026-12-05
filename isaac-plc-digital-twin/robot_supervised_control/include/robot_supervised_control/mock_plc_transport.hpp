#pragma once
// Shared test doubles for the supervised-control tests.
//
// MockTransport behaves like a live PLC: the heartbeat advances on every read,
// feedback is CRC-protected, and the PLC echoes the session_id of the last
// proposal it received. Everything the PLC "reports" can be changed from the
// test thread while the executor's threads are running.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>

#include "robot_supervised_control/plc_transport.hpp"
#include "robot_supervised_control/supervisor_protocol.hpp"

namespace robot_supervised_control
{
namespace test_support
{
// Byte offset of session_id inside the 72-byte DB100 frame (see ProposalMsg::encode).
constexpr size_t kMockSessionOffset = kNumJoints * 8 + 4 + 4 + 4 + 2 + 1 + 1;  // 64

class MockTransport final : public PlcTransport
{
public:
  struct Written
  {
    std::array<uint8_t, kDbProposalSize> bytes{};
    int epoch{0};  // connection counter at the time of the write
  };

  MockTransport()
  {
    fb_.max_step_deg.fill(1.0);
    fb_.max_vel_deg_s = 100.0f;
    fb_.plc_state = static_cast<uint16_t>(PlcState::Ready);
    fb_.plc_flags = PlcFlagAxisEnable;
  }

  // ── PlcTransport ──
  bool configure(const PlcConfig &) noexcept override {return true;}

  IoResult try_connect(Clock::time_point) override
  {
    std::lock_guard<std::mutex> lk(m_);
    IoResult r;
    if (connected_.load()) {return r;}
    if (!allow_connect_) {
      r.status = IoStatus::ConnectFailed;
      r.error_code = -1;
      return r;
    }
    connected_.store(true);
    reconnect_count_.fetch_add(1);
    return r;
  }

  void disconnect() noexcept override {connected_.store(false);}
  bool connected() const noexcept override {return connected_.load();}

  IoResult read_feedback(uint8_t * buf, size_t len) override
  {
    std::lock_guard<std::mutex> lk(m_);
    IoResult r;
    if (!connected_.load()) {r.status = IoStatus::NotConnected; return r;}
    if (len != kDbFeedbackSize) {r.status = IoStatus::InvalidSize; return r;}

    FeedbackMsg fb = fb_;
    if (!freeze_hb_) {++hb_;}
    fb.plc_heartbeat = hb_;
    if (echo_session_ && have_session_) {fb.session_id = last_session_;}
    if (nan_position_) {fb.actual_pos_deg.at(0) = std::numeric_limits<double>::quiet_NaN();}
    fb.encode(buf);
    if (corrupt_) {buf[10] ^= 0x01;}  // flip one payload bit -> CRC mismatch
    reads_.fetch_add(1);
    return r;
  }

  IoResult write_proposal(const uint8_t * buf, size_t len) override
  {
    std::lock_guard<std::mutex> lk(m_);
    IoResult r;
    if (!connected_.load()) {r.status = IoStatus::NotConnected; return r;}
    if (len != kDbProposalSize) {r.status = IoStatus::InvalidSize; return r;}
    Written w;
    std::memcpy(w.bytes.data(), buf, len);
    w.epoch = reconnect_count_.load();
    written_.push_back(w);
    last_session_ = be::get_u16(buf + kMockSessionOffset);
    have_session_ = true;
    return r;
  }

  int reconnect_count() const noexcept override {return reconnect_count_.load();}
  int io_error_count() const noexcept override {return 0;}
  void error_text(int code, char * buf, size_t cap) const noexcept override
  {
    if (buf && cap) {std::snprintf(buf, cap, "mock error %d", code);}
  }

  // ── Link / frame faults ──
  void set_corrupt(bool v) {std::lock_guard<std::mutex> lk(m_); corrupt_ = v;}
  void set_freeze_heartbeat(bool v) {std::lock_guard<std::mutex> lk(m_); freeze_hb_ = v;}
  void set_echo_session(bool v) {std::lock_guard<std::mutex> lk(m_); echo_session_ = v;}
  void set_nan_position(bool v) {std::lock_guard<std::mutex> lk(m_); nan_position_ = v;}
  void set_allow_connect(bool v) {std::lock_guard<std::mutex> lk(m_); allow_connect_ = v;}
  void drop_link() {connected_.store(false);}

  // ── What the PLC reports ──
  void set_max_step_deg(double v) {std::lock_guard<std::mutex> lk(m_); fb_.max_step_deg.fill(v);}
  void set_actual_pos_deg(const std::array<double, kNumJoints> & v)
  {
    std::lock_guard<std::mutex> lk(m_);
    fb_.actual_pos_deg = v;
  }
  // Reported velocity of every axis. With the default max_vel of 100 deg/s,
  // anything above 110 deg/s counts as a velocity violation (limit * 1.1).
  void set_actual_vel_deg_s(double v)
  {
    std::lock_guard<std::mutex> lk(m_);
    fb_.actual_vel_deg_s.fill(v);
  }
  void set_plc_state(PlcState s)
  {
    std::lock_guard<std::mutex> lk(m_);
    fb_.plc_state = static_cast<uint16_t>(s);
  }
  // Raw PlcFlag* bit mask (PlcFlagAxisEnable, PlcFlagEstopActive, ...).
  void set_plc_flags(uint8_t flags)
  {
    std::lock_guard<std::mutex> lk(m_);
    fb_.plc_flags = flags;
  }
  // The PLC's verdict on the last proposal, reported in every feedback frame
  // until changed (the mock does not judge proposals by itself).
  void set_decision(Decision d)
  {
    std::lock_guard<std::mutex> lk(m_);
    fb_.decision = static_cast<uint16_t>(d);
  }
  // Raw Rej* bit mask reported alongside the decision.
  void set_reject_reason(uint16_t mask)
  {
    std::lock_guard<std::mutex> lk(m_);
    fb_.reject_reason = mask;
  }

  // ── What ROS did ──
  // Number of feedback frames the mock has served (counts the reads ROS made).
  uint64_t reads_count() const noexcept {return reads_.load();}

  size_t written_count()
  {
    std::lock_guard<std::mutex> lk(m_);
    return written_.size();
  }

  std::vector<Written> written_since(size_t from)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (from >= written_.size()) {return {};}
    return std::vector<Written>(written_.begin() + static_cast<std::ptrdiff_t>(from), written_.end());
  }

  bool last_written(Written & out)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (written_.empty()) {return false;}
    out = written_.back();
    return true;
  }

  // Decodes the most recent frame ROS sent. False if none, or if it fails CRC.
  bool last_proposal(ProposalMsg & out)
  {
    Written w;
    return last_written(w) && ProposalMsg::decode(w.bytes.data(), out);
  }

private:
  std::mutex m_;
  FeedbackMsg fb_{};
  std::vector<Written> written_;
  int32_t hb_{0};
  uint16_t last_session_{0};
  bool have_session_{false};
  bool corrupt_{false};
  bool freeze_hb_{false};
  bool echo_session_{true};
  bool nan_position_{false};
  bool allow_connect_{true};
  std::atomic<bool> connected_{false};
  std::atomic<int> reconnect_count_{0};
  std::atomic<uint64_t> reads_{0};
};

// ───────────────────────── Frame predicates ─────────────────────────
inline bool decode_frame(const MockTransport::Written & w, ProposalMsg & out)
{
  return ProposalMsg::decode(w.bytes.data(), out);
}

inline bool is_enable(const ProposalMsg & p) {return (p.flags & RosFlagRequestEnable) != 0;}

// Safe proposal: no flags at all, Idle request.
inline bool is_safe(const ProposalMsg & p)
{
  return p.flags == 0 && p.state_request == static_cast<uint16_t>(StateRequest::Idle);
}

inline bool is_estop(const ProposalMsg & p)
{
  return (p.flags & RosFlagRequestEstop) != 0 && !is_enable(p) &&
         p.state_request == static_cast<uint16_t>(StateRequest::Estop);
}

// "The operator is not asking for motion, but the proposal is valid" (Idle / Reset).
inline bool is_valid_idle(const ProposalMsg & p)
{
  return (p.flags & RosFlagProposalValid) != 0 && !is_enable(p) &&
         (p.flags & RosFlagRequestEstop) == 0;
}

// Polls `p` until it returns true or the timeout expires.
template<typename Pred>
bool wait_for(Pred p, std::chrono::milliseconds timeout = std::chrono::milliseconds(2000))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (p()) {return true;}
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return p();
}
}  // namespace test_support
}  // namespace robot_supervised_control