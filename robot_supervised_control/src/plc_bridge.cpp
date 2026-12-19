#include "robot_supervised_control/plc_bridge.hpp"

#include <modbus/modbus.h>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>

namespace robot_supervised_control
{

PlcBridge::~PlcBridge()
{
  disconnect();
}

bool PlcBridge::configure(const PlcConfig & c) noexcept
{
  if (c.ip.empty()) return false;
  if (c.connect_timeout_ms <= 0 || c.recv_timeout_ms <= 0 || c.send_timeout_ms <= 0) return false;
  if (c.reconnect_min_ms <= 0 || c.reconnect_max_ms < c.reconnect_min_ms) return false;
  if (c.proposal_size != 72 || c.feedback_size != 192) return false;

  cfg_ = c;
  backoff_ms_ = c.reconnect_min_ms;
  return true;
}

IoResult PlcBridge::try_connect(Clock::time_point now)
{
  IoResult r;
  if (connected_) return r;
  if (now < next_attempt_) {
    r.status = IoStatus::NotConnected;
    return r;
  }

  if (ctx_ == nullptr) {
    // الاتصال بخادم Modbus TCP في CODESYS على المنفذ 5020
    ctx_ = modbus_new_tcp(cfg_.ip.c_str(), 5020);
    if (ctx_ == nullptr) {
      r.status = IoStatus::ConnectFailed;
      r.error_code = errno;
      schedule_reconnect(now);
      return r;
    }
    modbus_set_response_timeout(
      ctx_, static_cast<uint32_t>(cfg_.recv_timeout_ms / 1000),
      static_cast<uint32_t>((cfg_.recv_timeout_ms % 1000) * 1000));
  }

  if (modbus_connect(ctx_) == -1) {
    r.status = IoStatus::ConnectFailed;
    r.error_code = errno;
    destroy_client();
    schedule_reconnect(now);
    return r;
  }

  connected_ = true;
  backoff_ms_ = cfg_.reconnect_min_ms;
  next_attempt_ = Clock::time_point{};
  reconnect_count_.fetch_add(1, std::memory_order_relaxed);
  return r;
}

void PlcBridge::disconnect() noexcept
{
  if (ctx_ != nullptr) {
    if (connected_) {
      modbus_close(ctx_);
    }
    destroy_client();
  }
  connected_ = false;
}

void PlcBridge::destroy_client() noexcept
{
  if (ctx_ != nullptr) {
    modbus_free(ctx_);
    ctx_ = nullptr;
  }
}

void PlcBridge::schedule_reconnect(Clock::time_point now) noexcept
{
  next_attempt_ = now + std::chrono::milliseconds(backoff_ms_);
  backoff_ms_ = std::min(backoff_ms_ * 2, cfg_.reconnect_max_ms);
}

void PlcBridge::teardown_on_io_error() noexcept
{
  connected_ = false;
  io_error_count_.fetch_add(1, std::memory_order_relaxed);
  if (ctx_ != nullptr) {
    modbus_close(ctx_);
    destroy_client();
  }
  schedule_reconnect(Clock::now());
}

IoResult PlcBridge::read_feedback(uint8_t * buf, size_t len)
{
  IoResult r;
  if (!connected_) {
    r.status = IoStatus::NotConnected;
    return r;
  }
  if (len != cfg_.feedback_size) {
    r.status = IoStatus::InvalidSize;
    return r;
  }

  // قراءة 96 سجل Input Registers (= 192 بايت Big-Endian)
  uint16_t regs[96];
  const int rc = modbus_read_input_registers(ctx_, 0, 96, regs);
  if (rc != 96) {
    r.status = IoStatus::ReadFailed;
    r.error_code = errno;
    teardown_on_io_error();
    return r;
  }

  for (size_t i = 0; i < 96; ++i) {
    buf[i * 2]     = static_cast<uint8_t>((regs[i] >> 8) & 0xFF);
    buf[i * 2 + 1] = static_cast<uint8_t>(regs[i] & 0xFF);
  }
  return r;
}

IoResult PlcBridge::write_proposal(const uint8_t * buf, size_t len)
{
  IoResult r;
  if (!connected_) {
    r.status = IoStatus::NotConnected;
    return r;
  }
  if (len != cfg_.proposal_size) {
    r.status = IoStatus::InvalidSize;
    return r;
  }

  // تحويل 72 بايت Big-Endian إلى 36 سجل Holding Registers وإرسالها
  uint16_t regs[36];
  for (size_t i = 0; i < 36; ++i) {
    regs[i] = static_cast<uint16_t>(
      (static_cast<uint16_t>(buf[i * 2]) << 8) | static_cast<uint16_t>(buf[i * 2 + 1]));
  }

  const int rc = modbus_write_registers(ctx_, 0, 36, regs);
  if (rc != 36) {
    r.status = IoStatus::WriteFailed;
    r.error_code = errno;
    teardown_on_io_error();
    return r;
  }
  return r;
}

void PlcBridge::error_text(int code, char * buf, size_t cap) const noexcept
{
  if (!buf || cap == 0) return;
  if (code == 0) {
    std::snprintf(buf, cap, "OK");
    return;
  }
  std::snprintf(buf, cap, "%s", modbus_strerror(code));
}

}  // namespace robot_supervised_control
