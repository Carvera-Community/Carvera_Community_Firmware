#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "CRC16.h"

namespace makera {

enum class ControlAction : uint8_t { none, query, diagnose, halt, stop, keep_alive, feed_hold, feed_resume };

constexpr ControlAction decode_control(uint8_t control) {
  switch (control) {
    case '?':
      return ControlAction::query;
    case '*':
      return ControlAction::diagnose;
    case 'X' - 'A' + 1:
      return ControlAction::halt;
    case 'Y' - 'A' + 1:
      return ControlAction::stop;
    case 'Z' - 'A' + 1:
      return ControlAction::keep_alive;
    case '!':
      return ControlAction::feed_hold;
    case '~':
      return ControlAction::feed_resume;
    default:
      return ControlAction::none;
  }
}

inline bool is_diagnostic_request(const uint8_t* data, std::size_t length) {
  constexpr char command[] = "diagnose";
  constexpr std::size_t command_length = sizeof(command) - 1;
  if (data == nullptr || length < command_length || std::memcmp(data, command, command_length) != 0) return false;
  for (std::size_t i = command_length; i < length; ++i) {
    if (data[i] != ' ' && data[i] != '\t' && data[i] != '\r' && data[i] != '\n') return false;
  }
  return true;
}

ControlAction handle_control(uint8_t control);

// Extracts exact 10-byte PTYPE_CTRL_SINGLE frames out-of-band so realtime
// controls (?, *, !, ~, 0x18, 0x19, 0x1A) bypass the RX ring buffer and
// command_waiting latch. Non-matching bytes are forwarded unchanged in order.
class ControlFrameExtractor {
 public:
  static constexpr std::size_t frame_size = 10;

  void reset() { len_ = 0; }

  template <typename EmitByteFn, typename OnControlFn>
  void feed(uint8_t byte, EmitByteFn&& emit_byte, OnControlFn&& on_control) {
    buf_[len_++] = byte;
    while (len_ > 0) {
      if (!prefix_matches()) {
        emit_and_shift(emit_byte);
        continue;
      }
      if (len_ < frame_size) return;

      const uint16_t expected_crc = crc16::ccitt(&buf_[2], 4);
      const uint16_t actual_crc = (static_cast<uint16_t>(buf_[6]) << 8) | buf_[7];
      const bool footer_ok = buf_[8] == 0x55 && buf_[9] == 0xAA;
      if (footer_ok && actual_crc == expected_crc && decode_control(buf_[5]) != ControlAction::none) {
        const uint8_t ctrl = buf_[5];
        len_ = 0;
        on_control(ctrl);
        return;
      }

      emit_and_shift(emit_byte);
    }
  }

 private:
  bool prefix_matches() const {
    static constexpr uint8_t prefix[5] = {0x86, 0x68, 0x00, 0x04, 0xA1};
    const std::size_t check = len_ < sizeof(prefix) ? len_ : sizeof(prefix);
    for (std::size_t i = 0; i < check; ++i) {
      if (buf_[i] != prefix[i]) return false;
    }
    return true;
  }

  template <typename EmitByteFn>
  void emit_and_shift(EmitByteFn&& emit_byte) {
    emit_byte(buf_[0]);
    --len_;
    for (std::size_t i = 0; i < len_; ++i) {
      buf_[i] = buf_[i + 1];
    }
  }

  uint8_t buf_[frame_size]{};
  uint8_t len_ = 0;
};

}  // namespace makera
