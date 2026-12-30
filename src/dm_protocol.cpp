#include "dm_imu/dm_protocol.hpp"

#include <cstring>

#include "dm_imu/dm_crc.hpp"

namespace dm_imu
{

namespace
{

inline bool is_valid_rid(uint8_t raw) noexcept
{
  return raw == static_cast<uint8_t>(Rid::Accel) ||
         raw == static_cast<uint8_t>(Rid::Gyro) ||
         raw == static_cast<uint8_t>(Rid::Euler);
}

inline float unpack_float_le(const uint8_t * ptr) noexcept
{
  uint32_t bits =
    static_cast<uint32_t>(ptr[0]) |
    (static_cast<uint32_t>(ptr[1]) << 8) |
    (static_cast<uint32_t>(ptr[2]) << 16) |
    (static_cast<uint32_t>(ptr[3]) << 24);
  float val = 0.0f;
  std::memcpy(&val, &bits, sizeof(float));
  return val;
}

inline void pack_float_le(uint8_t * ptr, float val) noexcept
{
  uint32_t bits = 0;
  std::memcpy(&bits, &val, sizeof(uint32_t));
  ptr[0] = static_cast<uint8_t>(bits & 0xFFU);
  ptr[1] = static_cast<uint8_t>((bits >> 8) & 0xFFU);
  ptr[2] = static_cast<uint8_t>((bits >> 16) & 0xFFU);
  ptr[3] = static_cast<uint8_t>((bits >> 24) & 0xFFU);
}

}  // namespace

void DmProtocolParser::reset() noexcept
{
  buf_len_ = 0;
}

void DmProtocolParser::reset_stats() noexcept
{
  stats_ = ParserStats{};
}

void DmProtocolParser::append_bytes(const uint8_t * data, size_t len) noexcept
{
  std::memcpy(buf_.data() + buf_len_, data, len);
  buf_len_ += len;
}

void DmProtocolParser::discard_front(size_t count) noexcept
{
  if (count >= buf_len_) {
    buf_len_ = 0;
    return;
  }
  const size_t remaining = buf_len_ - count;
  std::memmove(buf_.data(), buf_.data() + count, remaining);
  buf_len_ = remaining;
}

bool DmProtocolParser::try_decode_at(size_t pos, DmFrame & out) noexcept
{
  const uint8_t * frame = buf_.data() + pos;

  if (frame[kFrameLen - 1] != kFrameTail) {
    return false;
  }

  const uint8_t raw_rid = frame[3];
  if (!is_valid_rid(raw_rid)) {
    return false;
  }

  const uint16_t crc_wire = static_cast<uint16_t>(
    static_cast<uint16_t>(frame[16]) |
    static_cast<uint16_t>(static_cast<uint16_t>(frame[17]) << 8));

  // Primary CRC includes header [0..15]; fallback skips header [2..15].
  const uint16_t crc_with_hdr = dm_crc16(frame, 16);
  if (crc_with_hdr != crc_wire) {
    const uint16_t crc_no_hdr = dm_crc16(frame + 2, 14);
    if (crc_no_hdr != crc_wire) {
      ++stats_.crc_err;
      return false;
    }
  }

  out.rid = static_cast<Rid>(raw_rid);
  out.values[0] = unpack_float_le(frame + 4);
  out.values[1] = unpack_float_le(frame + 8);
  out.values[2] = unpack_float_le(frame + 12);
  return true;
}

std::array<uint8_t, kFrameLen> DmProtocolParser::encode_frame(
  Rid rid,
  const std::array<float, 3> & values,
  bool skip_hdr_in_crc,
  uint8_t flag) noexcept
{
  std::array<uint8_t, kFrameLen> frame{};
  frame[0] = kFrameHeader0;
  frame[1] = kFrameHeader1;
  frame[2] = flag;
  frame[3] = static_cast<uint8_t>(rid);
  pack_float_le(frame.data() + 4, values[0]);
  pack_float_le(frame.data() + 8, values[1]);
  pack_float_le(frame.data() + 12, values[2]);

  const uint16_t crc = skip_hdr_in_crc ?
    dm_crc16(frame.data() + 2, 14) :
    dm_crc16(frame.data(), 16);
  frame[16] = static_cast<uint8_t>(crc & 0xFFU);
  frame[17] = static_cast<uint8_t>((crc >> 8) & 0xFFU);
  frame[18] = kFrameTail;
  return frame;
}

}  // namespace dm_imu
