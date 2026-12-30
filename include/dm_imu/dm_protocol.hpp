#ifndef DM_IMU__DM_PROTOCOL_HPP_
#define DM_IMU__DM_PROTOCOL_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

namespace dm_imu
{

inline constexpr uint8_t kFrameHeader0 = 0x55;
inline constexpr uint8_t kFrameHeader1 = 0xAA;
inline constexpr uint8_t kFrameTail = 0x0A;
inline constexpr size_t kFrameLen = 19;

enum class Rid : uint8_t
{
  Accel = 0x01,
  Gyro = 0x02,
  Euler = 0x03
};

struct DmFrame
{
  Rid rid{Rid::Euler};
  std::array<float, 3> values{0.0f, 0.0f, 0.0f};
};

struct ParserStats
{
  uint64_t ok{0};
  uint64_t crc_err{0};
  uint64_t short_buf{0};
  uint64_t no_hdr{0};
};

/// Zero-allocation streaming parser for DM IMU 19-byte binary frames:
/// [0..1]=0x55,0xAA | [2]=flag | [3]=RID | [4..15]=3*float32(LE) | [16..17]=CRC16(LE) | [18]=0x0A
class DmProtocolParser
{
public:
  static constexpr size_t kBufferCapacity = 4096;

  DmProtocolParser() noexcept = default;

  /// Reset internal accumulation buffer (preserves stats unless reset_stats is called).
  void reset() noexcept;

  /// Reset parser statistics counters.
  void reset_stats() noexcept;

  /// Feed raw bytes and invoke `on_frame(const DmFrame&)` for each decoded valid frame.
  /// Performs zero heap allocations, safe for real-time threads.
  template<typename Callback>
  size_t feed(const uint8_t * data, size_t len, Callback && on_frame) noexcept
  {
    if (data == nullptr || len == 0) {
      return 0;
    }

    size_t total_frames = 0;
    size_t offset = 0;

    while (offset < len) {
      const size_t space = kBufferCapacity - buf_len_;
      if (space == 0) {
        // Buffer full without valid frame; retain last byte for split-header detection.
        buf_[0] = buf_[buf_len_ - 1];
        buf_len_ = 1;
      }

      const size_t to_copy = (len - offset < kBufferCapacity - buf_len_) ?
        (len - offset) : (kBufferCapacity - buf_len_);
      append_bytes(data + offset, to_copy);
      offset += to_copy;

      total_frames += parse_buffer(on_frame);
    }

    return total_frames;
  }

  /// Build a valid 19-byte wire frame (useful for testing/simulation).
  static std::array<uint8_t, kFrameLen> encode_frame(
    Rid rid,
    const std::array<float, 3> & values,
    bool skip_hdr_in_crc = false,
    uint8_t flag = 0x01) noexcept;

  const ParserStats & stats() const noexcept {return stats_;}
  size_t buffered_bytes() const noexcept {return buf_len_;}

private:
  void append_bytes(const uint8_t * data, size_t len) noexcept;
  void discard_front(size_t count) noexcept;
  bool try_decode_at(size_t pos, DmFrame & out) noexcept;

  template<typename Callback>
  size_t parse_buffer(Callback && on_frame) noexcept
  {
    size_t frames_parsed = 0;
    size_t search_start = 0;

    while (true) {
      size_t hdr_pos = buf_len_;
      for (size_t i = search_start; i + 1 < buf_len_; ++i) {
        if (buf_[i] == kFrameHeader0 && buf_[i + 1] == kFrameHeader1) {
          hdr_pos = i;
          break;
        }
      }

      if (hdr_pos == buf_len_) {
        // No header found; keep only the trailing byte in case it's 0x55.
        if (buf_len_ > 0) {
          buf_[0] = buf_[buf_len_ - 1];
          buf_len_ = 1;
          ++stats_.no_hdr;
        }
        break;
      }

      if (buf_len_ - hdr_pos < kFrameLen) {
        // Partial frame at tail: shift it to the start of the buffer.
        if (hdr_pos > 0) {
          discard_front(hdr_pos);
        }
        ++stats_.short_buf;
        break;
      }

      DmFrame frame;
      if (try_decode_at(hdr_pos, frame)) {
        ++stats_.ok;
        ++frames_parsed;
        on_frame(frame);
        discard_front(hdr_pos + kFrameLen);
        search_start = 0;
      } else {
        search_start = hdr_pos + 1;
      }
    }

    return frames_parsed;
  }

  std::array<uint8_t, kBufferCapacity> buf_{};
  size_t buf_len_{0};
  ParserStats stats_{};
};

}  // namespace dm_imu

#endif  // DM_IMU__DM_PROTOCOL_HPP_
