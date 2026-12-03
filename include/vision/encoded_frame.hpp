#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

namespace vision {

enum class VideoCodec : std::uint8_t {
  H264,
};

struct EncodedFrame {
  VideoCodec codec{VideoCodec::H264};
  std::uint32_t stream_id{0};
  std::uint64_t frame_id{0};

  std::uint64_t pts_ns{0};
  std::uint64_t duration_ns{0};

  bool is_keyframe{false};
  const std::uint8_t* data{nullptr};
  std::size_t size{0};

  std::shared_ptr<void> owner;
};
//一个完整H.264AU

inline bool is_valid(const EncodedFrame& frame) noexcept {
  return frame.codec == VideoCodec::H264 && frame.data != nullptr &&
         frame.size > 0 && frame.owner != nullptr && frame.duration_ns > 0;
}

}  // namespace vision
