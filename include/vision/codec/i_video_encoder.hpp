#pragma once
#include <vision/frame/frame.hpp>
#include <vision/encoded_frame.hpp>
#include <functional>
namespace vision {
struct EncoderConfig {
  uint32_t width = 640, height = 480, fps_num = 30, fps_den = 1;
  uint32_t bitrate_bps = 2000000, gop = 30;
};
using EncodedFrameCallback = std::function<void(EncodedFrame)>;
class IVideoEncoder {
 public:
  virtual ~IVideoEncoder() = default;
  virtual Status start(const EncoderConfig&, EncodedFrameCallback) = 0;
  virtual Status submit(FramePtr) = 0;
  virtual Status requestKeyframe() = 0;
  virtual Status flush() = 0;
  virtual Status stop() = 0;
};
}
