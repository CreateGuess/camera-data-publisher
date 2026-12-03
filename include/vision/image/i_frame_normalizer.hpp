#pragma once
#include <vision/frame/frame_pool.hpp>
namespace vision {
struct NormalizeConfig { PixelFormat target = PixelFormat::NV12; uint32_t width = 0, height = 0; };
class IFrameNormalizer {
 public:
  virtual ~IFrameNormalizer() = default;
  virtual Result<FramePtr> normalize(FramePtr) = 0;
};
}
