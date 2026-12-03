#include "backend/rk3588/rga/uvc_rga.hpp"
namespace vision {
Status UvcRGA::convert(const Frame& src, WritableFrame& dst) {
  if (dst.mutableFrame().desc.format != PixelFormat::NV12) return {StatusCode::NotSupported, "MVP1 normalizes to NV12"};
  return backend_.convert(src, dst.mutableFrame());
}
}
