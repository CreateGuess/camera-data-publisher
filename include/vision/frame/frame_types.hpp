#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
namespace vision {
enum class StreamType { Color, Depth, Infrared, Imu, EncodedVideo };
enum class PixelFormat { Unknown, YUYV, NV12, RGB8, BGR8, MONO8, Z16 };
enum class MemoryType { CpuHost, DmaBuf, MppBuffer, NvBufSurface, VendorBuffer };
enum class TimestampDomain { Unknown, Monotonic, Device };
struct PlaneDesc {
  uint32_t buffer_index = 0;
  size_t offset_bytes = 0, stride_bytes = 0, size_bytes = 0;
};
struct FrameDesc {
  uint32_t camera_id = 0, stream_id = 0;
  StreamType stream_type = StreamType::Color;
  PixelFormat format = PixelFormat::Unknown;
  uint32_t width = 0, height = 0;
  std::vector<PlaneDesc> planes;
  uint64_t frame_id = 0, timestamp_ns = 0;
  TimestampDomain timestamp_domain = TimestampDomain::Unknown;
  uint64_t host_monotonic_ns = 0;
};
}
