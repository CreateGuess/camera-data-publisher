#include "backend/rk3588/memory/rk_frame_allocator.hpp"
#include <algorithm>
#include <limits>
namespace vision {
RkMemoryHandle::RkMemoryHandle(MppBuffer b, bool retain) : buffer_(b) { if (retain) mpp_buffer_inc_ref(buffer_); }
RkMemoryHandle::~RkMemoryHandle() { if (buffer_) mpp_buffer_put(buffer_); }
size_t RkMemoryHandle::sizeBytes() const noexcept { return mpp_buffer_get_size(buffer_); }
const uint8_t* RkMemoryHandle::readData() const noexcept { return static_cast<const uint8_t*>(mpp_buffer_get_ptr(buffer_)); }
uint8_t* RkMemoryHandle::writeData() noexcept { return static_cast<uint8_t*>(mpp_buffer_get_ptr(buffer_)); }
int RkMemoryHandle::dmaBufFd() const noexcept { return mpp_buffer_get_fd(buffer_); }
// 有效宽高保持不变，存储行宽/行数向上对齐到 16；UV 紧接整个 Y 存储区。
FrameDesc makeNv12Desc(uint32_t width, uint32_t height) {
  FrameDesc d; d.width = width; d.height = height; d.format = PixelFormat::NV12;
  if (!width || !height || width > 8192 || height > 8192 || width % 2 || height % 2) return d;
  size_t stride = (size_t(width) + 15) & ~size_t(15);
  size_t rows = (size_t(height) + 15) & ~size_t(15);
  d.planes = {{0, 0, stride, stride * rows}, {0, stride * rows, stride, stride * rows / 2}};
  return d;
}
// 按每个 buffer_index 的最大平面结束位置分配，检查整数溢出和容量上限。
// RkMemoryHandle 接管引用，最后一个持有者析构时归还 MppBuffer。
Result<std::vector<MemoryHandlePtr>> RkFrameAllocator::allocate(const FrameDesc& d) {
  if (d.planes.empty() || d.planes.size() > 4) return {{StatusCode::InvalidArgument, "invalid allocation planes"}, {}};
  std::vector<size_t> sizes;
  for (auto p : d.planes) {
    if (p.buffer_index > 3 || p.offset_bytes > std::numeric_limits<size_t>::max() - p.size_bytes)
      return {{StatusCode::InvalidArgument, "allocation overflow/index"}, {}};
    if (sizes.size() <= p.buffer_index) sizes.resize(p.buffer_index + 1);
    sizes[p.buffer_index] = std::max(sizes[p.buffer_index], p.offset_bytes + p.size_bytes);
  }
  std::vector<MemoryHandlePtr> buffers;
  for (auto bytes : sizes) {
    if (!bytes || bytes > 256 * 1024 * 1024) return {{StatusCode::InvalidArgument, "invalid allocation size"}, {}};
    MppBuffer buffer = nullptr;
    if (mpp_buffer_get(nullptr, &buffer, bytes) != MPP_OK) return {{StatusCode::ResourceExhausted, "MPP buffer allocation failed"}, {}};
    buffers.push_back(std::make_shared<RkMemoryHandle>(buffer));
  }
  return {{}, std::move(buffers)};
}
}
