#pragma once
#include <vision/frame/frame_pool.hpp>
#include <rockchip/mpp_buffer.h>
namespace vision {
class RkMemoryHandle final : public IMemoryHandle, public IHostMemoryAccess, public IDmaBufAccess {
 public:
  explicit RkMemoryHandle(MppBuffer buffer, bool retain = false);
  ~RkMemoryHandle() override;
  MemoryType type() const noexcept override { return MemoryType::MppBuffer; }
  size_t sizeBytes() const noexcept override;
  const uint8_t* readData() const noexcept override;
  uint8_t* writeData() noexcept override;
  int dmaBufFd() const noexcept override;
  MppBuffer buffer() const noexcept { return buffer_; }
 private:
  MppBuffer buffer_ = nullptr;
};
class RkFrameAllocator final : public IFrameAllocator {
 public:
  Result<std::vector<MemoryHandlePtr>> allocate(const FrameDesc&) override;
};
FrameDesc makeNv12Desc(uint32_t width, uint32_t height);
}
