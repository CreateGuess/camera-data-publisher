#pragma once
#include <vision/frame/memory_handle.hpp>
#include <stdexcept>
namespace vision {
struct Frame {
  FrameDesc desc;
  std::vector<MemoryHandlePtr> buffers;
  std::shared_ptr<ICompletion> completion;
};
using FramePtr = std::shared_ptr<const Frame>;
Status validateFrame(const Frame& frame);
class FramePool;
class WritableFrame {
 public:
  WritableFrame(const WritableFrame&) = delete;
  WritableFrame& operator=(const WritableFrame&) = delete;
  WritableFrame(WritableFrame&&) noexcept = default;
  WritableFrame& operator=(WritableFrame&&) noexcept = default;
  Frame& mutableFrame() {
    if (!frame_) throw std::logic_error("frame already published or moved");
    return *frame_;
  }
  Result<FramePtr> publish() && {
    if (!frame_) return {{StatusCode::InvalidState, "frame already published"}, {}};
    auto status = validateFrame(*frame_);
    if (!status.ok()) return {status, {}};
    FramePtr result = std::move(frame_);
    return {{}, std::move(result)};
  }
 private:
  friend class FramePool;
  explicit WritableFrame(std::shared_ptr<Frame> frame) : frame_(std::move(frame)) {}
  std::shared_ptr<Frame> frame_;
};
}
