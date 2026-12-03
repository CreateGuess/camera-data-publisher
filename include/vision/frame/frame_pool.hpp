#pragma once
#include <vision/frame/frame.hpp>
#include <vision/core/component_diagnostics.hpp>
namespace vision {
class IFrameAllocator {
 public:
  virtual ~IFrameAllocator() = default;
  virtual Result<std::vector<MemoryHandlePtr>> allocate(const FrameDesc&) = 0;
};
struct FramePoolConfig { uint32_t capacity = 8; };
class IFramePool {
 public:
  virtual ~IFramePool() = default;
  virtual Result<WritableFrame> acquire(const FrameDesc&) = 0;
};
struct FramePoolStats { size_t allocated = 0, in_use = 0, capacity = 0; uint64_t exhausted = 0; };
class FramePool final : public IFramePool, public IComponentDiagnostics {
 public:
  explicit FramePool(std::shared_ptr<IFrameAllocator>, FramePoolConfig = {});
  Result<WritableFrame> acquire(const FrameDesc&) override;
  FramePoolStats stats() const;
  ComponentDiagnostics diagnostics() const override;
 private:
  struct State;
  std::shared_ptr<State> state_;
};
}
