#pragma once
#include <vision/core/status.hpp>
#include <vision/frame/frame_types.hpp>
#include <chrono>
#include <memory>
namespace vision {
class IMemoryHandle {
 public:
  virtual ~IMemoryHandle() = default;
  virtual MemoryType type() const noexcept = 0;
  virtual size_t sizeBytes() const noexcept = 0;
};
using MemoryHandlePtr = std::shared_ptr<IMemoryHandle>;
class ICompletion {
 public:
  virtual ~ICompletion() = default;
  virtual bool ready() const noexcept = 0;
  virtual Status wait(std::chrono::milliseconds timeout) = 0;
};
// Optional capabilities: generic consumers never assume all handles are CPU-mappable or FD-backed.
class IHostMemoryAccess {
 public:
  virtual ~IHostMemoryAccess() = default;
  virtual const uint8_t* readData() const noexcept = 0;
  virtual uint8_t* writeData() noexcept = 0;
};
class IDmaBufAccess {
 public:
  virtual ~IDmaBufAccess() = default;
  virtual int dmaBufFd() const noexcept = 0; // borrowed; never close
};
}
