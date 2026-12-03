#pragma once
#include <vision/core/status.hpp>
#include <cstddef>
#include <cstdint>
#include <string>
namespace vision {
// Value snapshot: callers never inspect vendor objects or retain internal locks.
struct ComponentDiagnostics {
  std::string implementation;
  bool hardware = false;
  Status status;
  uint64_t submitted = 0, completed = 0, rejected = 0, processing_ns = 0;
  uint64_t transformed_frames = 0, passthrough_frames = 0;
  size_t allocated_buffers = 0, buffers_in_use = 0, buffer_capacity = 0;
};
class IComponentDiagnostics {
 public:
  virtual ~IComponentDiagnostics() = default;
  // Thread-safe snapshot, including while the component processes frames.
  virtual ComponentDiagnostics diagnostics() const = 0;
};
}
