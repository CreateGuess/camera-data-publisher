#pragma once
#include <optional>
#include <string>
namespace vision {
enum class StatusCode { Ok, InvalidArgument, InvalidState, NotSupported, Timeout,
  Backpressure, DeviceLost, ResourceExhausted, BackendError, InternalError };
struct Status {
  StatusCode code = StatusCode::Ok;
  std::string message;
  bool ok() const noexcept { return code == StatusCode::Ok; }
};
template<class T> struct Result {
  Status status;
  std::optional<T> value;
  bool ok() const noexcept { return status.ok() && value.has_value(); }
};
}
