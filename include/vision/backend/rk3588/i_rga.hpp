#pragma once
#include <vision/frame/frame.hpp>
namespace vision {
class IRGA {
 public:
  virtual ~IRGA() = default;
  virtual Status convert(const Frame& src, WritableFrame& dst) = 0;
};
}
