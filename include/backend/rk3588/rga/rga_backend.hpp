#pragma once
#include <vision/frame/frame.hpp>
namespace vision {
class RgaBackend {
 public:
  Status convert(const Frame&, Frame&);
};
}
