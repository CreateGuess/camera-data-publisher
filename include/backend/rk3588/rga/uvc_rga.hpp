#pragma once
#include <vision/backend/rk3588/i_rga.hpp>
#include "rga_backend.hpp"
namespace vision {
class UvcRGA final : public IRGA {
 public:
  Status convert(const Frame& src, WritableFrame& dst) override;
 private:
  RgaBackend backend_;
};
}
