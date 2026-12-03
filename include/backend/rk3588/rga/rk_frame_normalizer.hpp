#pragma once
#include <vision/image/i_frame_normalizer.hpp>
#include "uvc_rga.hpp"
#include <vision/core/component_diagnostics.hpp>
#include <atomic>
namespace vision {
class RkFrameNormalizer final : public IFrameNormalizer, public IComponentDiagnostics {
 public:
  RkFrameNormalizer(NormalizeConfig config, IFramePool& pool) : config_(config), pool_(pool) {}
  Result<FramePtr> normalize(FramePtr) override;
  uint64_t rgaConversions() const { return conversions_.load(); }
  uint64_t passthroughFrames() const { return passthrough_.load(); }
  ComponentDiagnostics diagnostics() const override {
    ComponentDiagnostics d; d.implementation = "rk-rga"; d.hardware = true;
    d.transformed_frames = conversions_.load(); d.passthrough_frames = passthrough_.load();
    d.completed = d.transformed_frames + d.passthrough_frames; return d;
  }
 private:
  NormalizeConfig config_;
  IFramePool& pool_;
  UvcRGA rga_;
  std::atomic<uint64_t> conversions_{0}, passthrough_{0};
};
}
