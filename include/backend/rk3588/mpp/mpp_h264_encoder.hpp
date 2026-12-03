#pragma once
#include <vision/codec/i_video_encoder.hpp>
#include <vision/core/component_diagnostics.hpp>
namespace vision {
class MppH264Encoder final : public IVideoEncoder, public IComponentDiagnostics {
 public:
  MppH264Encoder();
  ~MppH264Encoder() override;
  Status start(const EncoderConfig&, EncodedFrameCallback) override;
  Status submit(FramePtr) override;
  Status requestKeyframe() override;
  Status flush() override;
  Status stop() override;
  Status status() const;
  uint64_t processingNs() const;
  ComponentDiagnostics diagnostics() const override;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
