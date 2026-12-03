#include "backend/rk3588/rga/rk_frame_normalizer.hpp"
#include "backend/rk3588/memory/rk_frame_allocator.hpp"
#include <iostream>
namespace vision {
Result<FramePtr> RkFrameNormalizer::normalize(FramePtr input) {
  if (!input) return {{StatusCode::InvalidArgument, "null normalizer input"}, {}};
  auto status = validateFrame(*input); if (!status.ok()) return {status, {}};
  if (input->completion) { status = input->completion->wait(std::chrono::seconds(2)); if (!status.ok()) return {status, {}}; }
  if (config_.target != PixelFormat::NV12) return {{StatusCode::NotSupported, "MVP1 target must be NV12"}, {}};
  const auto& src = input->desc;
  auto d = makeNv12Desc(config_.width ? config_.width : src.width, config_.height ? config_.height : src.height);
  if (d.planes.empty()) return {{StatusCode::InvalidArgument, "invalid NV12 dimensions"}, {}};
  // 只允许编码器能直接消费的 MPP NV12 布局直通，不能只检查像素格式。
  if (src.format == PixelFormat::NV12 && src.width == d.width && src.height == d.height &&
      src.planes[0].buffer_index == 0 && src.planes[1].buffer_index == 0 && src.planes[0].offset_bytes == 0 &&
      src.planes[0].stride_bytes == d.planes[0].stride_bytes && src.planes[1].stride_bytes == d.planes[1].stride_bytes &&
      src.planes[1].offset_bytes == d.planes[1].offset_bytes &&
      input->buffers[0]->sizeBytes() >= d.planes[1].offset_bytes + d.planes[1].size_bytes &&
      dynamic_cast<RkMemoryHandle*>(input->buffers[0].get())) {
    if (!passthrough_++) std::clog << "NORMALIZER_PATH NV12_passthrough=true rga_called=false\n";
    return {{}, std::move(input)};
  }
  d.camera_id = src.camera_id; d.stream_id = src.stream_id; d.stream_type = src.stream_type;
  d.frame_id = src.frame_id; d.timestamp_ns = src.timestamp_ns; d.timestamp_domain = src.timestamp_domain;
  d.host_monotonic_ns = src.host_monotonic_ns;
  // 其他输入从池申请目标帧，RGA 同步转换后发布只读 FramePtr。
  // 池耗尽交给调用方丢帧；不无限分配，避免下游拥塞导致内存增长。
  auto acquired = pool_.acquire(d); if (!acquired.ok()) return {acquired.status, {}};
  status = rga_.convert(*input, *acquired.value); if (!status.ok()) return {status, {}};
  if (!conversions_++) std::clog << "NORMALIZER_PATH hardware=RGA target=NV12 synchronous=true\n";
  return std::move(*acquired.value).publish();
}
}
