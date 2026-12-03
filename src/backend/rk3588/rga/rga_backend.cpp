#include "backend/rk3588/rga/rga_backend.hpp"
#include <cstddef>
#include <rga/im2d.hpp>
#include <rga/rga.h>
namespace vision {
namespace {
// 将项目平面描述转换为 RGA 视图：优先 DMA-BUF，否则使用 CPU 虚拟地址。
// stride 的单位在此从字节转换为像素；NV12 的 UV 偏移还决定存储高度。
Result<rga_buffer_t> wrap(const Frame& f, bool writing) {
  const auto& d = f.desc; const auto& p = d.planes[0];
  int format = 0, bpp = 1;
  switch (d.format) {
    case PixelFormat::YUYV: format = RK_FORMAT_YUYV_422; bpp = 2; break;
    case PixelFormat::NV12: format = RK_FORMAT_YCbCr_420_SP; break;
    case PixelFormat::RGB8: format = RK_FORMAT_RGB_888; bpp = 3; break;
    case PixelFormat::BGR8: format = RK_FORMAT_BGR_888; bpp = 3; break;
    default: return {{StatusCode::NotSupported, "RGA input pixel format unsupported"}, {}};
  }
  if (p.offset_bytes || p.stride_bytes % bpp || p.stride_bytes / bpp > 16384)
    return {{StatusCode::NotSupported, "RGA requires representable base plane layout"}, {}};
  size_t hstride = d.height;
  if (d.format == PixelFormat::NV12) {
    const auto& uv = d.planes[1];
    if (uv.buffer_index != p.buffer_index || uv.stride_bytes != p.stride_bytes || uv.offset_bytes % p.stride_bytes ||
        uv.offset_bytes / p.stride_bytes < d.height)
      return {{StatusCode::NotSupported, "NV12 requires contiguous Y/UV planes for this backend"}, {}};
    hstride = uv.offset_bytes / p.stride_bytes;
    if (uv.size_bytes < hstride / 2 * p.stride_bytes) return {{StatusCode::InvalidArgument, "NV12 chroma allocation too small"}, {}};
  }
  if (hstride > 16384) return {{StatusCode::InvalidArgument, "RGA height stride out of range"}, {}};
  const auto& memory = f.buffers[p.buffer_index];
  if (auto* dma = dynamic_cast<IDmaBufAccess*>(memory.get()); dma && dma->dmaBufFd() >= 0)
    return {{}, wrapbuffer_fd_t(dma->dmaBufFd(), d.width, d.height, p.stride_bytes / bpp, hstride, format)};
  auto* host = dynamic_cast<IHostMemoryAccess*>(memory.get());
  if (!host || !host->readData()) return {{StatusCode::NotSupported, "buffer is not RGA importable"}, {}};
  void* ptr = writing ? host->writeData() : const_cast<uint8_t*>(host->readData());
  if (!ptr) return {{StatusCode::NotSupported, "buffer is not writable"}, {}};
  return {{}, wrapbuffer_virtualaddr_t(ptr, d.width, d.height, p.stride_bytes / bpp, hstride, format)};
}
}
Status RgaBackend::convert(const Frame& src, Frame& dst) {
  auto s = validateFrame(src); if (!s.ok()) return s;
  s = validateFrame(dst); if (!s.ok()) return s;
  if (src.completion) { s = src.completion->wait(std::chrono::seconds(2)); if (!s.ok()) return s; }
  auto input = wrap(src, false), output = wrap(dst, true);
  if (!input.ok()) return input.status;
  if (!output.ok()) return output.status;
  im_rect sr{}, dr{}, pr{}; rga_buffer_t pat{};
  auto checked = imcheck_t(*input.value, *output.value, pat, sr, dr, pr, 0);
  if (checked != IM_STATUS_NOERROR && checked != IM_STATUS_SUCCESS)
    return {StatusCode::NotSupported, std::string("RGA layout check: ") + imStrError_t(checked)};
  // IM_SYNC 保证返回时目标像素已完成，调用方可立即提交给 MPP。
  auto result = improcess(*input.value, *output.value, pat, sr, dr, pr, IM_SYNC);
  if (result != IM_STATUS_SUCCESS && result != IM_STATUS_NOERROR)
    return {StatusCode::BackendError, std::string("RGA convert: ") + imStrError_t(result)};
  dst.completion.reset(); return {};
}
}
