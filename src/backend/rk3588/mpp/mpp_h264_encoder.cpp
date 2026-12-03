#include "backend/rk3588/mpp/mpp_h264_encoder.hpp"
#include "backend/rk3588/memory/rk_frame_allocator.hpp"
#include "codec/async_worker.hpp"
#include <rockchip/rk_mpi.h>
#include <rockchip/rk_venc_cfg.h>
#include <rockchip/mpp_packet.h>
#include <atomic>
#include <iostream>
namespace vision {
// 每个实例拥有一个 MPP 上下文和一个有界工作线程。
// submit 只入队；encode 与输出回调在同一 worker 顺序执行。
// 输入 FramePtr 持有 NV12 内存，直到当前编码任务及回调结束才释放。
struct MppH264Encoder::Impl {
  MppCtx ctx = nullptr; MppApi* api = nullptr;
  EncoderConfig config; EncodedFrameCallback callback;
  detail::AsyncWorker<FramePtr> worker;
  std::atomic<bool> keyframe{false};
  uint64_t origin = 0, last_pts = 0; bool first = true;
  ~Impl() { worker.stop(); if (ctx) mpp_destroy(ctx); }
  Status encode(FramePtr input) {
    auto valid = validateFrame(*input); if (!valid.ok()) return valid;
    if (input->completion) { valid = input->completion->wait(std::chrono::seconds(2)); if (!valid.ok()) return valid; }
    const auto& d = input->desc;
    // 格式相同不代表布局相同：stride、UV 偏移和内存类型都必须匹配。
    auto expected = makeNv12Desc(config.width, config.height);
    if (d.format != PixelFormat::NV12 || d.width != config.width || d.height != config.height ||
        d.planes[0].offset_bytes || d.planes[0].buffer_index != d.planes[1].buffer_index ||
        d.planes[0].stride_bytes != expected.planes[0].stride_bytes || d.planes[1].stride_bytes != expected.planes[1].stride_bytes ||
        d.planes[1].offset_bytes != expected.planes[1].offset_bytes || !d.host_monotonic_ns)
      return {StatusCode::InvalidArgument, "encoder requires stable aligned NV12 and host timestamp"};
    auto* memory = dynamic_cast<RkMemoryHandle*>(input->buffers[d.planes[0].buffer_index].get());
    if (!memory) return {StatusCode::NotSupported, "encoder expects MPP-owned NV12 memory"};
    if (memory->sizeBytes() < expected.planes[1].offset_bytes + expected.planes[1].size_bytes)
      return {StatusCode::InvalidArgument, "encoder input allocation does not cover aligned NV12 storage"};
    if (keyframe.exchange(false) && api->control(ctx, MPP_ENC_SET_IDR_FRAME, nullptr) != MPP_OK)
      return {StatusCode::BackendError, "MPP keyframe request failed"};
    // 以首帧为时间原点；对异常或重复输入时间戳做递增修正。
    if (first) origin = d.host_monotonic_ns;
    uint64_t pts = d.host_monotonic_ns >= origin ? d.host_monotonic_ns - origin : 0;
    if (!first && pts <= last_pts) pts = last_pts + 1;
    first = false; last_pts = pts;
    MppFrame frame = nullptr; mpp_frame_init(&frame);
    mpp_frame_set_width(frame, config.width); mpp_frame_set_height(frame, config.height);
    mpp_frame_set_hor_stride(frame, d.planes[0].stride_bytes);
    mpp_frame_set_ver_stride(frame, d.planes[1].offset_bytes / d.planes[0].stride_bytes);
    mpp_frame_set_fmt(frame, MPP_FMT_YUV420SP); mpp_frame_set_pts(frame, pts / 1000);
    mpp_frame_set_buffer(frame, memory->buffer());
    auto put = api->encode_put_frame(ctx, frame); mpp_frame_deinit(&frame);
    if (put != MPP_OK) return {StatusCode::BackendError, "MPP encode_put_frame failed"};
    // MPP 可能将一帧拆成多个 packet，收齐 EOI 后才对外回调一个完整 AU。
    auto bytes = std::make_shared<std::vector<uint8_t>>();
    bool complete = false;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!complete && std::chrono::steady_clock::now() < deadline) {
      MppPacket packet = nullptr;
      if (api->encode_get_packet(ctx, &packet) != MPP_OK || !packet) return {StatusCode::Timeout, "MPP encode_get_packet timeout"};
      auto* begin = static_cast<uint8_t*>(mpp_packet_get_pos(packet));
      auto size = mpp_packet_get_length(packet);
      if (size > 16 * 1024 * 1024 || bytes->size() > 16 * 1024 * 1024 - size) { mpp_packet_deinit(&packet); return {StatusCode::BackendError, "encoded AU too large"}; }
      bytes->insert(bytes->end(), begin, begin + size);
      complete = !mpp_packet_is_partition(packet) || mpp_packet_is_eoi(packet);
      mpp_packet_deinit(&packet);
    }
    if (!complete || bytes->empty()) return {StatusCode::BackendError, "MPP returned incomplete AU"};
    // 扫描 Annex-B 起始码后的 NAL 类型：5 为 IDR，1/5 表示图像数据。
    // 启动时设置每个 IDR 重复 SPS/PPS，方便接收端重新建立解码状态。
    bool idr = false, vcl = false;
    for (size_t i = 0; i + 3 < bytes->size(); ++i) {
      if ((*bytes)[i] || (*bytes)[i+1]) continue;
      size_t offset = (*bytes)[i+2] == 1 ? i+3 : (i+4 < bytes->size() && !(*bytes)[i+2] && (*bytes)[i+3] == 1 ? i+4 : 0);
      if (offset) { int nal = (*bytes)[offset] & 31; idr |= nal == 5; vcl |= nal == 1 || nal == 5; }
    }
    if (!vcl) return {StatusCode::BackendError, "MPP packet is not a complete picture AU"};
    EncodedFrame output; output.frame_id = d.frame_id; output.stream_id = d.stream_id;
    output.pts_ns = pts; output.duration_ns = 1000000000ULL * config.fps_den / config.fps_num;
    output.is_keyframe = idr; output.data = bytes->data(); output.size = bytes->size(); output.owner = bytes;
    callback(std::move(output)); return {};
  }
};
MppH264Encoder::MppH264Encoder() : impl_(std::make_unique<Impl>()) {}
MppH264Encoder::~MppH264Encoder() { stop(); }
Status MppH264Encoder::start(const EncoderConfig& c, EncodedFrameCallback callback) {
  if (impl_->ctx) return {StatusCode::InvalidState, "encoder already started"};
  if (makeNv12Desc(c.width,c.height).planes.empty() || !c.fps_num || !c.fps_den || !c.gop || !c.bitrate_bps ||
      c.bitrate_bps > 100000000 || c.fps_num > 240 * uint64_t(c.fps_den) || !callback)
    return {StatusCode::InvalidArgument, "invalid encoder configuration"};
  auto& i = *impl_; i.config = c; i.callback = std::move(callback); i.first = true;
  auto fail = [&] { if (i.ctx) mpp_destroy(i.ctx); i.ctx = nullptr; return Status{StatusCode::BackendError, "MPP H264 encoder initialization/configuration failed"}; };
  if (mpp_create(&i.ctx,&i.api) != MPP_OK || mpp_init(i.ctx,MPP_CTX_ENC,MPP_VIDEO_CodingAVC) != MPP_OK) return fail();
  RK_S64 timeout = 1000;
  if (i.api->control(i.ctx,MPP_SET_OUTPUT_TIMEOUT,&timeout) != MPP_OK || i.api->control(i.ctx,MPP_SET_INPUT_TIMEOUT,&timeout) != MPP_OK) return fail();
  // CBR、固定帧率和 GOP；Baseline 禁用 CABAC 与 8x8 变换。
  // Level 5.2 仍需结合实际尺寸、帧率和接收端能力验证。
  MppEncCfg cfg = nullptr; mpp_enc_cfg_init(&cfg);
  auto set = [&](const char* key, RK_S32 value) {
    const auto ret = mpp_enc_cfg_set_s32(cfg,key,value);
    if (ret != MPP_OK) std::clog << "MPP_CONFIG_ERROR key=" << key << " ret=" << ret << '\n';
    return ret == MPP_OK;
  };
  bool ok = i.api->control(i.ctx,MPP_ENC_GET_CFG,cfg) == MPP_OK;
  auto d = makeNv12Desc(c.width,c.height);
  ok &= set("prep:width",c.width); ok &= set("prep:height",c.height);
  ok &= set("prep:hor_stride",d.planes[0].stride_bytes); ok &= set("prep:ver_stride",d.planes[1].offset_bytes/d.planes[0].stride_bytes);
  ok &= set("prep:format",MPP_FMT_YUV420SP); ok &= set("rc:mode",MPP_ENC_RC_MODE_CBR);
  ok &= set("rc:fps_in_flex",0); ok &= set("rc:fps_in_num",c.fps_num); ok &= set("rc:fps_in_denorm",c.fps_den);
  ok &= set("rc:fps_out_flex",0); ok &= set("rc:fps_out_num",c.fps_num); ok &= set("rc:fps_out_denorm",c.fps_den);
  ok &= set("rc:bps_target",c.bitrate_bps); ok &= set("rc:bps_max",c.bitrate_bps*17/16); ok &= set("rc:bps_min",c.bitrate_bps*15/16);
  ok &= set("rc:gop",c.gop); ok &= set("codec:type",MPP_VIDEO_CodingAVC); ok &= set("h264:profile",66);
  ok &= set("h264:level",52); ok &= set("h264:cabac_en",0); ok &= set("h264:trans8x8",0);
  if (ok) ok = i.api->control(i.ctx,MPP_ENC_SET_CFG,cfg) == MPP_OK;
  mpp_enc_cfg_deinit(cfg);
  MppEncHeaderMode mode = MPP_ENC_HEADER_MODE_EACH_IDR;
  ok &= i.api->control(i.ctx,MPP_ENC_SET_HEADER_MODE,&mode) == MPP_OK;
  if (!ok) return fail();
  std::clog << "ENCODER_PATH hardware=MPP_H264 profile=baseline size=" << c.width << 'x' << c.height << '\n';
  return i.worker.start([&i](FramePtr f) { return i.encode(std::move(f)); });
}
Status MppH264Encoder::submit(FramePtr frame) { if (!frame) return {StatusCode::InvalidArgument, "null encoder input"}; return impl_->worker.submit(std::move(frame)); }
Status MppH264Encoder::requestKeyframe() { impl_->keyframe = true; return {}; }
Status MppH264Encoder::flush() { return impl_->worker.flush(); }
Status MppH264Encoder::stop() { auto s = impl_->worker.stop(); if (impl_->ctx) { mpp_destroy(impl_->ctx); impl_->ctx = nullptr; } return s; }
Status MppH264Encoder::status() const { return impl_->worker.status(); }
uint64_t MppH264Encoder::processingNs() const { return impl_->worker.processingNs(); }
ComponentDiagnostics MppH264Encoder::diagnostics() const {
  return impl_->worker.diagnostics("mpp-h264", true);
}
}
