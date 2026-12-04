#include <vector>
#include <algorithm>
#include <turbojpeg.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include "backend/rk3588/memory/rk_frame_allocator.hpp"
#include "backend/rk3588/rga/rk_frame_normalizer.hpp"
#include "backend/rk3588/mpp/mpp_h264_encoder.hpp"
#include "xbus/api/node.hpp"
#include "xbus/simple/simple_publisher.hpp"
// 主线程采集与归一化，编码 worker 顺序编码并发布；两者只共享原子计数。
#include "v4l2_camera.hpp"
#include "camera_publisher.hpp"
#include "publisher_config.hpp"
namespace
{
  using Clock = std::chrono::steady_clock;
  using camera_data::V4L2Camera;
  volatile std::sig_atomic_t interrupted = 0;
  void signal_handler(int) { interrupted = 1; }
  int64_t now_ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count(); }
  void logmsg(const char *fmt, ...)
  {
    va_list a;
    va_start(a, fmt);
    vfprintf(stderr, fmt, a);
    va_end(a);
    fputc('\n', stderr);
  }
  // 独占输入副本：归还 V4L2 缓冲区后，RGA 仍可安全读取这一帧。
  class HostMemory final : public vision::IMemoryHandle, public vision::IHostMemoryAccess
  {
    std::vector<uint8_t> bytes_;

  public:
    explicit HostMemory(size_t n) : bytes_(n) {}
    vision::MemoryType type() const noexcept override { return vision::MemoryType::CpuHost; }
    size_t sizeBytes() const noexcept override { return bytes_.size(); }
    const uint8_t *readData() const noexcept override { return bytes_.data(); }
    uint8_t *writeData() noexcept override { return bytes_.data(); }
  };
  void check(vision::Status s)
  {
    if (!s.ok())
      throw std::runtime_error(s.message);
  }
}
int run_camera_publisher()
{
  try
  {
    // 1. 信号回调只设置标志；清理、等待和通信操作在正常执行路径完成。
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    // 2. 先加载配置并设置依赖库环境
    const auto config_path = camera_data::executableConfigPath();
    const auto settings = camera_data::PublisherConfig::load(config_path);
    settings.applyEnvironment();
    logmsg("配置文件: %s", config_path.string().c_str());
    const int w = settings.integer("CAP_W", 2, 4096);
    const int h = settings.integer("CAP_H", 2, 2160);
    const int fps = settings.integer("CAP_FPS", 1, 60);
    if (w % 2 || h % 2)
      throw std::runtime_error("Width and height must be even");
    const int bitrate = settings.integer("BITRATE_BPS", 10000, 100000000);
    const int gop = settings.integer("GOP", 1, 600);
    const int max_age = settings.integer("MAX_FRAME_AGE_MS", 1, 10000);
    // 3. 打开摄像头设备，协商分辨率、像素格式和帧率
    const auto format = settings.text("CAP_FORMAT");
    if (format != "YUYV" && format != "MJPG")
      throw std::runtime_error("CAP_FORMAT 必须为 YUYV 或 MJPG");
    const bool mjpg = format == "MJPG";
    // 解码句柄由采集线程独占，退出和异常路径自动销毁。
    struct JpegDecoder
    {
      tjhandle handle = nullptr;
      ~JpegDecoder()
      {
        if (handle)
          tjDestroy(handle);
      }
    } decoder;
    if (mjpg && !(decoder.handle = tjInitDecompress()))
      throw std::runtime_error("创建 MJPG 解码器失败");
    V4L2Camera camera;
    if (!camera.open_dev(settings.text("CAMERA_DEVICE"), w, h, fps, mjpg ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV))
      return 1;
    // 4. 连接 xbus Hub
    xbus::NodeOptions options;
    options.name = "camera_data_publisher";
    auto node = xbus::Node::connect(options);
    if (!node)
      throw std::runtime_error("Cannot connect xbus Hub");
    // 5. 创建发布者，设置可见性和消息 schema
    xbus::TopicOptions topic;
    topic.visibility = xbus::Visibility::HubLink;
    topic.schema = xbus::schema::hash("camera.h264.timed@v1");
    xbus::SimplePublisher publisher(*node, settings.text("XBUS_TOPIC"), topic);
    // 6. 广播主题，等待订阅者连接；超时 5 秒。
    if (!publisher.advertise(Clock::now() + std::chrono::seconds(5)))
      throw std::runtime_error("Cannot advertise topic");
    // 7. 池复用对齐 NV12 内存；声明顺序保证编码器先析构，池和发布者后析构。
    vision::FramePool pool(std::make_shared<vision::RkFrameAllocator>(), {8});
    vision::RkFrameNormalizer normalizer({vision::PixelFormat::NV12, uint32_t(w), uint32_t(h)}, pool);
    std::atomic<uint64_t> published{0}, dropped{0};
    bool recovery = false;
    vision::MppH264Encoder encoder;
    vision::EncoderConfig config;
    config.width = w;
    config.height = h;
    config.fps_num = fps;
    config.bitrate_bps = bitrate;
    config.gop = gop;
    // 8. 回调在编码 worker 执行，recovery 仅由该线程访问，无需额外加锁。
    // 发布失败可能破坏后续帧的参考关系，必须等待新的 IDR 再继续发送。
    check(encoder.start(config, [&](vision::EncodedFrame frame)
                        {
    if(recovery && !frame.is_keyframe) { ++dropped; return; }
    if(frame.size>8*1024*1024) throw std::runtime_error("H264 AU exceeds 8 MiB");
    // 一条消息只包含一个完整 Annex-B AU；不附加历史 JPEG 协议头。
    // H26T：24 字节版本化头，序号与源 PTS 为小端 u64。
    std::vector<unsigned char> message(24+frame.size,0);
    message[0]='H';message[1]='2';message[2]='6';message[3]='T';message[4]=1;
    for(unsigned i=0;i<8;++i){message[8+i]=(static_cast<uint64_t>(published)>>(8*i))&255;message[16+i]=(frame.pts_ns>>(8*i))&255;}
    std::copy(frame.data,frame.data+frame.size,message.begin()+24);
    auto buffer=xbus::SharedBuffer::copy_of(message.data(),message.size());
    if(publisher.publish(std::move(buffer))) { ++published; if(frame.is_keyframe) recovery=false; }
    else { ++dropped; recovery=true; encoder.requestKeyframe(); } }));
    auto last_frame = Clock::now(), report = last_frame;
    uint64_t captured = 0;
    uint64_t previous_captured = 0, previous_published = 0, previous_dropped = 0;
    // 9. 采集循环不等待编码完成；内部有界队列满时丢弃尚未编码的原始帧。
    while (!interrupted)
    {
      // 按真实统计间隔计算速率；放在循环入口，丢帧或采集等待也能更新统计。
      const auto now = Clock::now();
      const double seconds = std::chrono::duration<double>(now - report).count();
      if (seconds >= 1.0) {
        const auto sent = published.load();
        const auto lost = dropped.load();
        logmsg("interval=%.2fs capture_fps=%.1f publish_fps=%.1f dropped_per_s=%.1f",
               seconds, double(captured - previous_captured) / seconds,
               double(sent - previous_published) / seconds,
               double(lost - previous_dropped) / seconds);
        previous_captured = captured;
        previous_published = sent;
        previous_dropped = lost;
        report = now;
      }
      check(encoder.status());
      int used = 0;
      int64_t cap = 0, dq = 0;
      uint32_t seq = 0, flags = 0;
      const uint8_t *data = nullptr;
      bool valid = false;
      int r = camera.grab(used, cap, seq, dq, flags, data, valid);
      if (r < 0)
        throw std::runtime_error("Camera stream failed");
      if (r == 0)
      {
        if (Clock::now() - last_frame > std::chrono::seconds(2))
          throw std::runtime_error("Camera timed out");
        continue;
      }
      last_frame = Clock::now();
      if (r == 2)
      {
        ++dropped;
        continue;
      }
      ++captured;
      // bytesperline 可能包含驱动填充，不能用 width*2 代替真实行间隔。
      const size_t stride = mjpg ? size_t(w) * 3 : camera.stride();
      const size_t bytes = stride * size_t(h);
      if (used <= 0 || (!mjpg && size_t(used) < bytes) || now_ns() - cap > int64_t(max_age) * 1000000)
      {
        ++dropped;
        if (!camera.release())
          throw std::runtime_error("QBUF failed");
        continue;
      }
      // 复制后立即 QBUF，减少驱动缓冲区占用；下游不再引用 mmap 数据。
      vision::FrameDesc desc;
      desc.width = w;
      desc.height = h;
      desc.format = mjpg ? vision::PixelFormat::RGB8 : vision::PixelFormat::YUYV;
      desc.frame_id = captured;
      desc.host_monotonic_ns = cap;
      desc.planes = {{0, 0, stride, bytes}};
      auto memory = std::make_shared<HostMemory>(bytes);
      auto raw = std::make_shared<vision::Frame>();
      raw->desc = desc;
      raw->buffers = {memory};
      bool decoded = true;
      if (mjpg)
      {
        // 先检查压缩帧真实尺寸，禁止损坏帧触发缩放或越界输出。
        int jw = 0, jh = 0, subsamp = 0, colorspace = 0;
        decoded = tjDecompressHeader3(decoder.handle, data, used, &jw, &jh, &subsamp, &colorspace) == 0 && jw == w && jh == h;
        if (decoded)
          decoded = tjDecompress2(decoder.handle, data, used, memory->writeData(), w,
                                  int(stride), h, TJPF_RGB, TJFLAG_FASTDCT) == 0;
      }
      else
      {
        std::memcpy(memory->writeData(), data, bytes);
      }
      if (!camera.release())
        throw std::runtime_error("QBUF failed");
      if (!decoded)
      {
        ++dropped;
        continue;
      }
      // RGA 同步完成 YUYV/RGB→NV12；输出位于 MPP 内存，满足编码器布局约束。
      auto nv12 = normalizer.normalize(raw);
      if (!nv12.ok())
      {
        if (nv12.status.code == vision::StatusCode::ResourceExhausted)
        {
          ++dropped;
          continue;
        }
        check(nv12.status);
      }
      if (now_ns() - cap > int64_t(max_age) * 1000000)
      {
        ++dropped;
        continue;
      }
      // submit 成功仅代表任务入队；硬件错误由下一轮 status 或最终 flush 返回。
      auto s = encoder.submit(std::move(*nv12.value));
      if (s.code == vision::StatusCode::Backpressure)
        ++dropped;
      else
        check(s);

    }
    // 10. 停止提交后排空已接收任务，再关闭编码器和 xbus，避免回调访问失效对象。
    auto flushed = encoder.flush();
    auto stopped = encoder.stop();
    check(flushed);
    check(stopped);
    node->shutdown();
    return 0;
  }
  catch (const std::exception &e)
  {
    logmsg("ERROR: %s", e.what());
    return 1;
  }
}
