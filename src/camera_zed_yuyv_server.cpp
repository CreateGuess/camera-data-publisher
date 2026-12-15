#include "video_settings.hpp"
#include <algorithm>
#include <turbojpeg.h>
#include <linux/videodev2.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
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
  // 单调时钟
  using Clock = std::chrono::steady_clock;
  using camera_data::V4L2Camera;

  // 定义退出标志
  volatile std::sig_atomic_t interrupted = 0;
  /** @brief 信号上下文只写标志，不执行日志、加锁或设备清理。 */
  void signal_handler(int) { interrupted = 1; }

  /** @brief 返回本机单调时钟纳秒，仅用于帧龄计算，不用于跨机时钟比较。 */
  int64_t now_ns()
  {
    // 读取当前单调时钟；取得距该时钟起点的时间；转换为纳秒；取出整数值
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
  }

  /** @brief 将一条格式化诊断写入标准错误；由正常线程上下文调用。 */
  void logmsg(const char *fmt, ...)
  {
    // 1. 定义可变参数列表
    va_list a;
    // 2. 初始化可变参数列表，从 fmt 开始读取参数
    va_start(a, fmt);
    // 3. 将格式化的字符串写入标准错误流
    vfprintf(stderr, fmt, a);
    // 4. 结束参数列表的使用，清理资源
    va_end(a);
    // 5. 输出换行符
    fputc('\n', stderr);
  }

  /**
   * @brief 定义一个CPU内存对象，同时实现两个接口：
   *  - IMemoryHandle：提供内存类型和大小信息
   *  - IHostMemoryAccess：提供CPU读写地址
   */
  class HostMemory final : public vision::IMemoryHandle, public vision::IHostMemoryAccess
  {
    std::vector<uint8_t> bytes_;

  public:
    explicit HostMemory(size_t n) : bytes_(n) {}
    // 告诉下游这块内存属于CPU主机内存
    vision::MemoryType type() const noexcept override { return vision::MemoryType::CpuHost; }
    // 返回内存大小（字节数）
    size_t sizeBytes() const noexcept override { return bytes_.size(); }
    // 返回指向内存数据的只读指针
    const uint8_t *readData() const noexcept override { return bytes_.data(); }
    // 返回指向内存数据的可写指针
    uint8_t *writeData() noexcept override { return bytes_.data(); }
  };

  /** @brief 将底层失败状态转为异常，让当前采集作用域统一释放资源。 */
  void check(vision::Status s)
  {
    if (!s.ok())
      throw std::runtime_error(s.message);
  }

  /**
   * @brief 网页查询、修改视频参数的控制接口
   */
  struct Control final : xbus::IReqHandler
  {
    // mutex 保护请求正文、查询缓存和异步应答句柄，采集线程与 Service 线程共用。
    // pending 为尚未应用的目标；current 为查询快照，重建期间可能仍是旧参数。
    std::mutex mutex;
    // pending：等待主线程引用的新参数；current：供查询使用的当前参数快照
    std::string pending, current;
    // 保存修改请求的应答通道，等重建结束再回复
    std::shared_ptr<xbus::ReplySink> reply;

    /**
     * @brief 查询参数或接纳一次修改请求，不在回调中访问相机硬件。
     * @param request get 或五个整数的文本；不超过 128 字节。
     * @param response SDK 提供的应答通道，修改请求保留到重建完成。
     * @return 查询与拒绝同步返回 Ok；修改返回 Pending，由 complete 完成。
     * @details ReqStatus 表示传输完成状态；业务状态 400 表示参数非法，409 表示忙。
     */
    xbus::ReqStatus handle(xbus::SharedBuffer request, std::shared_ptr<xbus::ReplySink> response) override
    {
      std::lock_guard<std::mutex> lock(mutex);
      // 1. 请求正文过长，拒绝
      if (request.size() > 128)
      {
        response->set_status(400);
        return xbus::ReqStatus::Ok;
      }
      // 2. 解析请求正文，get 查询直接返回当前快照；修改请求解析失败返回 400。
      std::string text(reinterpret_cast<const char *>(request.data()), request.size());
      if (text == "get")
      {
        response->write(xbus::SharedBuffer::copy_of(current.data(), current.size()));
        return xbus::ReqStatus::Ok;
      }
      try
      {
        VideoSettings::parse(text);
      }
      catch (...)
      {
        // 请求正文解析失败
        response->set_status(400);
        return xbus::ReqStatus::Ok;
      }
      // 3. 修改请求：如果已有未完成的修改请求，返回 409；否则保存请求正文和应答通道。
      if (reply)
      {
        response->set_status(409);
        return xbus::ReqStatus::Ok;
      }
      // 4. 保存请求，通知SDK，稍后异步完成应答
      // 服务线程只负责排队，相机主线程负责实际的重建硬件链路
      pending = text;
      reply = response;
      return xbus::ReqStatus::Pending;
    }

    /**
     * @brief 更新查询缓存，并完成仍持有的修改请求；无请求时只更新缓存。
     * @param code 业务结果：0 成功、500 重建失败、503 正在停止。
     * @param text 当前配置快照；参数单位与 VideoSettings 一致。
     */
    void complete(int code, const std::string &text)
    {
      std::lock_guard<std::mutex> lock(mutex);
      current = text;
      // 若有等待请求，设置业务
      if (reply)
      {
        reply->set_status(code);
        reply->write(xbus::SharedBuffer::copy_of(text.data(), text.size()));
        reply->finish();
        reply.reset();
      }
    }
  };
}
/**
 * @brief 组装 V4L2、RGA、MPP 与 XBus，并在参数修改时重建采集链路。
 * @return 正常退出为 0；配置、设备、编码或通信初始化失败为 1。
 * @details 主线程独占相机和转换器；编码 worker 执行编码及发布；
 * Service 处理线程只校验和排队，禁止在该线程直接销毁硬件资源。
 */
int run_camera_publisher()
{
  try
  {
    // 1. 信号回调只设置标志；清理、等待和通信操作在正常执行路径完成。
    // SIGINT: Ctrl+C 中断，SIGTERM: 终止信号
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    // 2. 获取配置文件路径，加载并解析配置
    const auto config_path = camera_data::executableConfigPath();
    const auto settings = camera_data::PublisherConfig::load(config_path);
    // 3. 将配置中的依赖库环境项写入当前进程环境，供 xbus 等依赖库读取；不启动 shell。
    settings.applyEnvironment();
    logmsg("配置文件: %s", config_path.string().c_str());
    // 4. 读取宽、高、帧率并检查数值范围
    int w = settings.integer("CAP_W", 2, 4096);
    int h = settings.integer("CAP_H", 2, 2160);
    int fps = settings.integer("CAP_FPS", 1, 60);
    if (w % 2 || h % 2)
      throw std::runtime_error("Width and height must be even");
    // 4. 读取码率、GOP 和最大帧龄，并检查数值范围
    int bitrate = settings.integer("BITRATE_BPS", 10000, 100000000);
    int gop = settings.integer("GOP", 1, 600);
    const int max_age = settings.integer("MAX_FRAME_AGE_MS", 1, 10000);
    // 5. 读取视频格式，必须为 YUYV 或 MJPG
    const auto format = settings.text("大写格式");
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
    // 6. 连接 xbus Hub
    xbus::NodeOptions options;
    options.name = "camera_data_publisher";
    auto node = xbus::Node::connect(options);
    if (!node)
      throw std::runtime_error("Cannot connect xbus Hub");
    // 7. 创建发布者，设置可见性和消息 schema
    xbus::TopicOptions topic;
    // 设置话题允许通过HubLink可见
    topic.visibility = xbus::Visibility::HubLink;
    // 通信双方约定识别消息格式
    topic.schema = xbus::schema::hash("camera.h264.timed@v1");
    xbus::SimplePublisher publisher(*node, settings.text("XBUS_TOPIC"), topic);
    // 8. 向本机 Hub 注册视频话题；成功不代表远端订阅已传播或已收到视频。
    if (!publisher.advertise(Clock::now() + std::chrono::seconds(5)))
      throw std::runtime_error("Cannot advertise topic");

    VideoSettings active{w, h, fps, bitrate, gop}, previous = active;
    auto control = std::make_shared<Control>();
    control->current = active.encode();
    const auto service = settings.text("XBUS_TOPIC") + ".config";
    // Service 缺省仅本机可见，必须显式允许 HubLink 导出配置接口。
    if (!node->register_service(service, control, xbus::schema::hash("camera.video.config@v1"),
                                xbus::Visibility::HubLink))
      throw std::runtime_error("配置 Service 注册失败");
    // 注册调用成功仅代表提交成功，必须等待 Hub 确认服务已注册。
    const auto registration_deadline = Clock::now() + std::chrono::seconds(5);
    while (!interrupted && Clock::now() < registration_deadline)
    {
      const auto registered = node->registration_status(xbus::wire::NameKind::Service, service);
      if (registered.state == xbus::RegistrationState::Registered)
        break;
      if (registered.state == xbus::RegistrationState::Rejected)
        throw std::runtime_error("配置 Service 被 Hub 拒绝：" + service + "，错误码=" + std::to_string(static_cast<int>(registered.code)));
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (node->registration_status(xbus::wire::NameKind::Service, service).state != xbus::RegistrationState::Registered)
      throw std::runtime_error("配置 Service 注册未确认：" + service);
    logmsg("配置 Service 已注册: %s (camera.video.config@v1, visibility=HubLink)", service.c_str());
    // changing：当前作用域正在试运行新目标，失败后允许恢复 previous 一次。
    // rollback：当前作用域已恢复旧目标，下一次统计周期向原请求返回失败。
    // 这些标志只由主线程访问；Service 回调通过 pending/reply 交接请求。
    bool changing = false, rollback = false;
    // 外层每轮拥有一套相机、内存池、归一化器和编码器。
    // 离开 try 作用域先析构旧资源，再进入下一轮，避免同时占用同一个设备。
    while (!interrupted)
    {
      try
      {
        w = active.width;
        h = active.height;
        fps = active.fps;
        bitrate = active.bitrate;
        gop = active.gop;
        V4L2Camera camera;
        if (!camera.open_dev(settings.text("CAMERA_DEVICE"), w, h, fps, mjpg ? V4L2_PIX_FMT_MJPEG : V4L2_PIX_FMT_YUYV))
          throw std::runtime_error("相机重新配置失败");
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
          {
            std::lock_guard<std::mutex> lock(control->mutex);
            if (!control->pending.empty())
              break;
          }
          // 按真实统计间隔计算速率；放在循环入口，丢帧或采集等待也能更新统计。
          const auto now = Clock::now();
          const double seconds = std::chrono::duration<double>(now - report).count();
          if (seconds >= 1.0)
          {
            // 以首个统计周期作为重建应答时机；这是配置应用结果，
            // 不证明浏览器已收到画面，也不是设备实际协商帧率的测量值。
            control->complete(rollback ? 500 : 0, active.encode());
            rollback = false;
            changing = false;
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
        // 10. 停止提交后先 flush 已接纳的任务，再 stop 并等待 worker。
        // 重建时保留 XBus 节点和发布者；只有整个程序退出才关闭节点。
        // 这样编码回调结束前仍能安全访问 publisher、计数器与 recovery。
        auto flushed = encoder.flush();
        auto stopped = encoder.stop();
        check(flushed);
        check(stopped);
      }
      catch (const std::exception &error)
      {
        logmsg("采集配置失败: %s", error.what());
        if (!changing)
        {
          control->complete(500, active.encode());
          throw;
        }
        // 新模式被驱动或编码器拒绝：恢复上一配置再试一次。
        // 恢复阶段 changing 为 false，再失败就上抛，防止无限重建。
        active = previous;
        changing = false;
        rollback = true;
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(control->mutex);
        // 已取消且尚未应用的请求直接丢弃；已经开始重建的请求不在此处中断硬件。
        if (control->reply && control->reply->canceled())
        {
          control->pending.clear();
          control->reply->finish_status(xbus::ReqStatus::Canceled);
          control->reply.reset();
        }
        if (!control->pending.empty())
        {
          previous = active;
          active = VideoSettings::parse(control->pending);
          control->pending.clear();
          changing = true;
        }
      }
    }
    node->unregister_service(service);
    control->complete(503, active.encode());
    node->shutdown();
    return 0;
  }
  catch (const std::exception &e)
  {
    logmsg("ERROR: %s", e.what());
    return 1;
  }
}
