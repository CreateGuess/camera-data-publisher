#pragma once
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <cerrno>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace camera_data
{
  // 采集缓冲区由驱动所有；grab 到 release 之间数据有效，禁止跨 release 保留指针。
  inline int64_t camera_now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }
  inline void camera_log(const char *fmt, ...)
  {
    va_list args;
    va_start(args, fmt);
    vfprintf(stderr, fmt, args);
    va_end(args);
    fputc('\n', stderr);
  }
  constexpr uint32_t kPixelFormat = V4L2_PIX_FMT_YUYV;

  class V4L2Camera
  {
  public:
    V4L2Camera() = default;
    V4L2Camera(const V4L2Camera &) = delete;
    V4L2Camera &operator=(const V4L2Camera &) = delete;

    /**
     * @brief 打开指定的相机设备，并尝试设置分辨率、像素格式和帧率
     */
    bool open_dev(const std::string &dev, int w, int h, int fps, uint32_t pixel_format = V4L2_PIX_FMT_YUYV)
    {
      // 1. 打开设备文件，使用非阻塞模式和关闭时自动释放文件描述符
      fd_ = ::open(dev.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
      if (fd_ < 0)
      {
        camera_log("打开 %s 失败: %s", dev.c_str(), strerror(errno));
        return false;
      }
      // 2. 尝试设置分辨率、像素格式和帧率
      if (!try_format(w, h, pixel_format, fps))
      {
        camera_log("配置的像素格式 %dx%d@%d 协商失败", w, h, fps);
        return false;
      }
      camera_log("✓ 采集启动: %s %dx%d (请求 %dfps, 编码 H.264 后发布)",
                 dev.c_str(), w_, h_, fps);
      return true;
    }

    /**
     * @brief 获取一帧图像
     * @param bytesused 返回实际使用的字节数
     * @param cap_ns 返回帧采集时间戳（纳秒）
     * @param sequence 返回摄像头帧序列号
     * @param dq_ns 用户程序取出缓冲区后的时间（纳秒）
     * @param flags V4L2 缓冲区标志
     * @param data 返回指向图像数据的指针
     * @param timestamp_valid 驱动提供的时间戳是否通过有效性检查
     * @return 1: 成功获取帧, 0: 超时 / EAGAIN, -1: 流损坏, 2: 无效帧.
     */
    int grab(int &bytesused, int64_t &cap_ns, uint32_t &sequence,
             int64_t &dq_ns, uint32_t &flags,
             const uint8_t *&data, bool &timestamp_valid)
    {
      // 1. 使用 poll() 等待摄像头数据，超时 200ms
      pollfd p{fd_, POLLIN, 0};
      int r = poll(&p, 1, 200);
      // 2. 系统调用失败，若是 EINTR（系统调用被信号中断） 则返回 0 表示超时，其他错误返回 -1
      if (r < 0)
        return errno == EINTR ? 0 : -1;
      // 3. r = 0 表示超时，r > 0 表示有数据可读
      if (!r)
        return 0;
      // 4. 检查 revents 是否包含错误标志，如果包含则返回 -1
      // POLLERR: 发生错误，POLLHUP: 设备挂断，POLLNVAL: 文件描述符无效
      if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
        return -1;
      // 5. 检查 revents 是否包含 POLLIN 标志，如果不包含则返回 0
      if (!(p.revents & POLLIN))
        return 0;
      // 6. 初始化V4L2缓冲区结构体，设置类型和内存类型
      v4l2_buffer b{};
      // 使用单平面视频数据采集缓冲区
      b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      // 使用MMAP内存映射方式访问缓冲区
      b.memory = V4L2_MEMORY_MMAP;

      // 7. 调用ioctl函数从驱动程序中取出一个缓冲区
      // DQBUF: Dequeue Buffer，表示将一个已完成图像采集的缓冲区从队列中取出
      if (ioctl(fd_, VIDIOC_DQBUF, &b) < 0)
        return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
      // 8. 检查缓冲区索引是否超出范围，如果超出则返回 -1
      if (b.index >= bufs_.size())
        return -1;
      // 9. 记录当前使用的缓冲区索引
      cur_index_ = static_cast<int>(b.index);
      // 10.获取帧序号，出队时间和驱动返回的缓冲区状态标志。
      sequence = b.sequence;
      dq_ns = camera_now_ns();
      // V4L2_BUF_FLAG_MAPPED: 缓冲区已映射到用户空间，
      // V4L2_BUF_FLAG_QUEUED: 缓冲区已入队，
      // V4L2_BUF_FLAG_DONE: 缓冲区已完成采集
      // V4L2_BUF_FLAG_ERROR: 缓冲区有错误
      flags = b.flags;
      // 11. 校验图像数据是否有效

      // 检查驱动标记当前帧是否存在错误；当前帧没有有效数据；数据长度超过缓冲区长度；数据长度超过 int 类型最大值
      if ((b.flags & V4L2_BUF_FLAG_ERROR) || !b.bytesused ||
          b.bytesused > bufs_[b.index].len ||
          b.bytesused > static_cast<uint32_t>(std::numeric_limits<int>::max()))
        return release() ? 2 : -1; // 2: 无效帧, -1: 流损坏

      // 12. 记录实际使用的字节数，计算时间戳，并检查时间戳是否有效
      bytesused = static_cast<int>(b.bytesused);
      const int64_t ts = int64_t(b.timestamp.tv_sec) * 1000000000LL +
                         int64_t(b.timestamp.tv_usec) * 1000LL;
      const int64_t now = dq_ns;

      // 13. 判断摄像头时间戳是否合法

      // V4L2_BUF_FLAG_TIMESTAMP_MASK: 时间戳掩码，表示时间戳的来源和类型
      // V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC: 单调时钟时间戳，表示时间戳是基于系统单调时钟
      // 判断时间戳是否使用单调时钟；判断时间戳是否大于0；判断采集时间是否晚于出对时间
      timestamp_valid = (b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) ==
                            V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC &&
                        ts > 0 && ts <= now;
      // 14. 如果时间戳有效，则使用驱动提供的时间戳，否则使用当前时间作为采集时间戳
      cap_ns = timestamp_valid ? ts : now;
      // 15. 将缓冲区数据指针转换为 const uint8_t* 类型，并返回 1 表示成功获取帧
      data = static_cast<const uint8_t *>(bufs_[b.index].ptr);
      return 1;
    }

    bool release()
    {
      if (cur_index_ < 0)
        return true;
      v4l2_buffer b{};
      b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      b.memory = V4L2_MEMORY_MMAP;
      b.index = static_cast<uint32_t>(cur_index_);
      int r;
      do
      {
        r = ioctl(fd_, VIDIOC_QBUF, &b);
      } while (r < 0 && errno == EINTR);
      cur_index_ = -1;
      return r == 0;
    }

    size_t stride() const { return stride_; }
    int width() const { return w_; }
    int height() const { return h_; }

    ~V4L2Camera()
    {
      int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      if (fd_ >= 0)
        ioctl(fd_, VIDIOC_STREAMOFF, &type);
      for (auto &b : bufs_)
        if (b.ptr && b.ptr != MAP_FAILED)
          munmap(b.ptr, b.len);
      if (fd_ >= 0)
        ::close(fd_);
    }

  private:
    /**
     * @brief V4L2 摄像头初始化及启动采集函数
     * @param w 宽度
     * @param h 高度
     * @param pix_fmt 像素格式
     * @param fps 帧率
     * @return true: 成功, false: 失败
     */
    bool try_format(int w, int h, uint32_t pix_fmt, int fps)
    {
      // 1. 请求YUYV格式以及指定分辨率
      v4l2_format fmt{};
      // 使用单平面视频采集接口
      fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      // 设置图像宽度、高度
      fmt.fmt.pix.width = (uint32_t)w;
      fmt.fmt.pix.height = (uint32_t)h;
      // 设置像素格式
      // V4L2_PIX_FMT_YUYV: YUYV 4:2:2 格式，V4L2_PIX_FMT_NV12: YUV420 半平面格式，
      // V4L2_PIX_FMT_RGB24: RGB 24位格式，V4L2_PIX_FMT_MJPEG: MJPEG 压缩格式
      fmt.fmt.pix.pixelformat = pix_fmt;
      // 设置图像扫描方式为任意，V4L2_FIELD_ANY： 驱动可以选择最适合的扫描方式
      fmt.fmt.pix.field = V4L2_FIELD_ANY;

      // 2. 调用ioctl函数向摄像头驱动请求指定的视频格式，如果失败则返回false
      // VIDIOC_S_FMT：协商视频格式
      if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0)
      {
        camera_log("VIDIOC_S_FMT 请求 %dx%d YUYV 失败: %s", w, h, strerror(errno));
        return false;
      }
      camera_log("驱动返回: %ux%u FOURCC=%c%c%c%c bytesperline=%u sizeimage=%u",
                 fmt.fmt.pix.width, fmt.fmt.pix.height,
                 int(fmt.fmt.pix.pixelformat & 255), int((fmt.fmt.pix.pixelformat >> 8) & 255),
                 int((fmt.fmt.pix.pixelformat >> 16) & 255), int((fmt.fmt.pix.pixelformat >> 24) & 255),
                 fmt.fmt.pix.bytesperline, fmt.fmt.pix.sizeimage);

      // 3. 检查驱动返回的像素格式是否与请求的像素格式一致，如果不一致则返回false
      if (fmt.fmt.pix.pixelformat != pix_fmt)
        return false;
      // 4. 采用驱动返回的实际分辨率
      w_ = (int)fmt.fmt.pix.width;
      h_ = (int)fmt.fmt.pix.height;
      stride_ = fmt.fmt.pix.bytesperline;
      if (w_ != w || h_ != h || (pix_fmt == V4L2_PIX_FMT_YUYV && stride_ < size_t(w_) * 2))
      {
        camera_log("尺寸或步长不匹配: 请求 %dx%d, 实际 %dx%d, stride=%zu, 最小=%zu",
                   w, h, w_, h_, size_t(stride_), size_t(w_) * 2);
        return false;
      }

      v4l2_streamparm parm{}; // 用于描述视频流的采集或输出参数
      // 5. 设置帧率参数
      parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      parm.parm.capture.timeperframe.numerator = 1;
      parm.parm.capture.timeperframe.denominator = (uint32_t)fps;

      // 6. 调用ioctl函数设置帧率参数，如果失败则打印错误信息
      // VIDIOC_S_PARM：向驱动请求指定的帧率
      if (ioctl(fd_, VIDIOC_S_PARM, &parm) < 0)
        camera_log("VIDIOC_S_PARM failed: %s", strerror(errno));

      // 7. 调用ioctl函数获取当前帧率参数
      // VIDIOC_G_PARM：获取当前帧率参数
      if (ioctl(fd_, VIDIOC_G_PARM, &parm) == 0 &&
          parm.parm.capture.timeperframe.numerator)
        camera_log("实际协商 FPS: %.2f", double(parm.parm.capture.timeperframe.denominator) /
                                             parm.parm.capture.timeperframe.numerator);
      else
        camera_log("无法确认实际协商 FPS");

      // 8. 申请驱动缓冲区
      v4l2_requestbuffers req{};
      // 请求两个驱动缓冲区；实际数量由驱动决定，不保证自动覆盖旧帧。
      req.count = 2;
      // 使用单面平面视频采集缓冲区
      req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      // 设置缓冲区内存类型，
      // V4L2_MEMORY_MMAP: 应用程序通过 mmap 访问，
      // V4L2_MEMORY_USERPTR: 	将用户内存地址提供给驱动，
      // V4L2_MEMORY_DMABUF: 通过 DMA-BUF 文件描述符共享缓冲区
      req.memory = V4L2_MEMORY_MMAP;
      // 9. 调用ioctl函数向摄像头驱动请求缓冲区，如果失败或缓冲区数量小于2则返回false
      if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0 || req.count < 2)
        return false;

      camera_log("V4L2 actual buffer count=%u", req.count);
      // 10. 创建用户空间缓冲区管理结构
      bufs_.resize(req.count);
      // 11. 遍历每个缓冲区，查询缓冲区信息，映射到用户空间，并入队
      for (uint32_t i = 0; i < req.count; i++)
      {
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        b.memory = V4L2_MEMORY_MMAP;
        b.index = i;
        // 查询指定缓冲区的信息
        if (ioctl(fd_, VIDIOC_QUERYBUF, &b) < 0)
          return false;
        bufs_[i].len = b.length;
        // 建立内存映射
        bufs_[i].ptr = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, b.m.offset);
        if (bufs_[i].ptr == MAP_FAILED)
          return false;
        // 将缓冲区加入驱动采集队列，将其使用权交给驱动
        if (ioctl(fd_, VIDIOC_QBUF, &b) < 0)
          return false;
      }
      // 12. 启动时评采集，驱动开始填充缓冲区
      int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      return ioctl(fd_, VIDIOC_STREAMON, &type) >= 0;
    }

    struct Buf
    {
      void *ptr = nullptr;
      size_t len = 0;
    };
    int fd_ = -1, w_ = 0, h_ = 0;
    size_t stride_ = 0;
    int cur_index_ = -1;
    std::vector<Buf> bufs_;
  };

} // namespace camera_data
