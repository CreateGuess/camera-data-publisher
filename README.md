## 配置采集像素格式

程序旁 config/publisher.conf 必须设置 CAP_FORMAT=YUYV 或 CAP_FORMAT=MJPG，大小写固定，不自动回退。CAMERA_DEVICE、CAP_W、CAP_H、CAP_FPS 必须与该设备对应格式支持的模式一致。

YUYV → RGA NV12 → MPP H.264；MJPG → libjpeg-turbo 软件解码 RGB → RGA NV12 → MPP H.264。接收端协议仍为 camera.h264.annexb@v1，不受采集格式影响。MJPG 会增加发送端 CPU 开销；损坏或尺寸不符的 JPEG 丢弃并计入 dropped。

新增构建依赖：sudo apt install libturbojpeg0-dev。随后 cmake -S . -B build，再 cmake --build build -j2。已有 build/config/publisher.conf 保留，不再被构建覆盖；旧配置需手动添加 CAP_FORMAT。

目标板验收：分别选择设备支持的 YUYV 和 MJPG 模式，检查采集与发布计数、接收播放、尺寸一致、退出释放；配置不支持的格式应明确失败。

# 相机 H.264 数据发布器

在 RK3588 Linux 上采集相机原始 YUYV 数据，使用 RGA 转换为 NV12，再通过 MPP 硬件编码为 H.264，最后通过 xbus 发布。保留相机整幅画面，不拆分双目图像。

## 数据流程

```text
V4L2 相机 YUYV
  → 复制到独立输入内存，并归还驱动缓冲区
  → RGA 同步转换为对齐的 NV12（MPP 内存）
  → 编码器有界队列
  → MPP H.264 硬件编码
  → 编码回调通过 xbus 发布完整帧
```

主线程负责采集、有效性检查和图像转换。编码 worker 顺序完成硬件编码和发布。无需 JPEG 解码、GStreamer 或相邻 robot_vision_platform 目录参与构建。

## 目录结构

- `include/camera_publisher.hpp`：程序入口声明。
- `include/v4l2_camera.hpp`：V4L2 采集封装及驱动缓冲区管理。
- `include/backend/rk3588/`：MPP、RGA 和硬件内存组件声明。
- `include/codec/async_worker.hpp`：有界异步工作线程。
- `include/vision/`：帧描述、内存能力、编码和归一化公共接口。
- `src/main.cpp`：调用程序入口。
- `src/camera_zed_yuyv_server.cpp`：配置、采集、转换、编码与发布的组装流程。
- `src/backend/rk3588/`：MPP、RGA、内存分配器实现。
- `src/frame/frame_pool.cpp`：帧布局检查和内存池实现。
- `config/publisher.conf`：相机、编码、发布和依赖库环境配置。
- `cmake/`：MPP、RGA 的查找规则。

头文件统一放在 `include`，实现文件放在 `src`。只保留当前链路需要的组件；不包含 MJPEG 解码器、相机注册工厂和历史 JPEG 协议。公共接口及底层组件源自 robot_vision_platform，便于对照学习。

## 构建与启动

目标板需要安装兼容的 MPP、RGA 开发库，以及 xbus-dev 2.0。先启动本机 xbus Hub，并配置 xbus 运行环境。

在本目录执行：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4

cd build
./camera_data_publisher
```

这是 Linux RK3588 工程，不能在 Windows 上直接运行硬件链路。

## 配置参数

修改可执行文件旁的 `config/publisher.conf` 后直接启动即可，无需 export 或启动脚本。CMake 会将项目中的配置复制到构建目录，部署时必须同时复制可执行文件和 config 目录。重新配置或构建可能刷新配置副本，长期配置请同步保存在项目 config 中。

程序通过 `/proc/self/exe` 定位配置，不依赖当前工作目录。配置缺失、重复键、未知键或非法数值会报错退出。格式为 `键=值`，支持空行和整行 # 注释；值不用引号，不执行 shell 或变量展开。以下参数从配置文件读取，旧环境变量不再覆盖它们。

依赖库需要的环境变量可在同一文件中写为 `ENV.变量名=值`，启动线程和连接 xbus 前写入进程环境。按目标板实际 xbus 环境填写，不需要手工 source；程序不执行 `/etc/profile.d/xbus.sh`。动态库仍需正确安装到系统加载路径，运行后设置 LD_LIBRARY_PATH 不能代替系统动态库配置。


| 配置项 | 随附值 | 含义 |
|---|---|---|
| CAMERA_DEVICE | /dev/video0 | V4L2 相机设备 |
| CAP_W / CAP_H | 2560 / 720 | 请求分辨率，宽高必须是偶数 |
| CAP_FPS | 30 | 请求采集帧率，也是编码配置帧率 |
| BITRATE_BPS | 8000000 | H.264 目标码率，单位 bit/s |
| GOP | 30 | 关键帧间隔配置 |
| XBUS_TOPIC | camera.zed.h264 | 发布话题 |
| MAX_FRAME_AGE_MS | 100 | 原始帧提交编码前允许的最大帧龄 |

分辨率必须与驱动实际协商结果一致。帧率协商结果写入日志；编码器仍使用请求的 CAP_FPS，需核对两者。编码采用 Baseline、CBR、Level 5.2，每个 IDR 重复 SPS/PPS。提高分辨率或帧率前，需要验证硬件吞吐、码流约束和接收端能力。

## xbus 消息协议

- 默认话题：`camera.zed.h264`。
- Schema 字符串：`camera.h264.annexb@v1`。
- 每条消息是一个完整 H.264 Annex-B 访问单元（AU），包含起始码。
- 消息没有额外的 20 字节 CJPG 头，不能交给历史 JPEG 接收器解析。
- 当前协议不附带显式 PTS；尺寸由 SPS 描述。需要帧时间戳时，应扩展并升级协议版本。

接收端订阅对应话题和 Schema，将消息正文交给 H.264 解码器。中途订阅需要等待 SPS/PPS 和 IDR，不能保证第一条收到的消息立即可解码。

## 背压、异常与资源管理

采集使用驱动实际 bytesperline，兼容行尾填充。有效驱动单调时间戳用于计算帧龄；无效时退回取帧时间，此时不包含驱动中此前等待的时间。

NV12 内存池容量为 8，编码器等待队列容量为 3。池耗尽、编码队列满或原始帧过期时丢弃当前原始帧。已编码帧不按帧龄随意丢弃，避免破坏 H.264 参考关系。

发布失败后请求 IDR，并跳过非关键帧，直到关键帧成功发布。发布成功不代表远端已收到，接收端仍须处理网络丢包。发布直接运行在编码 worker 中，若 xbus 调用阻塞，编码和退出也会被延迟。

按 Ctrl+C 或收到 SIGTERM 后停止采集，等待已接收编码任务结束，再关闭编码器与 xbus。相机流异常或连续两秒无帧会返回非零退出码；当前没有自动重连。

日志中的 captured、published、dropped 是累计计数。编码异步错误通过 status/flush 返回；submit 成功只代表任务已接收。

## 验证范围

可在主机上检查公共帧布局、内存池和 worker 行为。完整构建、V4L2 采集、RGA 转换、MPP 输出以及接收端解码，需要在 RK3588 Linux 目标板验证。

## 时间戳缓冲协议
发布与接收两端需同步升级：schema 为 camera.h264.timed@v1。正文为 24 字节 H26T 头加完整 Annex-B AU：0..3 魔数，4 为版本 1，5..7 保留为零，8..15 发布序号 u64 LE，16..23 源 PTS 纳秒 u64 LE。当前 MPP 无 B 帧。
接收端配置顶层 buffer_delay_ms，范围 0..5000，默认 0 保留到达调度；例如 150 按源时间轴预缓冲 150ms 后送出。已有部署配置需手工添加。缓存仍受 8MiB 上限约束，溢出后等待 IDR 并重建时间轴；超过缓冲的抖动不保证平滑。

## 网页动态视频配置

每路卡片可查询、修改宽高、FPS、码率（bit/s）、GOP。采集端注册 XBUS_TOPIC.config Service，schema 为 camera.video.config@v1。请求 get 查询当前参数；修改正文为五个整数 width height fps bitrate gop。成功响应 status=0，正文为当前参数；非法参数 400、忙 409、重建失败 500、停止 503。回调只排队，采集线程完成重建后应答；失败尝试恢复旧配置。网络超时代表结果未确认，可重新查询。

h264_node 默认调用视频导入名称加 .config，例如 cam.camera.zed.h264.config。可以在配置顶层添加 config_services 对象，按视频 topic 映射实际服务名。HubLink 需导入采集端服务，无需反向控制 topic；旧 control_topics 配置不再使用。

网页顶部支持修改 buffer_delay_ms（0..5000）及 max_buffer_ms（1..10000），启用预缓冲时最大缓冲必须大于预缓冲。修改作用于全部相机，清空旧接收队列并等待 IDR 重建时间轴。视频参数与缓冲参数均仅本次运行生效，重启恢复文件配置。

目标板验收：查询值与 publisher.conf 一致；修改支持模式并确认结果、画面恢复；测试不支持模式回滚、Service 断网超时、并发请求忙、多路隔离；修改缓冲并检查时间轴恢复及退出释放。
