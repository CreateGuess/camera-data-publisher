#pragma once
#include <sstream>
#include <stdexcept>
#include <string>
/** @brief 视频控制 v1：五个十进制整数，宽、高、FPS、bit/s、GOP。 */
// 两端保持相同字段顺序与校验范围；文本是协议，不发送 C++ 结构体内存。
// 宽高单位 px，fps 单位帧/秒，bitrate 单位 bit/s，gop 单位帧。
struct VideoSettings
{
    int width = 1280, height = 720, fps = 30, bitrate = 8000000, gop = 30;
    /** @brief 编码有界文本协议。 */
    std::string encode() const { return std::to_string(width) + " " + std::to_string(height) + " " + std::to_string(fps) + " " + std::to_string(bitrate) + " " + std::to_string(gop); }
    /**
     * @brief 解析五个整数并验证硬件链路允许的范围，非法输入抛出 runtime_error。
     * @param text 不超过 128 字节，允许整数之间使用空白，不允许额外字段。
     * @return 校验后的值；偶数宽高用于满足 NV12 色度采样布局。
     * @details 范围合法仅代表请求可接纳，不保证 V4L2 设备支持此分辨率与帧率组合。
     */
    static VideoSettings parse(const std::string &text)
    {
        VideoSettings v;
        std::istringstream in(text);
        std::string extra;
        if (text.size() > 128 || !(in >> v.width >> v.height >> v.fps >> v.bitrate >> v.gop) || (in >> extra) || v.width < 2 || v.width > 4096 || v.width % 2 || v.height < 2 || v.height > 2160 || v.height % 2 || v.fps < 1 || v.fps > 60 || v.bitrate < 10000 || v.bitrate > 100000000 || v.gop < 1 || v.gop > 600)
            throw std::runtime_error("视频参数非法");
        return v;
    }
};
