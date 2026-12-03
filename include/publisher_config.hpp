#pragma once
#include <filesystem>
#include <map>
#include <string>

namespace camera_data {
// 配置在访问相机/创建工作线程之前加载；不依赖进程当前工作目录。
class PublisherConfig {
public:
    static PublisherConfig load(const std::filesystem::path& file);
    int integer(const std::string& key, int lo, int hi) const;
    const std::string& text(const std::string& key) const;
    // ENV. 前缀键写入进程环境，供 xbus 等依赖库读取；不启动 shell。
    void applyEnvironment() const;
private:
    std::map<std::string, std::string> values_;
};
std::filesystem::path executableConfigPath();
}
