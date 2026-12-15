#pragma once
#include <filesystem>
#include <map>
#include <string>

namespace camera_data
{
    // 配置在访问相机/创建工作线程之前加载；不依赖进程当前工作目录。
    class PublisherConfig
    {
    public:
        /** @brief 读取并检查全部必填键；格式或文件错误抛出 runtime_error。 */
        static PublisherConfig load(const std::filesystem::path &file);
        /** @brief 按闭区间读取整数，禁止尾随字符；范围与设备约束由调用方提供。 */
        int integer(const std::string &key, int lo, int hi) const;
        /** @brief 返回配置持有的原始值；引用有效期受配置对象限制。 */
        const std::string &text(const std::string &key) const;
        // ENV. 前缀键写入进程环境，供 xbus 等依赖库读取；不启动 shell。
        void applyEnvironment() const;

    private:
        std::map<std::string, std::string> values_;
    };
    std::filesystem::path executableConfigPath();
}
