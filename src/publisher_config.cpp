#include "publisher_config.hpp"
#include <fstream>
#include <set>
#include <stdexcept>
#include <cstdlib>
#ifdef __linux__
#include <unistd.h>
#endif

namespace camera_data
{
    namespace
    {
        std::string trim(const std::string &value)
        {
            const auto first = value.find_first_not_of(" \t\r\n");
            if (first == std::string::npos)
                return {};
            return value.substr(first, value.find_last_not_of(" \t\r\n") - first + 1);
        }
    }
    /**
     * @brief 严格读取键值配置，不执行 shell、变量展开或环境变量回退。
     * @param file 配置绝对路径，由 executableConfigPath 定位。
     * @return 包含全部必填键及可选 ENV.* 键的配置快照。
     * @throws std::runtime_error 文件不可读、未知键、重复键、空值或缺失必填键。
     */
    PublisherConfig PublisherConfig::load(const std::filesystem::path &file)
    {
        std::ifstream input(file);
        if (!input)
            throw std::runtime_error("无法读取配置文件: " + file.string());
        const std::set<std::string> known = {"CAMERA_DEVICE", "CAP_FORMAT", "CAP_W", "CAP_H", "CAP_FPS",
                                             "BITRATE_BPS", "GOP", "MAX_FRAME_AGE_MS", "XBUS_TOPIC"};
        PublisherConfig config;
        std::string line;
        size_t number = 0;
        while (std::getline(input, line))
        {
            ++number;
            // 允许 UTF-8 BOM 和 Windows 换行；仅整行 # 注释，值中的 # 原样保留。
            if (number == 1 && line.compare(0, 3, "\xef\xbb\xbf") == 0)
                line.erase(0, 3);
            line = trim(line);
            if (line.empty() || line.front() == '#')
                continue;
            auto at = line.find('=');
            if (at == std::string::npos)
                throw std::runtime_error("配置缺少等号，行 " + std::to_string(number));
            auto key = trim(line.substr(0, at));
            auto value = trim(line.substr(at + 1));
            const bool environment = key.rfind("ENV.", 0) == 0 && key.size() > 4;
            if ((!known.count(key) && !environment) || value.empty() ||
                !config.values_.emplace(key, value).second)
                throw std::runtime_error("未知、重复或空配置，行 " + std::to_string(number) + ": " + key);
            if (environment)
            {
                const auto name = key.substr(4);
                if (name.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_") != std::string::npos ||
                    name.find_first_of("0123456789") == 0)
                    throw std::runtime_error("环境变量名无效: " + name);
            }
        }
        if (input.bad())
            throw std::runtime_error("读取配置失败: " + file.string());
        for (const auto &key : known)
            config.text(key); // 缺失项立即报错，不悄悄使用旧环境变量。
        return config;
    }
    /** @brief 返回配置内部字符串引用；配置对象必须比该引用存活更久，缺失键抛异常。 */
    const std::string &PublisherConfig::text(const std::string &key) const
    {
        auto it = values_.find(key);
        if (it == values_.end())
            throw std::runtime_error("缺少配置项: " + key);
        return it->second;
    }
    /** @brief 完整解析十进制整数并校验闭区间 [lo, hi]，拒绝溢出和尾随字符。 */
    int PublisherConfig::integer(const std::string &key, int lo, int hi) const
    {
        const auto &value = text(key);
        size_t end = 0;
        long long number;
        try
        {
            number = std::stoll(value, &end);
        }
        catch (...)
        {
            throw std::runtime_error("配置不是有效整数: " + key);
        }
        if (end != value.size() || number < lo || number > hi)
            throw std::runtime_error("配置超出范围或含多余字符: " + key);
        return static_cast<int>(number);
    }
    /** @brief 在线程启动和 Node 连接前写入 ENV.*，避免依赖库先缓存旧环境。 */
    void PublisherConfig::applyEnvironment() const
    {
        for (const auto &item : values_)
        {
            if (item.first.rfind("ENV.", 0) != 0)
                continue;
            auto name = item.first.substr(4);
#ifdef _WIN32
            if (_putenv_s(name.c_str(), item.second.c_str()) != 0)
#else
            if (setenv(name.c_str(), item.second.c_str(), 1) != 0)
#endif
                throw std::runtime_error("设置环境变量失败: " + name);
        }
    }
    /** @brief 基于真实可执行文件目录定位部署配置，工作目录改变不会影响结果。 */
    std::filesystem::path executableConfigPath()
    {
#ifdef __linux__
        // /proc/self/exe 返回实际可执行文件位置，也适用于从其他目录启动。
        return std::filesystem::read_symlink("/proc/self/exe").parent_path() / "config/publisher.conf";
#else
        throw std::runtime_error("可执行文件定位仅支持 Linux");
#endif
    }
}
