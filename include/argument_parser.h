#ifndef ARGUMENT_PARSER_H
#define ARGUMENT_PARSER_H

#include <string>
#include <map>
#include <vector>
#include <sstream>
#include <iostream>
#include <algorithm>
#include <cctype>

class ArgumentParser {
private:
    std::map<std::string, std::string> arguments;
    std::vector<std::string> positional_args;
    std::vector<std::string> flags;
    
    // 辅助函数：去除字符串首尾空格
    static std::string trim(const std::string& str) {
        size_t start = str.find_first_not_of(" \t\n\r\f\v");
        size_t end = str.find_last_not_of(" \t\n\r\f\v");
        return (start == std::string::npos) ? "" : str.substr(start, end - start + 1);
    }
    
    // 辅助函数：转换字符串为小写
    static std::string toLower(const std::string& str) {
        std::string result = str;
        std::transform(result.begin(), result.end(), result.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        return result;
    }

public:
    // 构造函数：解析命令行参数
    ArgumentParser(int argc, char* argv[]) {
        parse(argc, argv);
    }
    
    // 默认构造函数（手动解析）
    ArgumentParser() = default;
    
    // 解析函数
    void parse(int argc, char* argv[]) {
        for (int i = 1; i < argc; i++) {
            std::string arg = argv[i];
            
            // 处理 --key=value 格式和 --key value 格式
            if (arg.size() > 2 && arg.substr(0, 2) == "--") {
                size_t equal_pos = arg.find('=');
                if (equal_pos != std::string::npos) {  //--key=value 格式
                    std::string key = arg.substr(2, equal_pos - 2);
                    std::string value = arg.substr(equal_pos + 1);
                    arguments[key] = value;
                    std::cout << "[PARSER] Key: " << key << ", Value: " << value << std::endl;
                } else {
                    std::string flag = arg.substr(2);
                    flags.push_back(flag);
                    std::cout << "[PARSER] Flag: " << flag << std::endl;
                }
            }
            // 处理 -k value 或 -k=value 格式
            else if (arg.size() > 1 && arg[0] == '-') {
                // 检查是否是 -k=value 格式
                size_t equal_pos = arg.find('=');
                
                if (equal_pos != std::string::npos) {
                    std::string key = arg.substr(1, equal_pos - 1);
                    std::string value = arg.substr(equal_pos + 1);
                    arguments[key] = value;
                } else {
                    std::string key = arg.substr(1);
                    
                    // 检查下一个参数是否是值（而不是另一个参数）
                    if (i + 1 < argc && argv[i + 1][0] != '-') {
                        arguments[key] = argv[++i];
                        std::cout << "[PARSER] Key: " << key << ", Value: " << argv[i] << std::endl;
                    } else {
                        // 纯标志参数，如 -v
                        flags.push_back(key);
                        std::cout << "[PARSER] Flag: " << key << std::endl;
                    }
                }
            } 
            // 位置参数（不以-或--开头）
            else {
                positional_args.push_back(arg);
                std::cout << "[PARSER] Positional Arg: " << arg << std::endl;
            }
        }
    }
    
    // 检查参数是否存在
    bool has(const std::string& key) const {
        // 先检查长格式
        if (arguments.find(key) != arguments.end()) {
            return true;
        }
        
        // 检查标志
        return std::find(flags.begin(), flags.end(), key) != flags.end();
    }
    
    // 检查标志是否存在
    bool hasFlag(const std::string& flag) const {
        return std::find(flags.begin(), flags.end(), flag) != flags.end();
    }
    
    // 获取字符串参数值
    std::string getString(const std::string& key, const std::string& default_value = "") const {
        auto it = arguments.find(key);
        return (it != arguments.end()) ? it->second : default_value;
    }
    
    // 获取整数参数值
    int getInt(const std::string& key, int default_value = 0) const {
        auto it = arguments.find(key);
        if (it != arguments.end()) {
            try {
                return std::stoi(it->second);
            } catch (...) {
                return default_value;
            }
        }
        return default_value;
    }
    
    // 获取浮点数参数值
    double getDouble(const std::string& key, double default_value = 0.0) const {
        auto it = arguments.find(key);
        if (it != arguments.end()) {
            try {
                return std::stod(it->second);
            } catch (...) {
                return default_value;
            }
        }
        return default_value;
    }
    
    // 获取布尔参数值（支持多种表示）
    bool getBool(const std::string& key, bool default_value = false) const {
        auto it = arguments.find(key);
        if (it != arguments.end()) {
            std::string value = toLower(trim(it->second));
            return (value == "true" || value == "1" || value == "yes" || value == "on");
        }
        
        // 检查是否是标志
        if (hasFlag(key)) {
            return true;
        }
        
        return default_value;
    }
    
    // 获取所有位置参数
    const std::vector<std::string>& getPositionalArgs() const {
        return positional_args;
    }
    
    // 获取位置参数（按索引）
    std::string getPositionalArg(size_t index, const std::string& default_value = "") const {
        return (index < positional_args.size()) ? positional_args[index] : default_value;
    }
    
    // 获取所有参数（键值对）
    const std::map<std::string, std::string>& getAllArguments() const {
        return arguments;
    }
    
    // 获取所有标志
    const std::vector<std::string>& getAllFlags() const {
        return flags;
    }
    
    // 打印帮助信息（可自定义）
    void printHelp(const std::string& program_name) const {
        std::cout << "用法: " << program_name << " [选项] [参数...]\n\n";
        std::cout << "选项:\n";
        std::cout << "  --key=value    设置参数值\n";
        std::cout << "  --flag         设置标志\n";
        std::cout << "  -k value       短参数格式\n";
        std::cout << "  -f             短标志格式\n";
    }
    
    // 清空所有参数
    void clear() {
        arguments.clear();
        positional_args.clear();
        flags.clear();
    }
};

#endif // ARGUMENT_PARSER_H