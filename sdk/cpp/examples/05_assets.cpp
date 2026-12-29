/**
 * @file 05_assets.cpp
 * @brief 拉取并缓存机器人模型资源（URDF / SRDF / 网格，只读示例）。
 *
 * 适用场景：
 *   可视化、规划或仿真程序需要本地 URDF/SRDF 和网格时使用。
 *   资源经网关 :8443 HTTPS 资产面下载，并按 assets_sha256 校验落盘；
 *   机型摘要未变时二次调用直接命中缓存（cache_hit = true，零下载）。
 *   提示：不传 --cache-dir 时默认落在系统临时目录；正式业务请指定持久化目录。
 *
 * 安全说明：
 *   本示例以 read_only = true（viewer 角色）只读连接，不会抢占控制权或使能电机。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_05_assets
 *   ./build/host/bin/shidou_sdk_cpp_example_05_assets gateway.local --cache-dir /var/cache/shidou_assets
 *
 * 退出码：0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
 */

#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

struct Args {
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  std::uint16_t https_port = 8443;
  std::optional<std::string> cache_dir;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 05_assets [HOST] [--port PORT] [--https-port PORT] [--cache-dir DIR]\n"
            << "\n从网关 HTTPS 资产面拉取 URDF/SRDF/网格模型资源并演示本地缓存命中（只读）。\n"
            << "\n参数说明:\n"
            << "  HOST                网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT         网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --https-port PORT   网关模型资源 HTTPS 端口，范围 1..65535（默认: 8443）\n"
            << "  --cache-dir DIR     本地模型缓存目录（默认: <系统临时目录>/shidou-assets-example）\n"
            << "  -h, --help          显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_05_assets gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_05_assets gateway.local --cache-dir /var/cache/shidou_assets\n"
            << "\n退出码: 0=成功，2=参数错误，1=SDK/运行错误\n";
}

bool parse_port(const std::string& text, std::uint16_t& out) {
  char* end = nullptr;
  const long value = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0' || value <= 0 || value > 65535) {
    return false;
  }
  out = static_cast<std::uint16_t>(value);
  return true;
}

bool parse_args(int argc, char** argv, Args& args) {
  bool host_seen = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      args.help = true;
      return true;
    }
    if (arg == "--port") {
      if (i + 1 >= argc || !parse_port(argv[++i], args.port)) {
        std::cerr << "Error: invalid --port value\n";
        return false;
      }
    } else if (arg == "--https-port") {
      if (i + 1 >= argc || !parse_port(argv[++i], args.https_port)) {
        std::cerr << "Error: invalid --https-port value\n";
        return false;
      }
    } else if (arg == "--cache-dir") {
      if (i + 1 >= argc) {
        std::cerr << "Error: --cache-dir requires a path\n";
        return false;
      }
      args.cache_dir = argv[++i];
    } else if (!arg.empty() && arg[0] == '-') {
      std::cerr << "Error: unknown option " << arg << "\n";
      return false;
    } else if (!host_seen) {
      args.host = arg;
      host_seen = true;
    } else {
      std::cerr << "Error: unexpected argument " << arg << "\n";
      return false;
    }
  }
  return true;
}

void print_result(const AssetSyncResult& result) {
  std::cout << "  cache_hit: " << (result.cache_hit ? "true" : "false") << "\n";
  std::cout << "  files_downloaded: " << result.files_downloaded << "\n";
  std::cout << "  cache_path: " << result.cache_path << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  Args args;
  if (!parse_args(argc, argv, args)) {
    return 2;
  }
  if (args.help) {
    print_help();
    return 0;
  }
  if (args.cache_dir.has_value() &&
      args.cache_dir->find_first_not_of(" \t\r\n") == std::string::npos) {
    std::cerr << "Error: --cache-dir must not be empty\n";
    return 2;
  }
  // 未指定时回落到系统临时目录；正式业务应用建议配置持久化目录避免重复下载。
  const std::string cache_dir =
      args.cache_dir.has_value()
          ? *args.cache_dir
          : (std::filesystem::temp_directory_path() / "shidou-assets-example").string();
  try {
    RobotOptions options;
    options.connect.host = args.host;
    options.connect.port = args.port;
    options.connect.https_port = args.https_port;
    options.connect.read_only = true;
    options.connect.cache_dir = cache_dir;
    auto bot = Robot::connect(options);
    // 首次调用按 assets_sha256 校验并下载缺失资源。
    std::cout << "First call (downloads if needed):\n";
    print_result(bot->fetch_model_assets_cached());
    // 第二次调用直接命中本地缓存（cache_hit=true, files_downloaded=0）。
    std::cout << "Second call:\n";
    print_result(bot->fetch_model_assets_cached());
    bot->close();
    std::cout << "Connection closed\n";
    return 0;
  } catch (const SdkError& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  } catch (const std::exception& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  }
}
