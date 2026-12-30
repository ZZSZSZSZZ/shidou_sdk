/**
 * @file 01_connect.cpp
 * @brief 连接机器人网关并打印握手身份信息（只读入门示例）。
 *
 * 适用场景：
 *   第一次接入 Shidou 机器人时，用于验证网络可达性、TLS 1.3 信任校验，
 *   以及本机 SDK 与网关的协议契约（protocol_major / schema_hash）是否兼容。
 *
 * 安全说明：
 *   本示例以 read_only = true（viewer 角色）只读建连，不会抢占控制租约，
 *   也不会使能或驱动任何电机，可在真机上安全直接运行。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_01_connect
 *   ./build/host/bin/shidou_sdk_cpp_example_01_connect gateway.local
 *   ./build/host/bin/shidou_sdk_cpp_example_01_connect gateway.local --port 7443
 *
 * 退出码：0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
 */

#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

struct Args {
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 01_connect [HOST] [--port PORT]\n"
            << "\n连接机器人网关并打印握手身份信息（只读，不获取控制权、不使能电机）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1，真机常用 gateway.local）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_01_connect gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_01_connect 127.0.0.1 --port 7443\n"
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
  try {
    RobotOptions options;
    options.connect.host = args.host;
    options.connect.port = args.port;
    // read_only = true 以 viewer 角色只读建连，避免抢占他人控制权。
    // Robot::connect() 内部自动完成 TLS 1.3 校验与 hello 协议握手。
    options.connect.read_only = true;
    auto bot = Robot::connect(options);
    // 排查连不上或版本不兼容时，优先核对 sn / role / protocol_major / schema_hash。
    std::cout << "Connected to " << bot->sn() << " as " << bot->role() << "\n";
    std::cout << "  protocol_major: " << bot->protocol_major() << "\n";
    std::cout << "  schema_hash: " << bot->schema_hash() << "\n";
    std::cout << "  spec_semver: " << bot->spec_semver() << "\n";
    // 显式关闭连接，释放 TLS 会话与后台线程资源。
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
