#pragma once

#include <cstdint>
#include <map>
#include <string>

namespace shidou::sdk {

/// 模型资产清单（由网关 HTTPS :8443 下发并校验 SHA-256）。
struct AssetManifest {
  std::string assets_sha256;             ///< 全部资产聚合 SHA-256 摘要。
  std::string model_code;                ///< 机型代码。
  std::string variant;                   ///< 硬件变体名。
  std::map<std::string, std::string> files;  ///< 相对路径到单文件 SHA-256 摘要的映射。
  std::string manifest_sha256;           ///< 清单文件自身的 SHA-256 摘要。
};

/// 模型资产同步与本地缓存结果。
struct AssetSyncResult {
  std::string assets_sha256;             ///< 当前同步的资产聚合 SHA-256 摘要。
  bool cache_hit = false;                ///< 是否直接命中本地缓存（true 时无需重新下载）。
  std::string cache_path;                ///< 本地缓存目录路径。
  AssetManifest manifest;                ///< 已校验的模型资产清单。
  std::uint64_t files_downloaded = 0;    ///< 本次实际下载的文件数。
  std::uint64_t bytes_downloaded = 0;    ///< 本次实际下载的字节数。
  double elapsed_ms = 0.0;               ///< 本次同步耗时（毫秒）。
  std::string model_code;                ///< 机型代码。
  std::string variant;                   ///< 硬件变体名。
};

}  // namespace shidou::sdk
