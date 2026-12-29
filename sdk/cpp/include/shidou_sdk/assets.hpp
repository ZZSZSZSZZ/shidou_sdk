#pragma once

#include <cstdint>
#include <map>
#include <string>

namespace shidou::sdk {

struct AssetManifest {
  std::string assets_sha256;
  std::string model_code;
  std::string variant;
  std::map<std::string, std::string> files;
  std::string manifest_sha256;
};

struct AssetSyncResult {
  std::string assets_sha256;
  bool cache_hit = false;
  std::string cache_path;
  AssetManifest manifest;
  std::uint64_t files_downloaded = 0;
  std::uint64_t bytes_downloaded = 0;
  double elapsed_ms = 0.0;
  std::string model_code;
  std::string variant;
};

}  // namespace shidou::sdk
