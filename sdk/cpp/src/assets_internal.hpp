#pragma once

#include <cstdint>
#include <map>
#include <string>

#include "shidou_sdk/assets.hpp"
#include "tls.hpp"

namespace shidou::sdk::assets_detail {

AssetSyncResult sync_model_assets(const std::string& host, std::uint16_t https_port,
                                  const TlsClientOptions& tls, const std::string& cache_dir,
                                  double timeout_s, const std::string& expected_sn);
std::string normalize_sha256(const std::string& value);
std::string compute_assets_sha256(const std::map<std::string, std::string>& files);
bool is_safe_relative_path(const std::string& path);
AssetManifest parse_manifest(const std::string& raw_bytes, const std::string& header_assets_sha256);
std::string url_encode_component(const std::string& text);

}  // namespace shidou::sdk::assets_detail
