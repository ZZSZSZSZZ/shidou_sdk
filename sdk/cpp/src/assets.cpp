#include "assets_internal.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/json.hpp"
#include "tls.hpp"

namespace shidou::sdk::assets_detail {
namespace {

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

constexpr std::size_t kMaxManifestBytes = 4 * 1024 * 1024;
constexpr std::size_t kMaxRelativePathBytes = 256;
constexpr std::size_t kMaxHeaderBytes = 64 * 1024;
constexpr const char* kMarkerFilename = ".shidou_assets_complete.json";
constexpr std::int64_t kMarkerVersion = 1;

std::string trim_lower(const std::string& value) {
  std::size_t begin = 0;
  std::size_t end = value.size();
  auto space = [](unsigned char ch) {
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
  };
  while (begin < end && space(static_cast<unsigned char>(value[begin]))) {
    ++begin;
  }
  while (end > begin && space(static_cast<unsigned char>(value[end - 1]))) {
    --end;
  }
  std::string text = value.substr(begin, end - begin);
  for (char& ch : text) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  return text;
}

bool is_hex64(const std::string& value) {
  if (value.size() != 64) {
    return false;
  }
  for (char ch : value) {
    if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f'))) {
      return false;
    }
  }
  return true;
}

std::string unique_suffix() {
  static std::atomic<std::uint64_t> counter{0};
  const auto now = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count());
  const std::uint64_t seq = counter.fetch_add(1);
  static thread_local std::mt19937_64 generator(
      static_cast<std::uint64_t>(std::random_device{}()) ^ now ^ static_cast<std::uint64_t>(seq));
  const std::uint64_t random_value = generator();
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%llu-%llx",
                static_cast<unsigned long long>(seq),
                static_cast<unsigned long long>(random_value));
  return std::string(buffer);
}

std::string read_whole_file(const fs::path& path, std::size_t max_bytes, bool& ok) {
  ok = false;
  std::error_code ec;
  const auto size = fs::file_size(path, ec);
  if (ec || size > max_bytes) {
    return {};
  }
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    return {};
  }
  std::string content(static_cast<std::size_t>(size), '\0');
  if (size > 0) {
    stream.read(content.data(), static_cast<std::streamsize>(size));
    if (!stream) {
      return {};
    }
  }
  ok = true;
  return content;
}

struct HttpHead {
  int status = 0;
  std::map<std::string, std::string> headers;
};

[[noreturn]] void raise_http_error(const std::string& action, int status, const std::string& body) {
  std::string detail;
  std::string code;
  try {
    Json parsed = Json::parse(body);
    if (parsed.is_object()) {
      code = parsed.contains("error") && parsed.at("error").is_string()
                 ? parsed.at("error").as_string()
                 : "";
      if (parsed.contains("current_assets_sha256") && parsed.at("current_assets_sha256").is_string()) {
        detail = " current_assets_sha256=" + parsed.at("current_assets_sha256").as_string();
      }
    }
  } catch (const std::exception&) {
    if (!body.empty()) {
      detail = " " + body.substr(0, std::min<std::size_t>(body.size(), 200));
    }
  }
  std::string message = action + " failed with HTTP " + std::to_string(status);
  if (!code.empty()) {
    message += " " + code;
  }
  message += detail;
  throw AssetError(message);
}

std::unique_ptr<TlsConnection> open_https(const std::string& host, std::uint16_t port,
                                          const TlsClientOptions& tls_options, double timeout_s) {
  return TlsConnection::connect_with_options(host, port, tls_options, timeout_s);
}

std::string header_value(const HttpHead& head, const char* name) {
  auto it = head.headers.find(name);
  return it == head.headers.end() ? std::string() : it->second;
}

void send_get(TlsConnection& tls, const std::string& host, std::uint16_t port,
              const std::string& target, double timeout_s) {
  std::string request = "GET " + target + " HTTP/1.1\r\n";
  request += "Host: " + host + ":" + std::to_string(port) + "\r\n";
  request += "Accept: */*\r\n";
  request += "Connection: close\r\n";
  request += "\r\n";
  tls.write_all(request, timeout_s);
}

HttpHead read_http_head(TlsConnection& tls, double timeout_s) {
  std::string raw;
  raw.reserve(512);
  char ch = 0;
  while (raw.size() < kMaxHeaderBytes) {
    const std::size_t got = tls.read_exact(&ch, 1, timeout_s);
    if (got != 1) {
      throw AssetError("truncated HTTP response from gateway");
    }
    raw.push_back(ch);
    if (raw.size() >= 4 && raw.compare(raw.size() - 4, 4, "\r\n\r\n") == 0) {
      break;
    }
  }
  if (raw.size() >= kMaxHeaderBytes && raw.compare(raw.size() - 4, 4, "\r\n\r\n") != 0) {
    throw AssetError("HTTP response headers exceed maximum size");
  }
  raw.resize(raw.size() - 4);
  std::vector<std::string> lines;
  std::size_t start = 0;
  while (start <= raw.size()) {
    const std::size_t next = raw.find("\r\n", start);
    if (next == std::string::npos) {
      lines.push_back(raw.substr(start));
      break;
    }
    lines.push_back(raw.substr(start, next - start));
    start = next + 2;
  }
  if (lines.empty() || lines[0].rfind("HTTP/1.1 ", 0) != 0) {
    throw AssetError("malformed HTTP response status line");
  }
  HttpHead head;
  try {
    const std::size_t first_space = lines[0].find(' ');
    const std::size_t second_space = lines[0].find(' ', first_space + 1);
    const std::string status_text = lines[0].substr(
        first_space + 1,
        second_space == std::string::npos ? std::string::npos : second_space - first_space - 1);
    head.status = std::stoi(status_text);
  } catch (const std::exception&) {
    throw AssetError("malformed HTTP response status line");
  }
  for (std::size_t index = 1; index < lines.size(); ++index) {
    const auto colon = lines[index].find(':');
    if (colon == std::string::npos) {
      continue;
    }
    std::string name = trim_lower(lines[index].substr(0, colon));
    std::string value = lines[index].substr(colon + 1);
    std::size_t begin = 0;
    while (begin < value.size() && (value[begin] == ' ' || value[begin] == '\t')) {
      ++begin;
    }
    std::size_t end = value.size();
    while (end > begin && (value[end - 1] == ' ' || value[end - 1] == '\t')) {
      --end;
    }
    head.headers[name] = value.substr(begin, end - begin);
  }
  if (head.headers.count("transfer-encoding") != 0) {
    throw AssetError("chunked HTTP responses are not supported by the asset client");
  }
  return head;
}

std::optional<std::uint64_t> parse_content_length(const HttpHead& head) {
  auto it = head.headers.find("content-length");
  if (it == head.headers.end()) {
    return std::nullopt;
  }
  const std::string& text = it->second;
  if (text.empty()) {
    throw AssetError("invalid Content-Length from gateway");
  }
  std::uint64_t value = 0;
  for (char ch : text) {
    if (ch < '0' || ch > '9') {
      throw AssetError("invalid Content-Length from gateway");
    }
    value = value * 10 + static_cast<std::uint64_t>(ch - '0');
    if (value > static_cast<std::uint64_t>(1) << 50) {
      throw AssetError("invalid Content-Length from gateway");
    }
  }
  return value;
}

std::string read_body_bounded(TlsConnection& tls, const HttpHead& head, double timeout_s,
                              std::size_t max_bytes) {
  auto content_length = parse_content_length(head);
  std::string body;
  char buffer[65536];
  if (content_length.has_value()) {
    if (*content_length > max_bytes) {
      throw AssetError("HTTP response body exceeds maximum size");
    }
    body.resize(static_cast<std::size_t>(*content_length));
    std::size_t offset = 0;
    while (offset < body.size()) {
      const std::size_t want = std::min<std::size_t>(sizeof(buffer), body.size() - offset);
      const std::size_t got = tls.read_exact(buffer, want, timeout_s);
      if (got != want) {
        throw AssetError("truncated HTTP response body from gateway");
      }
      std::memcpy(body.data() + offset, buffer, got);
      offset += got;
    }
    return body;
  }
  while (true) {
    const std::size_t got = tls.read_exact(buffer, sizeof(buffer), timeout_s);
    if (got == 0) {
      break;
    }
    if (body.size() + got > max_bytes) {
      throw AssetError("HTTP response body exceeds maximum size");
    }
    body.append(buffer, got);
    if (got < sizeof(buffer)) {
      break;
    }
  }
  return body;
}

struct GetResult {
  HttpHead head;
  std::string body;
};

GetResult http_get_simple(const std::string& host, std::uint16_t port,
                          const TlsClientOptions& tls_options, const std::string& expected_sn,
                          const std::string& target, double timeout_s, std::size_t max_bytes) {
  auto tls = open_https(host, port, tls_options, timeout_s);
  try {
    send_get(*tls, host, port, target, timeout_s);
    GetResult result;
    result.head = read_http_head(*tls, timeout_s);
    tls->verify_https_peer(expected_sn, header_value(result.head, "x-shidou-sn"),
                           header_value(result.head, "x-shidou-profile"));
    if (result.head.status != 200) {
      try {
        result.body = read_body_bounded(*tls, result.head, timeout_s, 65536);
      } catch (const AssetError&) {
      }
      return result;
    }
    result.body = read_body_bounded(*tls, result.head, timeout_s, max_bytes);
    return result;
  } catch (const TlsPinError&) {
    throw;
  } catch (const TimeoutError&) {
    throw AssetError("timed out talking to gateway at " + host + ":" + std::to_string(port));
  } catch (const AssetError&) {
    throw;
  } catch (const SdkError& exc) {
    throw AssetError(std::string("HTTP request failed: ") + exc.what());
  }
}

std::uint64_t download_file(const std::string& host, std::uint16_t port,
                            const TlsClientOptions& tls_options, const std::string& expected_sn,
                            const std::string& target, const fs::path& destination,
                            const std::string& expected_sha256, double timeout_s) {
  auto tls = open_https(host, port, tls_options, timeout_s);
  try {
    send_get(*tls, host, port, target, timeout_s);
    HttpHead head = read_http_head(*tls, timeout_s);
    tls->verify_https_peer(expected_sn, header_value(head, "x-shidou-sn"),
                           header_value(head, "x-shidou-profile"));
    if (head.status != 200) {
      std::string body;
      try {
        body = read_body_bounded(*tls, head, timeout_s, 65536);
      } catch (const AssetError&) {
      }
      raise_http_error("asset download " + destination.filename().string(), head.status, body);
    }
    auto content_length = parse_content_length(head);
    if (!content_length.has_value()) {
      throw AssetError("asset response is missing Content-Length");
    }
    std::ofstream stream(destination, std::ios::binary | std::ios::trunc);
    if (!stream) {
      throw AssetError("cannot open asset staging file " + destination.string());
    }
    Sha256 hasher;
    std::uint64_t received = 0;
    std::vector<char> buffer(65536);
    while (received < *content_length) {
      const std::size_t want = static_cast<std::size_t>(
          std::min<std::uint64_t>(buffer.size(), *content_length - received));
      const std::size_t got = tls->read_exact(buffer.data(), want, timeout_s);
      if (got != want) {
        throw AssetError("truncated asset download from gateway");
      }
      stream.write(buffer.data(), static_cast<std::streamsize>(got));
      if (!stream) {
        throw AssetError("failed writing asset staging file " + destination.string());
      }
      hasher.update(buffer.data(), got);
      received += got;
    }
    stream.close();
    if (!stream) {
      throw AssetError("failed closing asset staging file " + destination.string());
    }
    const std::string actual_sha = hasher.finish_hex();
    if (actual_sha != expected_sha256) {
      throw AssetError("downloaded asset " + destination.filename().string() +
                       " hash mismatch: expected " + expected_sha256 + ", got " + actual_sha);
    }
    return received;
  } catch (const TlsPinError&) {
    throw;
  } catch (const TimeoutError&) {
    throw AssetError("timed out talking to gateway at " + host + ":" + std::to_string(port));
  } catch (const AssetError&) {
    throw;
  } catch (const SdkError& exc) {
    throw AssetError(std::string("asset download failed: ") + exc.what());
  }
}

bool json_integer_value(const Json& value, std::int64_t& out) {
  if (!value.is_number()) {
    return false;
  }
  if (value.storage().index() == 4) {
    return false;
  }
  try {
    out = value.as_int64();
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool valid_cache_entry(const fs::path& entry_dir, const AssetManifest& manifest) {
  const fs::path marker_path = entry_dir / kMarkerFilename;
  std::error_code ec;
  if (!fs::is_regular_file(marker_path, ec)) {
    return false;
  }
  bool ok = false;
  const std::string marker_text = read_whole_file(marker_path, 16 * 1024 * 1024, ok);
  if (!ok) {
    return false;
  }
  Json marker;
  try {
    marker = Json::parse(marker_text);
  } catch (const std::exception&) {
    return false;
  }
  if (!marker.is_object()) {
    return false;
  }
  std::int64_t version = 0;
  if (!marker.contains("marker_version") || !json_integer_value(marker.at("marker_version"), version) ||
      version != kMarkerVersion) {
    return false;
  }
  if (!marker.contains("assets_sha256") || !marker.at("assets_sha256").is_string() ||
      marker.at("assets_sha256").as_string() != manifest.assets_sha256) {
    return false;
  }
  if (!marker.contains("manifest_sha256") || !marker.at("manifest_sha256").is_string() ||
      marker.at("manifest_sha256").as_string() != manifest.manifest_sha256) {
    return false;
  }
  if (!marker.contains("files") || !marker.at("files").is_object()) {
    return false;
  }
  const Json& marker_files = marker.at("files");
  if (marker_files.size() != manifest.files.size()) {
    return false;
  }
  for (const auto& [rel_path, digest] : manifest.files) {
    if (!marker_files.contains(rel_path) || !marker_files.at(rel_path).is_object()) {
      return false;
    }
    const Json& info = marker_files.at(rel_path);
    if (!info.contains("sha256") || !info.at("sha256").is_string() ||
        info.at("sha256").as_string() != digest) {
      return false;
    }
    std::int64_t size = -1;
    if (!info.contains("size") || !json_integer_value(info.at("size"), size) || size < 0) {
      return false;
    }
    const fs::path target = entry_dir / fs::path(rel_path);
    std::error_code file_ec;
    if (!fs::is_regular_file(target, file_ec)) {
      return false;
    }
    const auto actual_size = fs::file_size(target, file_ec);
    if (file_ec || actual_size != static_cast<std::uint64_t>(size)) {
      return false;
    }
  }
  return true;
}

void install_staging(const fs::path& staging, const fs::path& entry, const AssetManifest& manifest) {
  std::error_code ec;
  fs::rename(staging, entry, ec);
  if (!ec) {
    return;
  }
  if (valid_cache_entry(entry, manifest)) {
    std::error_code cleanup_ec;
    fs::remove_all(staging, cleanup_ec);
    return;
  }
  const fs::path trash = entry.parent_path() /
                         (".trash-" + manifest.assets_sha256.substr(0, 12) + "-" + unique_suffix());
  bool moved = false;
  if (fs::exists(entry, ec)) {
    fs::rename(entry, trash, ec);
    if (ec) {
      std::error_code cleanup_ec;
      fs::remove_all(staging, cleanup_ec);
      throw AssetError("cannot replace invalid cache entry " + entry.string() + ": " + ec.message());
    }
    moved = true;
  }
  fs::rename(staging, entry, ec);
  if (ec) {
    if (moved) {
      std::error_code restore_ec;
      fs::rename(trash, entry, restore_ec);
    }
    std::error_code cleanup_ec;
    fs::remove_all(staging, cleanup_ec);
    throw AssetError("cannot install asset cache entry " + entry.string() + ": " + ec.message());
  }
  if (moved) {
    std::error_code cleanup_ec;
    fs::remove_all(trash, cleanup_ec);
  }
}

}  // namespace

std::string normalize_sha256(const std::string& value) {
  std::string text = trim_lower(value);
  if (text.rfind("sha256:", 0) == 0) {
    text.erase(0, 7);
  }
  return is_hex64(text) ? text : std::string();
}

std::string compute_assets_sha256(const std::map<std::string, std::string>& files) {
  std::string payload;
  for (const auto& [path, digest] : files) {
    payload += digest;
    payload += "  ";
    payload += path;
    payload += "\n";
  }
  return sha256_hex(payload);
}

bool is_safe_relative_path(const std::string& path) {
  if (path.empty() || path.size() > kMaxRelativePathBytes) {
    return false;
  }
  if (path.front() == '/' || path.find('\\') != std::string::npos ||
      path.find('\0') != std::string::npos || path.find(':') != std::string::npos) {
    return false;
  }
  std::size_t start = 0;
  while (true) {
    const std::size_t slash = path.find('/', start);
    const std::string segment =
        slash == std::string::npos ? path.substr(start) : path.substr(start, slash - start);
    if (segment.empty() || segment == "." || segment == "..") {
      return false;
    }
    for (unsigned char ch : segment) {
      if (ch < 0x20 || ch > 0x7E) {
        return false;
      }
    }
    if (slash == std::string::npos) {
      break;
    }
    start = slash + 1;
  }
  return true;
}

AssetManifest parse_manifest(const std::string& raw_bytes, const std::string& header_assets_sha256) {
  if (raw_bytes.size() > kMaxManifestBytes) {
    throw AssetError("asset manifest exceeds maximum size");
  }
  Json data;
  try {
    data = Json::parse(raw_bytes);
  } catch (const std::exception& exc) {
    throw AssetError(std::string("asset manifest is not valid UTF-8 JSON: ") + exc.what());
  }
  if (!data.is_object()) {
    throw AssetError("asset manifest must be a JSON object");
  }
  std::int64_t schema_version = 0;
  if (!data.contains("schema_version") ||
      !json_integer_value(data.at("schema_version"), schema_version) || schema_version != 1) {
    throw AssetError("asset manifest schema_version must be 1");
  }
  if (!data.contains("algorithm") || !data.at("algorithm").is_string() ||
      data.at("algorithm").as_string() != "sha256") {
    throw AssetError("asset manifest algorithm must be sha256");
  }
  if (!data.contains("assets_sha256") || !data.at("assets_sha256").is_string()) {
    throw AssetError("asset manifest assets_sha256 is not a SHA-256 digest");
  }
  const std::string assets_sha256 = normalize_sha256(data.at("assets_sha256").as_string());
  if (assets_sha256.empty()) {
    throw AssetError("asset manifest assets_sha256 is not a SHA-256 digest");
  }
  if (!data.contains("model_code") || !data.at("model_code").is_string() ||
      !data.contains("variant") || !data.at("variant").is_string()) {
    throw AssetError("asset manifest model_code and variant must be strings");
  }
  if (!data.contains("files") || !data.at("files").is_object()) {
    throw AssetError("asset manifest files must be an object");
  }
  AssetManifest manifest;
  manifest.assets_sha256 = assets_sha256;
  manifest.model_code = data.at("model_code").as_string();
  manifest.variant = data.at("variant").as_string();
  for (const auto& [rel_path, value] : data.at("files").as_object()) {
    if (!is_safe_relative_path(rel_path)) {
      throw AssetError("asset manifest contains unsafe path: " + rel_path);
    }
    if (!value.is_string()) {
      throw AssetError("asset manifest hash for " + rel_path + " is invalid");
    }
    const std::string digest = normalize_sha256(value.as_string());
    if (digest.empty()) {
      throw AssetError("asset manifest hash for " + rel_path + " is invalid");
    }
    manifest.files[rel_path] = digest;
  }
  if (compute_assets_sha256(manifest.files) != assets_sha256) {
    throw AssetError("asset manifest aggregate assets_sha256 does not match its file list");
  }
  if (!header_assets_sha256.empty() && normalize_sha256(header_assets_sha256) != assets_sha256) {
    throw AssetError("asset manifest hash does not match the served X-Shidou-Assets-Sha256 header");
  }
  manifest.manifest_sha256 = sha256_hex(raw_bytes);
  return manifest;
}

std::string url_encode_component(const std::string& text) {
  static constexpr char kHex[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(text.size() * 3);
  for (unsigned char ch : text) {
    const bool unreserved = (ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
                            (ch >= '0' && ch <= '9') || ch == '-' || ch == '_' || ch == '.' ||
                            ch == '~';
    if (unreserved) {
      out.push_back(static_cast<char>(ch));
    } else {
      out.push_back('%');
      out.push_back(kHex[(ch >> 4) & 0x0F]);
      out.push_back(kHex[ch & 0x0F]);
    }
  }
  return out;
}

AssetSyncResult sync_model_assets(const std::string& host, std::uint16_t https_port,
                                  const TlsClientOptions& tls_options,
                                  const std::string& cache_dir, double timeout_s,
                                  const std::string& expected_sn) {
  if (cache_dir.empty()) {
    throw AssetError("cache_dir is required to synchronize model assets");
  }
  const fs::path cache_root(cache_dir);
  const auto started = Clock::now();
  const auto elapsed_ms = [&] {
    return std::chrono::duration<double, std::milli>(Clock::now() - started).count();
  };
  GetResult manifest_response =
      http_get_simple(host, https_port, tls_options, expected_sn, "/api/v1/assets/manifest",
                      timeout_s, kMaxManifestBytes);
  if (manifest_response.head.status != 200) {
    raise_http_error("asset manifest request", manifest_response.head.status,
                     manifest_response.body);
  }
  const std::string header_sn = header_value(manifest_response.head, "x-shidou-sn");
  const std::string resolved_sn = expected_sn.empty() ? header_sn : expected_sn;
  std::string header_sha;
  auto header_it = manifest_response.head.headers.find("x-shidou-assets-sha256");
  if (header_it != manifest_response.head.headers.end()) {
    header_sha = header_it->second;
  }
  AssetManifest manifest = parse_manifest(manifest_response.body, header_sha);
  const fs::path entry = cache_root / manifest.assets_sha256;
  if (valid_cache_entry(entry, manifest)) {
    AssetSyncResult result;
    result.assets_sha256 = manifest.assets_sha256;
    result.cache_hit = true;
    result.cache_path = entry.string();
    result.manifest = manifest;
    result.files_downloaded = 0;
    result.bytes_downloaded = 0;
    result.elapsed_ms = elapsed_ms();
    result.model_code = manifest.model_code;
    result.variant = manifest.variant;
    return result;
  }
  std::error_code ec;
  fs::create_directories(cache_root, ec);
  if (ec) {
    throw AssetError("cannot create asset cache directory " + cache_root.string() + ": " +
                     ec.message());
  }
  const fs::path staging = cache_root / (".staging-" + manifest.assets_sha256.substr(0, 12) +
                                         "-" + unique_suffix());
  fs::create_directory(staging, ec);
  if (ec) {
    throw AssetError("cannot create asset staging directory: " + ec.message());
  }
  std::uint64_t files_downloaded = 0;
  std::uint64_t total_bytes = 0;
  std::map<std::string, std::string> actual_hashes;
  try {
    for (const auto& [rel_path, expected_sha] : manifest.files) {
      const fs::path target_path = staging / fs::path(rel_path);
      std::error_code parent_ec;
      fs::create_directories(target_path.parent_path(), parent_ec);
      if (parent_ec) {
        throw AssetError("cannot create asset staging directory: " + parent_ec.message());
      }
      const std::string url = "/api/v1/assets/file/" + manifest.assets_sha256 + "/" +
                              url_encode_component(rel_path);
      const std::uint64_t received =
          download_file(host, https_port, tls_options, resolved_sn, url, target_path,
                        expected_sha, timeout_s);
      actual_hashes[rel_path] = expected_sha;
      total_bytes += received;
      files_downloaded += 1;
    }
    if (compute_assets_sha256(actual_hashes) != manifest.assets_sha256) {
      throw AssetError("downloaded asset set does not match manifest assets_sha256");
    }
    Json marker_files = Json::object();
    for (const auto& [rel_path, digest] : actual_hashes) {
      Json info = Json::object();
      info["sha256"] = digest;
      const auto size = fs::file_size(staging / fs::path(rel_path));
      info["size"] = static_cast<std::uint64_t>(size);
      marker_files[rel_path] = std::move(info);
    }
    Json marker = Json::object();
    marker["marker_version"] = kMarkerVersion;
    marker["assets_sha256"] = manifest.assets_sha256;
    marker["manifest_sha256"] = manifest.manifest_sha256;
    marker["model_code"] = manifest.model_code;
    marker["variant"] = manifest.variant;
    marker["files"] = std::move(marker_files);
    std::ofstream marker_stream(staging / kMarkerFilename,
                                std::ios::binary | std::ios::trunc);
    if (!marker_stream) {
      throw AssetError("cannot write asset cache marker");
    }
    const std::string marker_text = marker.dump_pretty(2) + "\n";
    marker_stream.write(marker_text.data(), static_cast<std::streamsize>(marker_text.size()));
    marker_stream.close();
    if (!marker_stream) {
      throw AssetError("cannot write asset cache marker");
    }
    install_staging(staging, entry, manifest);
  } catch (...) {
    std::error_code cleanup_ec;
    fs::remove_all(staging, cleanup_ec);
    throw;
  }
  AssetSyncResult result;
  result.assets_sha256 = manifest.assets_sha256;
  result.cache_hit = false;
  result.cache_path = entry.string();
  result.manifest = manifest;
  result.files_downloaded = files_downloaded;
  result.bytes_downloaded = total_bytes;
  result.elapsed_ms = elapsed_ms();
  result.model_code = manifest.model_code;
  result.variant = manifest.variant;
  return result;
}

}  // namespace shidou::sdk::assets_detail
