#include "tls.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/json.hpp"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <csignal>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#endif

#include <openssl/crypto.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/ssl.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>

namespace shidou::sdk {
namespace {

#ifdef _WIN32
using NativeSocket = SOCKET;
constexpr NativeSocket kInvalidSocket = INVALID_SOCKET;
void ensure_network() {
  static std::once_flag flag;
  std::call_once(flag, [] {
    WSADATA data{};
    WSAStartup(MAKEWORD(2, 2), &data);
  });
}
void close_native(NativeSocket fd) {
  if (fd != kInvalidSocket) {
    closesocket(fd);
  }
}
bool set_non_blocking(NativeSocket fd) {
  u_long mode = 1;
  return ioctlsocket(fd, FIONBIO, &mode) == 0;
}
int last_socket_error() { return WSAGetLastError(); }
bool would_block(int error) { return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS; }
bool connect_in_progress(int error) {
  return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS || error == WSAEINVAL;
}
#else
using NativeSocket = int;
constexpr NativeSocket kInvalidSocket = -1;
void ensure_network() {
  static std::once_flag flag;
  std::call_once(flag, [] { std::signal(SIGPIPE, SIG_IGN); });
}
void close_native(NativeSocket fd) {
  if (fd != kInvalidSocket) {
    ::close(fd);
  }
}
bool set_non_blocking(NativeSocket fd) {
  int flags = fcntl(fd, F_GETFL, 0);
  if (flags < 0) {
    return false;
  }
  return fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}
int last_socket_error() { return errno; }
bool would_block(int error) { return error == EAGAIN || error == EWOULDBLOCK; }
bool connect_in_progress(int error) { return error == EINPROGRESS; }
#endif

using Clock = std::chrono::steady_clock;

int remaining_ms(Clock::time_point deadline) {
  auto now = Clock::now();
  if (now >= deadline) {
    return 0;
  }
  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
  return static_cast<int>(std::min<long long>(ms, 60 * 60 * 1000));
}

std::string socket_error_text(int error) {
#ifdef _WIN32
  return "socket error " + std::to_string(error);
#else
  return std::strerror(error);
#endif
}

std::string openssl_error_text() {
  std::string text;
  unsigned long code = 0;
  while ((code = ERR_get_error()) != 0) {
    char buffer[256];
    ERR_error_string_n(code, buffer, sizeof(buffer));
    if (!text.empty()) {
      text += "; ";
    }
    text += buffer;
  }
  if (text.empty()) {
    return "TLS error";
  }
  return text;
}

bool select_wait(NativeSocket fd, bool for_write, int timeout_ms) {
  if (fd == kInvalidSocket) {
    return false;
  }
  auto deadline = Clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));
  while (true) {
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    timeval tv{};
    int wait_ms = remaining_ms(deadline);
    if (timeout_ms >= 0 && wait_ms == 0 && Clock::now() >= deadline) {
      wait_ms = 0;
    }
    tv.tv_sec = wait_ms / 1000;
    tv.tv_usec = (wait_ms % 1000) * 1000;
    int result = 0;
    if (for_write) {
      result = select(static_cast<int>(fd) + 1, nullptr, &set, nullptr, &tv);
    } else {
      result = select(static_cast<int>(fd) + 1, &set, nullptr, nullptr, &tv);
    }
    if (result > 0) {
      return true;
    }
    if (result == 0) {
      return false;
    }
    int error = last_socket_error();
#ifndef _WIN32
    if (error == EINTR) {
      if (timeout_ms >= 0 && Clock::now() >= deadline) {
        return false;
      }
      continue;
    }
#endif
    (void)error;
    (void)would_block;
    return false;
  }
}

std::string trim_copy_local(const std::string& text) {
  std::size_t begin = 0;
  std::size_t end = text.size();
  auto is_space = [](char ch) {
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
  };
  while (begin < end && is_space(text[begin])) {
    ++begin;
  }
  while (end > begin && is_space(text[end - 1])) {
    --end;
  }
  return text.substr(begin, end - begin);
}

std::string lower_ascii(std::string text) {
  for (char& ch : text) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  return text;
}

std::string env_non_empty(const char* name) {
  const char* value = std::getenv(name);
  if (value == nullptr) {
    return "";
  }
  return trim_copy_local(value);
}

std::string read_file_binary(const std::string& path, const std::string& label) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw TlsPinError("cannot read " + label + " " + path);
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

struct X509Deleter {
  void operator()(X509* cert) const {
    if (cert != nullptr) {
      X509_free(cert);
    }
  }
};
using X509Ptr = std::unique_ptr<X509, X509Deleter>;

struct PkeyDeleter {
  void operator()(EVP_PKEY* key) const {
    if (key != nullptr) {
      EVP_PKEY_free(key);
    }
  }
};
using PkeyPtr = std::unique_ptr<EVP_PKEY, PkeyDeleter>;

enum class TrustMode { Pin, DeviceCa, Tofu, Auto };

std::string unique_suffix_local() {
  static std::atomic<std::uint64_t> counter{0};
  const auto now = static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count());
  return std::to_string(now) + "-" + std::to_string(counter.fetch_add(1));
}

X509Ptr parse_der_certificate(const std::string& der) {
  const unsigned char* cursor = reinterpret_cast<const unsigned char*>(der.data());
  const unsigned char* end = cursor + der.size();
  X509* cert = d2i_X509(nullptr, &cursor, static_cast<long>(der.size()));
  if (cert == nullptr || cursor != end) {
    if (cert != nullptr) {
      X509_free(cert);
    }
    ERR_clear_error();
    return nullptr;
  }
  return X509Ptr(cert);
}

std::string name_cn(X509_NAME* name) {
  if (name == nullptr) {
    return "";
  }
  std::string result;
  int index = -1;
  while ((index = X509_NAME_get_index_by_NID(name, NID_commonName, index)) >= 0) {
    X509_NAME_ENTRY* entry = X509_NAME_get_entry(name, index);
    if (entry == nullptr) {
      continue;
    }
    ASN1_STRING* data = X509_NAME_ENTRY_get_data(entry);
    if (data == nullptr) {
      continue;
    }
    unsigned char* utf8 = nullptr;
    const int length = ASN1_STRING_to_UTF8(&utf8, data);
    if (length < 0) {
      continue;
    }
    result.assign(reinterpret_cast<const char*>(utf8), static_cast<std::size_t>(length));
    OPENSSL_free(utf8);
  }
  return result;
}

std::string certificate_cn(X509* cert) { return name_cn(X509_get_subject_name(cert)); }

bool certificate_time_valid(X509* cert) {
  const ASN1_TIME* not_before = X509_get0_notBefore(cert);
  const ASN1_TIME* not_after = X509_get0_notAfter(cert);
  if (not_before == nullptr || not_after == nullptr) {
    return false;
  }
  return X509_cmp_current_time(not_before) < 0 && X509_cmp_current_time(not_after) > 0;
}

bool certificate_is_ec(X509* cert) {
  PkeyPtr key(X509_get_pubkey(cert));
  return key != nullptr && EVP_PKEY_base_id(key.get()) == EVP_PKEY_EC;
}

bool certificate_signature_is_ecdsa(X509* cert) {
  const int nid = X509_get_signature_nid(cert);
  return nid == NID_ecdsa_with_SHA256 || nid == NID_ecdsa_with_SHA384;
}

bool verify_signature_by(X509* child, X509* issuer) {
  if (!certificate_is_ec(child) || !certificate_is_ec(issuer) ||
      !certificate_signature_is_ecdsa(child)) {
    return false;
  }
  PkeyPtr key(X509_get_pubkey(issuer));
  if (key == nullptr) {
    return false;
  }
  return X509_verify(child, key.get()) == 1;
}

void ensure_device_ca(X509* ca) {
  const std::string cn = certificate_cn(ca);
  if (cn != "Shidou Device CA") {
    throw TlsPinError("device CA certificate CN must be 'Shidou Device CA', got '" + cn + "'");
  }
  if (X509_NAME_cmp(X509_get_subject_name(ca), X509_get_issuer_name(ca)) != 0) {
    throw TlsPinError("device CA certificate is not self-issued");
  }
  if (X509_check_ca(ca) <= 0) {
    throw TlsPinError("device CA certificate is not marked CA:TRUE");
  }
  if (!verify_signature_by(ca, ca)) {
    throw TlsPinError("device CA self-signature invalid: unsupported algorithm or signature invalid");
  }
  if (!certificate_time_valid(ca)) {
    throw TlsPinError("device CA certificate is outside its validity window");
  }
}

void check_leaf_against_ca(X509* leaf, X509* ca) {
  if (X509_NAME_cmp(X509_get_subject_name(leaf), X509_get_issuer_name(leaf)) == 0) {
    throw TlsPinError("gateway presented a self-signed certificate");
  }
  if (certificate_cn(leaf).empty()) {
    throw TlsPinError("gateway certificate is missing a subject CN");
  }
  if (X509_NAME_cmp(X509_get_issuer_name(leaf), X509_get_subject_name(ca)) != 0) {
    throw TlsPinError("gateway certificate issuer '" +
                      name_cn(X509_get_issuer_name(leaf)) + "' does not match 'Shidou Device CA'");
  }
  if (!certificate_time_valid(leaf)) {
    throw TlsPinError("gateway certificate is outside its validity window");
  }
  if (!verify_signature_by(leaf, ca)) {
    throw TlsPinError("gateway certificate chain verification failed: certificate signature is invalid");
  }
}

void check_self_signed_leaf(X509* leaf) {
  if (X509_NAME_cmp(X509_get_subject_name(leaf), X509_get_issuer_name(leaf)) != 0) {
    throw TlsPinError(
        "gateway certificate is not self-signed and no trusted Shidou Device CA chain was provided");
  }
  if (certificate_cn(leaf).empty()) {
    throw TlsPinError("gateway certificate is missing a subject CN");
  }
  if (!certificate_time_valid(leaf)) {
    throw TlsPinError("gateway certificate is outside its validity window");
  }
  if (!verify_signature_by(leaf, leaf)) {
    throw TlsPinError("gateway self-signature invalid: unsupported algorithm or signature invalid");
  }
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

std::map<std::string, std::string> load_tofu_pins(const std::filesystem::path& path) {
  std::map<std::string, std::string> pins;
  std::error_code ec;
  if (!std::filesystem::exists(path, ec)) {
    return pins;
  }
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw TlsPinError("cannot read TOFU pin store " + path.string());
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  Json root;
  try {
    root = Json::parse(buffer.str());
  } catch (const std::exception&) {
    throw TlsPinError("malformed TOFU pin store " + path.string());
  }
  if (!root.is_object() || !root.contains("version") || !root.contains("pins") ||
      !root.at("version").is_number() || !root.at("pins").is_object()) {
    throw TlsPinError("malformed TOFU pin store " + path.string());
  }
  std::int64_t version = 0;
  try {
    version = root.at("version").as_int64();
  } catch (const std::exception&) {
    throw TlsPinError("malformed TOFU pin store " + path.string());
  }
  if (version != 1) {
    throw TlsPinError("unsupported TOFU pin store version " + std::to_string(version) + " in " +
                      path.string());
  }
  for (const auto& [sn, value] : root.at("pins").as_object()) {
    if (!value.is_string()) {
      throw TlsPinError("malformed TOFU pin entry for " + sn);
    }
    const std::string normalized = lower_ascii(trim_copy_local(value.as_string()));
    if (!is_hex64(normalized)) {
      throw TlsPinError("malformed TOFU pin entry for " + sn);
    }
    pins[sn] = normalized;
  }
  return pins;
}

void write_tofu_pins(const std::filesystem::path& path,
                     const std::map<std::string, std::string>& pins) {
  Json root = Json::object();
  root["version"] = 1;
  Json pins_json = Json::object();
  for (const auto& [sn, digest] : pins) {
    pins_json[sn] = digest;
  }
  root["pins"] = std::move(pins_json);
  const std::string text = root.dump_pretty(2) + "\n";
  std::error_code ec;
  if (!path.parent_path().empty()) {
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) {
      throw TlsPinError("cannot create TOFU pin store directory " + path.parent_path().string() +
                        ": " + ec.message());
    }
  }
  const std::filesystem::path tmp =
      path.parent_path() /
      ("." + path.filename().string() + ".tmp." + unique_suffix_local());
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    if (!out) {
      throw TlsPinError("cannot write TOFU pin store " + path.string());
    }
    out.write(text.data(), static_cast<std::streamsize>(text.size()));
    out.close();
    if (!out) {
      std::error_code cleanup;
      std::filesystem::remove(tmp, cleanup);
      throw TlsPinError("cannot write TOFU pin store " + path.string());
    }
  }
#ifndef _WIN32
  ::chmod(tmp.string().c_str(), 0600);
#endif
  if (std::filesystem::exists(path, ec)) {
    std::filesystem::remove(path, ec);
    ec.clear();
  }
  std::filesystem::rename(tmp, path, ec);
  if (ec) {
    std::error_code cleanup;
    std::filesystem::remove(path, cleanup);
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
      cleanup.clear();
      std::filesystem::remove(tmp, cleanup);
      throw TlsPinError("cannot write TOFU pin store " + path.string() + ": " + ec.message());
    }
  }
}

std::string verify_or_store_tofu(const std::string& store_path, const std::string& sn,
                                 const std::string& der) {
  const std::string actual = fingerprint_from_der(der);
  const std::filesystem::path path(store_path);
  auto pins = load_tofu_pins(path);
  auto it = pins.find(sn);
  if (it != pins.end()) {
    if (it->second != actual) {
      throw TlsPinError("TOFU pinned fingerprint mismatch for sn " + sn + ": expected " + it->second +
                        ", got " + actual);
    }
    return actual;
  }
  pins[sn] = actual;
  write_tofu_pins(path, pins);
  return actual;
}

}  // namespace

std::string resolve_tofu_store_path(const std::string& cache_dir,
                                    const std::string& explicit_store) {
  const std::string explicit_trimmed = trim_copy_local(explicit_store);
  if (!explicit_trimmed.empty()) {
    return explicit_trimmed;
  }
  for (const char* env_name : {"SHIDOU_TOFU_STORE", "SHIDOU_KNOWN_HOSTS"}) {
    const std::string env_store = env_non_empty(env_name);
    if (!env_store.empty()) {
      return env_store;
    }
  }
  const std::string cache_trimmed = trim_copy_local(cache_dir);
  if (!cache_trimmed.empty()) {
    return (std::filesystem::path(cache_trimmed) / "tofu_pins.json").string();
  }
  std::filesystem::path cache_root;
  const std::string env_cache = env_non_empty("SHIDOU_CACHE_DIR");
  if (!env_cache.empty()) {
    cache_root = std::filesystem::path(env_cache);
  } else {
#ifdef _WIN32
    std::string base = env_non_empty("LOCALAPPDATA");
    if (base.empty()) {
      base = env_non_empty("USERPROFILE");
    }
    if (!base.empty()) {
      cache_root = std::filesystem::path(base) / ".cache" / "shidou";
    } else {
      cache_root = std::filesystem::temp_directory_path() / "shidou-cache";
    }
#else
    std::string base = env_non_empty("XDG_CACHE_HOME");
    if (!base.empty()) {
      cache_root = std::filesystem::path(base) / "shidou";
    } else {
      base = env_non_empty("HOME");
      if (!base.empty()) {
        cache_root = std::filesystem::path(base) / ".cache" / "shidou";
      } else {
        cache_root = std::filesystem::temp_directory_path() / "shidou-cache";
      }
    }
#endif
  }
  return (cache_root / "tofu_pins.json").string();
}

std::string sha256_hex(const std::string& bytes) {
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int length = 0;
  if (EVP_Digest(bytes.data(), bytes.size(), digest.data(), &length, EVP_sha256(), nullptr) != 1) {
    throw SdkError("SHA-256 digest failed");
  }
  static constexpr char kHex[] = "0123456789abcdef";
  std::string out;
  out.reserve(static_cast<std::size_t>(length) * 2);
  for (unsigned int i = 0; i < length; ++i) {
    out.push_back(kHex[(digest[i] >> 4) & 0x0F]);
    out.push_back(kHex[digest[i] & 0x0F]);
  }
  return out;
}

Sha256::Sha256() : context_(EVP_MD_CTX_new()) {
  if (context_ == nullptr || EVP_DigestInit_ex(static_cast<EVP_MD_CTX*>(context_), EVP_sha256(), nullptr) != 1) {
    if (context_ != nullptr) {
      EVP_MD_CTX_free(static_cast<EVP_MD_CTX*>(context_));
      context_ = nullptr;
    }
    throw SdkError("cannot initialize SHA-256");
  }
}

Sha256::~Sha256() {
  if (context_ != nullptr) {
    EVP_MD_CTX_free(static_cast<EVP_MD_CTX*>(context_));
  }
}

void Sha256::update(const void* data, std::size_t length) {
  if (finished_ || context_ == nullptr) {
    throw SdkError("SHA-256 hasher is not active");
  }
  if (length == 0) {
    return;
  }
  if (EVP_DigestUpdate(static_cast<EVP_MD_CTX*>(context_), data, length) != 1) {
    throw SdkError("SHA-256 update failed");
  }
}

std::string Sha256::finish_hex() {
  if (context_ == nullptr) {
    throw SdkError("SHA-256 hasher is not active");
  }
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int length = 0;
  EVP_DigestFinal_ex(static_cast<EVP_MD_CTX*>(context_), digest.data(), &length);
  finished_ = true;
  static constexpr char kHex[] = "0123456789abcdef";
  std::string out;
  out.reserve(static_cast<std::size_t>(length) * 2);
  for (unsigned int i = 0; i < length; ++i) {
    out.push_back(kHex[(digest[i] >> 4) & 0x0F]);
    out.push_back(kHex[digest[i] & 0x0F]);
  }
  return out;
}

std::string fingerprint_from_der(const std::string& der) { return sha256_hex(der); }

std::string normalize_fingerprint(const std::string& value) {
  auto is_space = [](unsigned char ch) {
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
  };
  std::size_t begin = 0;
  std::size_t end = value.size();
  while (begin < end && is_space(static_cast<unsigned char>(value[begin]))) {
    ++begin;
  }
  while (end > begin && is_space(static_cast<unsigned char>(value[end - 1]))) {
    --end;
  }
  std::string text = value.substr(begin, end - begin);
  for (char& ch : text) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  if (text.rfind("sha256:", 0) == 0) {
    text.erase(0, 7);
  }
  std::string clean;
  clean.reserve(text.size());
  for (char ch : text) {
    if (ch == ':' || ch == ' ' || ch == '-' || ch == '\t' || ch == '\r' || ch == '\n') {
      continue;
    }
    clean.push_back(ch);
  }
  bool valid = clean.size() == 64;
  for (char ch : clean) {
    if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f'))) {
      valid = false;
      break;
    }
  }
  if (!valid) {
    throw TlsPinError("certificate fingerprint must be a SHA-256 hex digest");
  }
  return clean;
}

// Public Shidou Device CA root certificate embedded for zero-config TLS 1.3
// verification of provisioned production gateways. No private key is shipped.
constexpr const char* kBuiltinDeviceCaPem =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIBfDCCASKgAwIBAgIUIm7D8cslovls0I6MAP3Dj5CKE+wwCgYIKoZIzj0EAwIw\n"
    "GzEZMBcGA1UEAwwQU2hpZG91IERldmljZSBDQTAgFw0yMDAxMDEwMDAwMDBaGA8y\n"
    "MDUwMDEwMTAwMDAwMFowGzEZMBcGA1UEAwwQU2hpZG91IERldmljZSBDQTBZMBMG\n"
    "ByqGSM49AgEGCCqGSM49AwEHA0IABAxObneNmc4dVn0jNCAJv3xxSMPm3JmKmLhr\n"
    "rXVLFoD924qCmssa3a5YeO09XowHswMPc2fj1d0/GCgb08o8cHGjQjBAMA8GA1Ud\n"
    "EwEB/wQFMAMBAf8wDgYDVR0PAQH/BAQDAgKEMB0GA1UdDgQWBBSEGapgebqpKJQk\n"
    "vfaogPTBa2wDAjAKBggqhkjOPQQDAgNIADBFAiBJECw8c6VwEut7vlBqJzMPEo3X\n"
    "86BxsX4+HXNfL8gIrgIhAJF8k33EZVZbhJeL6ZAasUPWTSJ+BSExlkWHYeff9xKb\n"
    "-----END CERTIFICATE-----\n";

std::string decode_certificate_der_bytes(const std::string& raw, const std::string& source_label) {
  const std::string begin_marker = "-----BEGIN CERTIFICATE-----";
  const std::string end_marker = "-----END CERTIFICATE-----";
  auto start = raw.find(begin_marker);
  if (start != std::string::npos) {
    auto body_start = start + begin_marker.size();
    auto end = raw.find(end_marker, body_start);
    if (end == std::string::npos) {
      throw TlsPinError("malformed PEM certificate in " + source_label);
    }
    std::string body = raw.substr(body_start, end - body_start);
    try {
      return base64_decode(body);
    } catch (const std::exception& exc) {
      throw TlsPinError("malformed PEM certificate in " + source_label + ": " + exc.what());
    }
  }
  if (raw.empty()) {
    throw TlsPinError("empty certificate data from " + source_label);
  }
  return raw;
}

std::string load_certificate_der_for(const std::string& cert_path, const std::string& label) {
  std::string raw = read_file_binary(cert_path, label);
  return decode_certificate_der_bytes(raw, cert_path);
}

std::string default_device_ca_pem() { return std::string(kBuiltinDeviceCaPem); }

std::string load_certificate_der(const std::string& cert_path) {
  return load_certificate_der_for(cert_path, "certificate pin source");
}

struct TlsConnection::Impl {
  NativeSocket fd = kInvalidSocket;
  SSL_CTX* ctx = nullptr;
  SSL* ssl = nullptr;
  TrustMode trust_mode = TrustMode::Pin;
  std::string subject_cn;
  std::string leaf_der;
  bool self_signed = false;
  std::string tofu_store;
};

TlsConnection::~TlsConnection() { close(); }

void TlsConnection::close() {
  if (!impl_) {
    return;
  }
  if (impl_->ssl != nullptr) {
    SSL_shutdown(impl_->ssl);
    SSL_free(impl_->ssl);
    impl_->ssl = nullptr;
  }
  if (impl_->ctx != nullptr) {
    SSL_CTX_free(impl_->ctx);
    impl_->ctx = nullptr;
  }
  close_native(impl_->fd);
  impl_->fd = kInvalidSocket;
}

std::unique_ptr<TlsConnection> TlsConnection::connect(const std::string& host, std::uint16_t port,
                                                      const std::string& cert_path,
                                                      const std::string& cert_fingerprint,
                                                      double timeout_s) {
  if (cert_fingerprint.empty() && cert_path.empty()) {
    throw TlsPinError(
        "either cert_path or cert_fingerprint is required to pin the gateway certificate");
  }
  TlsClientOptions options;
  options.cert_path = cert_path;
  options.cert_fingerprint = cert_fingerprint;
  return connect_with_options(host, port, options, timeout_s);
}

std::unique_ptr<TlsConnection> TlsConnection::connect_with_options(
    const std::string& host, std::uint16_t port, const TlsClientOptions& options,
    double timeout_s) {
  std::string expected_pin;
  TrustMode trust_mode = TrustMode::Pin;
  bool effective_allow_dev_tofu = options.allow_dev_tofu;
  X509Ptr device_ca;
  std::string tofu_store;
  if (!options.cert_fingerprint.empty()) {
    expected_pin = normalize_fingerprint(options.cert_fingerprint);
  } else if (!options.cert_path.empty()) {
    expected_pin = fingerprint_from_der(load_certificate_der(options.cert_path));
  } else if (!options.device_ca_path.empty()) {
    trust_mode = TrustMode::DeviceCa;
    const std::string ca_der = load_certificate_der_for(options.device_ca_path, "device CA");
    device_ca = parse_der_certificate(ca_der);
    if (!device_ca) {
      throw TlsPinError("invalid device CA " + options.device_ca_path +
                        ": certificate is not valid DER");
    }
    try {
      ensure_device_ca(device_ca.get());
    } catch (const TlsPinError& exc) {
      throw TlsPinError("invalid device CA " + options.device_ca_path + ": " + exc.what());
    }
  } else if (options.tofu) {
    trust_mode = TrustMode::Tofu;
  } else {
    const std::string builtin_ca = trim_copy_local(default_device_ca_pem());
    if (!builtin_ca.empty()) {
      trust_mode = TrustMode::DeviceCa;
      effective_allow_dev_tofu = true;
      const std::string ca_der =
          decode_certificate_der_bytes(builtin_ca, "built-in Shidou Device CA");
      device_ca = parse_der_certificate(ca_der);
      if (!device_ca) {
        throw TlsPinError("invalid built-in Shidou Device CA: certificate is not valid DER");
      }
      try {
        ensure_device_ca(device_ca.get());
      } catch (const TlsPinError& exc) {
        throw TlsPinError(std::string("invalid built-in Shidou Device CA: ") + exc.what());
      }
    } else {
      trust_mode = TrustMode::Auto;
    }
  }
  if (trust_mode != TrustMode::Pin) {
    tofu_store = resolve_tofu_store_path(options.cache_dir, options.tofu_store);
  }
  ensure_network();

  auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                     std::chrono::duration<double>(std::max(0.0, timeout_s)));

  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_protocol = IPPROTO_TCP;
  addrinfo* results = nullptr;
  std::string port_text = std::to_string(port);
  int gai = getaddrinfo(host.c_str(), port_text.c_str(), &hints, &results);
  if (gai != 0 || results == nullptr) {
#ifdef _WIN32
    std::string reason = "getaddrinfo failed: " + std::to_string(gai);
#else
    std::string reason = std::string("getaddrinfo failed: ") + gai_strerror(gai);
#endif
    throw SdkError("failed to resolve " + host + ":" + port_text + ": " + reason);
  }

  NativeSocket fd = kInvalidSocket;
  std::string last_error;
  bool timed_out = false;
  for (addrinfo* entry = results; entry != nullptr; entry = entry->ai_next) {
    NativeSocket candidate = socket(entry->ai_family, entry->ai_socktype, entry->ai_protocol);
    if (candidate == kInvalidSocket) {
      last_error = socket_error_text(last_socket_error());
      continue;
    }
    int no_delay = 1;
    setsockopt(candidate, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&no_delay),
               sizeof(no_delay));
    if (!set_non_blocking(candidate)) {
      last_error = "failed to set non-blocking mode";
      close_native(candidate);
      continue;
    }
    int rc = ::connect(candidate, entry->ai_addr, static_cast<int>(entry->ai_addrlen));
    bool connected = rc == 0;
    if (!connected) {
      int error = last_socket_error();
      if (connect_in_progress(error)) {
        if (remaining_ms(deadline) <= 0) {
          timed_out = true;
          close_native(candidate);
          break;
        }
        if (select_wait(candidate, true, remaining_ms(deadline))) {
          int so_error = 0;
          socklen_t so_length = sizeof(so_error);
          if (getsockopt(candidate, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&so_error),
                         &so_length) == 0 &&
              so_error == 0) {
            connected = true;
          } else {
            last_error = socket_error_text(so_error);
          }
        } else {
          timed_out = remaining_ms(deadline) <= 0;
          last_error = "connection timed out";
        }
      } else {
        last_error = socket_error_text(error);
      }
    }
    if (connected) {
      fd = candidate;
      break;
    }
    close_native(candidate);
    if (timed_out) {
      break;
    }
  }
  freeaddrinfo(results);
  if (fd == kInvalidSocket) {
    if (timed_out) {
      throw TimeoutError("connection to " + host + ":" + port_text + " timed out");
    }
    throw SdkError("failed to connect to " + host + ":" + port_text + ": " + last_error);
  }

  auto connection = std::unique_ptr<TlsConnection>(new TlsConnection());
  connection->impl_ = std::make_unique<Impl>();
  connection->impl_->fd = fd;
  connection->impl_->trust_mode = trust_mode;
  connection->impl_->tofu_store = tofu_store;

  SSL_CTX* ctx = SSL_CTX_new(TLS_client_method());
  if (ctx == nullptr) {
    std::string reason = openssl_error_text();
    connection->close();
    throw TlsPinError("cannot create TLS context: " + reason);
  }
  connection->impl_->ctx = ctx;
  SSL_CTX_set_min_proto_version(ctx, TLS1_3_VERSION);
  SSL_CTX_set_max_proto_version(ctx, TLS1_3_VERSION);
  SSL_CTX_set_verify(ctx, SSL_VERIFY_NONE, nullptr);
  SSL_CTX_set_ciphersuites(ctx, "TLS_AES_256_GCM_SHA384:TLS_CHACHA20_POLY1305_SHA256");
  SSL* ssl = SSL_new(ctx);
  if (ssl == nullptr) {
    std::string reason = openssl_error_text();
    connection->close();
    throw TlsPinError("cannot create TLS session: " + reason);
  }
  connection->impl_->ssl = ssl;
  SSL_set_fd(ssl, static_cast<int>(fd));
  SSL_set_connect_state(ssl);

  while (true) {
    ERR_clear_error();
    int rc = SSL_connect(ssl);
    if (rc == 1) {
      break;
    }
    int error = SSL_get_error(ssl, rc);
    if (error == SSL_ERROR_WANT_READ || error == SSL_ERROR_WANT_WRITE) {
      int wait_ms = remaining_ms(deadline);
      if (wait_ms <= 0) {
        connection->close();
        throw TimeoutError("TLS handshake with " + host + ":" + port_text + " timed out");
      }
      bool ready = error == SSL_ERROR_WANT_READ ? connection->wait_readable(wait_ms)
                                                : connection->wait_writable(wait_ms);
      if (!ready) {
        if (remaining_ms(deadline) <= 0) {
          connection->close();
          throw TimeoutError("TLS handshake with " + host + ":" + port_text + " timed out");
        }
        continue;
      }
      continue;
    }
    std::string reason = openssl_error_text();
    connection->close();
    throw TlsPinError("TLS 1.3 handshake with " + host + ":" + port_text + " failed: " + reason);
  }

  if (SSL_version(ssl) != TLS1_3_VERSION) {
    std::string version = SSL_get_version(ssl);
    connection->close();
    throw TlsPinError("gateway negotiated " + version + " instead of TLSv1.3");
  }

  X509* peer = SSL_get1_peer_certificate(ssl);
  if (peer == nullptr) {
    connection->close();
    throw TlsPinError("gateway did not present a certificate");
  }
  X509Ptr peer_guard(peer);
  int der_length = i2d_X509(peer, nullptr);
  if (der_length <= 0) {
    connection->close();
    throw TlsPinError("cannot encode gateway certificate");
  }
  unsigned char* der = nullptr;
  unsigned char* cursor = nullptr;
  der = static_cast<unsigned char*>(OPENSSL_malloc(static_cast<std::size_t>(der_length)));
  if (der == nullptr) {
    connection->close();
    throw TlsPinError("cannot encode gateway certificate");
  }
  cursor = der;
  i2d_X509(peer, &cursor);
  std::string der_bytes(reinterpret_cast<const char*>(der), static_cast<std::size_t>(der_length));
  OPENSSL_free(der);

  if (trust_mode == TrustMode::Pin) {
    std::string actual_pin = fingerprint_from_der(der_bytes);
    if (actual_pin.size() != expected_pin.size() ||
        CRYPTO_memcmp(actual_pin.data(), expected_pin.data(), actual_pin.size()) != 0) {
      connection->close();
      throw TlsPinError("gateway certificate fingerprint does not match the configured pin");
    }
    return connection;
  }

  connection->impl_->leaf_der = der_bytes;
  switch (trust_mode) {
    case TrustMode::DeviceCa: {
      try {
        check_leaf_against_ca(peer, device_ca.get());
        connection->impl_->self_signed = false;
      } catch (const TlsPinError& chain_error) {
        if (!effective_allow_dev_tofu) {
          connection->close();
          throw TlsPinError(
              std::string("gateway certificate verification against 'Shidou Device CA' failed: ") +
              chain_error.what());
        }
        try {
          check_self_signed_leaf(peer);
          connection->impl_->self_signed = true;
        } catch (const TlsPinError& self_error) {
          connection->close();
          throw TlsPinError(
              std::string("gateway certificate verification against 'Shidou Device CA' failed: ") +
              chain_error.what() + "; " + self_error.what());
        }
      }
      break;
    }
    case TrustMode::Tofu: {
      try {
        check_self_signed_leaf(peer);
      } catch (const TlsPinError& exc) {
        connection->close();
        throw TlsPinError(
            std::string("gateway certificate is not a valid self-signed dev certificate: ") +
            exc.what());
      }
      connection->impl_->self_signed = true;
      break;
    }
    case TrustMode::Auto: {
      try {
        check_self_signed_leaf(peer);
      } catch (const TlsPinError& exc) {
        connection->close();
        throw exc;
      }
      connection->impl_->self_signed = true;
      break;
    }
    case TrustMode::Pin:
      break;
  }
  connection->impl_->subject_cn = certificate_cn(peer);
  return connection;
}

bool TlsConnection::trust_verification_required() const {
  return impl_ != nullptr && impl_->trust_mode != TrustMode::Pin;
}

void TlsConnection::verify_handshake_identity(const std::string& sn_raw,
                                              const std::string& profile_raw) const {
  if (!impl_ || impl_->trust_mode == TrustMode::Pin) {
    return;
  }
  const std::string sn = trim_copy_local(sn_raw);
  if (sn.empty()) {
    throw TlsPinError(
        "gateway hello_ack did not include a serial for certificate identity verification");
  }
  const std::string profile = trim_copy_local(profile_raw);
  if (impl_->subject_cn != sn) {
    throw TlsPinError("gateway certificate CN mismatch: certificate CN '" + impl_->subject_cn +
                      "' does not match handshake sn '" + sn + "'");
  }
  if (impl_->self_signed) {
    const std::string label = profile.empty() ? "unknown" : profile;
    if (label != "dev") {
      throw TlsPinError("self-signed gateway certificate on profile '" + label +
                        "' is rejected; provision a Shidou Device CA chain or pin the certificate");
    }
    verify_or_store_tofu(impl_->tofu_store, sn, impl_->leaf_der);
  }
}

void TlsConnection::verify_https_peer(const std::string& expected_sn_raw,
                                      const std::string& header_sn_raw,
                                      const std::string& header_profile_raw) const {
  if (!impl_ || impl_->trust_mode == TrustMode::Pin) {
    return;
  }
  const std::string expected = trim_copy_local(expected_sn_raw);
  const std::string header = trim_copy_local(header_sn_raw);
  const std::string sn = !expected.empty() ? expected : header;
  if (sn.empty()) {
    throw TlsPinError(
        "gateway HTTPS response did not include X-Shidou-Sn for certificate identity verification");
  }
  if (!expected.empty() && !header.empty() && lower_ascii(header) != lower_ascii(expected)) {
    throw TlsPinError("gateway HTTPS response serial mismatch: expected " + expected +
                      ", response reports " + header);
  }
  const std::string profile = trim_copy_local(header_profile_raw);
  if (impl_->subject_cn != sn) {
    throw TlsPinError("gateway certificate CN mismatch: certificate CN '" + impl_->subject_cn +
                      "' does not match handshake sn '" + sn + "'");
  }
  if (impl_->self_signed) {
    const std::string label = profile.empty() ? "unknown" : profile;
    if (label != "dev") {
      throw TlsPinError("self-signed gateway certificate on profile '" + label +
                        "' is rejected; provision a Shidou Device CA chain or pin the certificate");
    }
    verify_or_store_tofu(impl_->tofu_store, sn, impl_->leaf_der);
  }
}

TlsConnection::IoStatus TlsConnection::read_some(void* buffer, std::size_t length,
                                                 std::size_t& bytes_read, std::string& error) {
  bytes_read = 0;
  if (!impl_ || impl_->ssl == nullptr) {
    error = "TLS connection is closed";
    return IoStatus::Error;
  }
  ERR_clear_error();
  int capped = static_cast<int>(std::min<std::size_t>(
      length, static_cast<std::size_t>(std::numeric_limits<int>::max())));
  int rc = SSL_read(impl_->ssl, buffer, capped);
  if (rc > 0) {
    bytes_read = static_cast<std::size_t>(rc);
    return IoStatus::Ok;
  }
  int ssl_error = SSL_get_error(impl_->ssl, rc);
  switch (ssl_error) {
    case SSL_ERROR_WANT_READ:
      return IoStatus::WantRead;
    case SSL_ERROR_WANT_WRITE:
      return IoStatus::WantWrite;
    case SSL_ERROR_ZERO_RETURN:
      return IoStatus::Eof;
    case SSL_ERROR_SYSCALL:
      if (rc == 0) {
        return IoStatus::Eof;
      }
      error = openssl_error_text();
      return IoStatus::Error;
    default:
      error = openssl_error_text();
      return IoStatus::Error;
  }
}

TlsConnection::IoStatus TlsConnection::write_some(const void* buffer, std::size_t length,
                                                  std::size_t& bytes_written, std::string& error) {
  bytes_written = 0;
  if (!impl_ || impl_->ssl == nullptr) {
    error = "TLS connection is closed";
    return IoStatus::Error;
  }
  ERR_clear_error();
  int capped = static_cast<int>(std::min<std::size_t>(
      length, static_cast<std::size_t>(std::numeric_limits<int>::max())));
  int rc = SSL_write(impl_->ssl, buffer, capped);
  if (rc > 0) {
    bytes_written = static_cast<std::size_t>(rc);
    return IoStatus::Ok;
  }
  int ssl_error = SSL_get_error(impl_->ssl, rc);
  switch (ssl_error) {
    case SSL_ERROR_WANT_READ:
      return IoStatus::WantRead;
    case SSL_ERROR_WANT_WRITE:
      return IoStatus::WantWrite;
    case SSL_ERROR_ZERO_RETURN:
      return IoStatus::Eof;
    case SSL_ERROR_SYSCALL:
      if (rc == 0) {
        return IoStatus::Eof;
      }
      error = openssl_error_text();
      return IoStatus::Error;
    default:
      error = openssl_error_text();
      return IoStatus::Error;
  }
}

bool TlsConnection::wait_readable(int timeout_ms) {
  if (!impl_) {
    return false;
  }
  return select_wait(impl_->fd, false, timeout_ms);
}

bool TlsConnection::wait_writable(int timeout_ms) {
  if (!impl_) {
    return false;
  }
  return select_wait(impl_->fd, true, timeout_ms);
}

void TlsConnection::write_all(const std::string& data, double timeout_s) {
  auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                     std::chrono::duration<double>(std::max(0.0, timeout_s)));
  std::size_t offset = 0;
  while (offset < data.size()) {
    std::size_t written = 0;
    std::string error;
    IoStatus status = write_some(data.data() + offset, data.size() - offset, written, error);
    if (status == IoStatus::Ok) {
      offset += written;
      continue;
    }
    if (status == IoStatus::WantRead || status == IoStatus::WantWrite) {
      int wait_ms = remaining_ms(deadline);
      if (wait_ms <= 0) {
        throw TimeoutError("timed out writing to gateway");
      }
      bool ready = status == IoStatus::WantRead ? wait_readable(wait_ms) : wait_writable(wait_ms);
      if (!ready && remaining_ms(deadline) <= 0) {
        throw TimeoutError("timed out writing to gateway");
      }
      continue;
    }
    if (status == IoStatus::Eof) {
      throw ConnectionClosedError("gateway closed the connection while writing");
    }
    throw SdkError(error.empty() ? "TLS write failed" : error);
  }
}

std::size_t TlsConnection::read_exact(void* buffer, std::size_t length, double timeout_s) {
  auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                     std::chrono::duration<double>(std::max(0.0, timeout_s)));
  auto* out = static_cast<char*>(buffer);
  std::size_t offset = 0;
  while (offset < length) {
    std::size_t read = 0;
    std::string error;
    IoStatus status = read_some(out + offset, length - offset, read, error);
    if (status == IoStatus::Ok) {
      offset += read;
      continue;
    }
    if (status == IoStatus::WantRead || status == IoStatus::WantWrite) {
      int wait_ms = remaining_ms(deadline);
      if (wait_ms <= 0) {
        throw TimeoutError("timed out reading from gateway");
      }
      bool ready = status == IoStatus::WantRead ? wait_readable(wait_ms) : wait_writable(wait_ms);
      if (!ready && remaining_ms(deadline) <= 0) {
        throw TimeoutError("timed out reading from gateway");
      }
      continue;
    }
    if (status == IoStatus::Eof) {
      return offset;
    }
    throw SdkError(error.empty() ? "TLS read failed" : error);
  }
  return offset;
}

}  // namespace shidou::sdk
