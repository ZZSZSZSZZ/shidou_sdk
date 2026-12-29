#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace shidou::sdk {

std::string default_device_ca_pem();
std::string normalize_fingerprint(const std::string& value);
std::string resolve_tofu_store_path(const std::string& cache_dir,
                                    const std::string& explicit_store);

struct TlsClientOptions {
  std::string cert_path;
  std::string cert_fingerprint;
  std::string device_ca_path;
  bool tofu = false;
  bool allow_dev_tofu = false;
  std::string tofu_store;
  std::string cache_dir;
};

std::string load_certificate_der(const std::string& cert_path);
std::string fingerprint_from_der(const std::string& der);
std::string sha256_hex(const std::string& bytes);

class Sha256 {
 public:
  Sha256();
  ~Sha256();
  Sha256(const Sha256&) = delete;
  Sha256& operator=(const Sha256&) = delete;

  void update(const void* data, std::size_t length);
  std::string finish_hex();

 private:
  void* context_ = nullptr;
  bool finished_ = false;
};

class TlsConnection {
 public:
  enum class IoStatus { Ok, WantRead, WantWrite, Eof, Error };

  static std::unique_ptr<TlsConnection> connect(const std::string& host, std::uint16_t port,
                                                const std::string& cert_path,
                                                const std::string& cert_fingerprint,
                                                double timeout_s);

  static std::unique_ptr<TlsConnection> connect_with_options(const std::string& host,
                                                             std::uint16_t port,
                                                             const TlsClientOptions& options,
                                                             double timeout_s);

  ~TlsConnection();
  TlsConnection(const TlsConnection&) = delete;
  TlsConnection& operator=(const TlsConnection&) = delete;

  bool trust_verification_required() const;
  void verify_handshake_identity(const std::string& sn, const std::string& profile) const;
  void verify_https_peer(const std::string& expected_sn, const std::string& header_sn,
                         const std::string& header_profile) const;

  IoStatus read_some(void* buffer, std::size_t length, std::size_t& bytes_read, std::string& error);
  IoStatus write_some(const void* buffer, std::size_t length, std::size_t& bytes_written,
                      std::string& error);
  bool wait_readable(int timeout_ms);
  bool wait_writable(int timeout_ms);

  void write_all(const std::string& data, double timeout_s);
  std::size_t read_exact(void* buffer, std::size_t length, double timeout_s);

  void close();

 private:
  TlsConnection() = default;
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace shidou::sdk
