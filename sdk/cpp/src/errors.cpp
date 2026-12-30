#include "shidou_sdk/errors.hpp"

namespace shidou::sdk {

namespace {

std::string format_status_message(std::int64_t code, const std::string& name,
                                  const std::string& message, const std::string& method) {
  std::string text = (name.empty() ? std::string("RPC_ERROR") : name) + " (" + std::to_string(code) + ")";
  if (!message.empty()) {
    text += ": " + message;
  }
  if (!method.empty()) {
    text = method + ": " + text;
  }
  return text;
}

}  // namespace

StatusError::StatusError(std::int64_t code, std::string name, const std::string& message,
                         bool retryable, std::int64_t fault_code, std::string fault_short_code,
                         Json payload, std::string method)
    : SdkError(format_status_message(code, name, message, method)),
      code_(code),
      name_(std::move(name)),
      retryable_(retryable),
      fault_code_(fault_code),
      fault_short_code_(std::move(fault_short_code)),
      payload_(std::move(payload)),
      method_(std::move(method)) {}

}  // namespace shidou::sdk
