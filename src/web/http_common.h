// Shared cpp-httplib/nlohmann-json helpers for the calibration web UIs.
#pragma once

#include <httplib.h>

#include <cstddef>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>

#include "ec_glove/types.h"

namespace ec_glove::web {

/// Thread-pooled server with sane read/write timeouts.
std::unique_ptr<httplib::Server> MakeServer(std::size_t worker_threads = 8);

/// Bind all IPv4 interfaces before printing startup success. Reports the
/// socket stage and errno on failure; call listen_after_bind() on success.
Result BindHttpServer(httplib::Server& server, std::uint16_t port);

void SendJson(httplib::Response& response, int status, const nlohmann::json& body);

/// 200 on success, 409 on failure; body is {"ok":bool,"message":...}.
void SendResult(httplib::Response& response, const Result& result);

/// Parses the request body as JSON; on failure sends a 400 and returns null.
std::optional<nlohmann::json> ParseJsonBody(const httplib::Request& request, httplib::Response& response);

/// Reject legacy requests that explicitly opted out of firmware persistence.
bool ValidateDisconnectRequest(const httplib::Request& request, httplib::Response& response);

}  // namespace ec_glove::web
