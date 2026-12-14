#include "web/http_common.h"

#include <cerrno>

#include "socket_platform.h"

namespace ec_glove::web {

std::unique_ptr<httplib::Server> MakeServer(std::size_t worker_threads) {
  auto server = std::make_unique<httplib::Server>();
  // A calibration server must own its port exclusively. SOEM sessions must
  // not be randomly shared between duplicate processes through SO_REUSEPORT.
#ifdef _WIN32
  constexpr int bind_option = SO_EXCLUSIVEADDRUSE;
#else
  constexpr int bind_option = SO_REUSEADDR;
#endif
  server->set_socket_options(
      [](socket_t socket) { (void)httplib::set_socket_opt(socket, SOL_SOCKET, bind_option, 1); });
  server->new_task_queue = [worker_threads] { return new httplib::ThreadPool(worker_threads); };
  server->set_read_timeout(std::chrono::seconds(5));
  server->set_write_timeout(std::chrono::seconds(5));
  server->set_idle_interval(std::chrono::milliseconds(100));
  // Payloads here are tiny JSON bodies; refuse anything larger up front.
  server->set_payload_max_length(64 * 1024);
  return server;
}

Result BindHttpServer(httplib::Server& server, std::uint16_t port) {
  int socket_error = 0;
  std::string stage;
  server.set_error_logger([&](const httplib::Error& error, const httplib::Request*) {
    socket_error = net::Error();
    stage = httplib::to_string(error);
  });

  const bool bound = server.bind_to_port("0.0.0.0", port);
  const int fallback_error = net::Error();
  server.set_error_logger({});
  if (bound)
    return {};
  if (!socket_error)
    socket_error = fallback_error;
  const auto message = socket_error ? net::Message(socket_error) : "unknown socket error";
  return Result::Error(ResultCode::kTransportError, "could not bind/listen on 0.0.0.0:" + std::to_string(port) + ": " +
                                                        (stage.empty() ? "" : stage + ": ") + message +
                                                        " (errno=" + std::to_string(socket_error) +
                                                        "); check the port owner or choose another port with --port");
}

void SendJson(httplib::Response& response, int status, const nlohmann::json& body) {
  response.status = status;
  response.set_content(body.dump(), "application/json; charset=utf-8");
}

void SendResult(httplib::Response& response, const Result& result) {
  SendJson(response, result ? 200 : 409, {{"ok", static_cast<bool>(result)}, {"message", result.message}});
}

std::optional<nlohmann::json> ParseJsonBody(const httplib::Request& request, httplib::Response& response) {
  const nlohmann::json body = nlohmann::json::parse(request.body, nullptr, false);
  if (body.is_discarded()) {
    SendJson(response, 400, {{"ok", false}, {"message", "request body is not valid JSON"}});
    return std::nullopt;
  }
  return body;
}

bool ValidateDisconnectRequest(const httplib::Request& request, httplib::Response& response) {
  if (request.body.empty())
    return true;
  const auto body = ParseJsonBody(request, response);
  if (!body)
    return false;
  if (!body->is_object() || (body->contains("persist") && !body->at("persist").is_boolean())) {
    SendJson(response, 400, {{"ok", false}, {"message", "expected an object with optional boolean persist"}});
    return false;
  }
  if (!body->value("persist", true)) {
    SendJson(response, 400, {{"ok", false}, {"message", "仅支持保存零点后断开，请省略 persist 或设为 true"}});
    return false;
  }
  return true;
}

}  // namespace ec_glove::web
