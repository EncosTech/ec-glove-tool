#include "web/discovery_routes.h"

#include "web/http_common.h"

namespace ec_glove::web {

void RegisterDiscoveryRoutes(httplib::Server& server, EncoderSession& session) {
  server.Get("/api/interfaces", [](const httplib::Request&, httplib::Response& response) {
    auto interfaces = nlohmann::json::array();
    for (const auto& adapter : SoemMaster::ListInterfaces()) {
      interfaces.push_back({{"name", adapter.name}, {"description", adapter.description}});
    }
    SendJson(response, 200, {{"ok", true}, {"interfaces", interfaces}});
  });
  server.Post("/api/slaves/scan", [&session](const httplib::Request& request, httplib::Response& response) {
    const auto body = ParseJsonBody(request, response);
    if (!body)
      return;
    if (!body->contains("interface") || !(*body)["interface"].is_string()) {
      SendJson(response, 400, {{"ok", false}, {"message", "interface must be a network adapter name"}});
      return;
    }
    const auto interface = (*body)["interface"].get<std::string>();
    if (!ValidInterfaceName(interface)) {
      SendJson(response, 400, {{"ok", false}, {"message", "invalid interface name"}});
      return;
    }
    std::vector<SoemSlaveInfo> found;
    const Result result = session.ScanSlaves(interface, found);
    if (!result) {
      SendResult(response, result);
      return;
    }
    auto slaves = nlohmann::json::array();
    for (const auto& slave : found) {
      slaves.push_back({{"slave_id", slave.slave_id},
                        {"name", slave.name},
                        {"vendor_id", slave.vendor_id},
                        {"product_code", slave.product_code},
                        {"is_glove", IsGloveSlave(slave)}});
    }
    SendJson(response, 200, {{"ok", true}, {"interface", interface}, {"slaves", slaves}});
  });
}

}  // namespace ec_glove::web
