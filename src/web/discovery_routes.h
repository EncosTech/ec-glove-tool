#pragma once

#include <httplib.h>

#include "web/encoder_session.h"

namespace ec_glove::web {

// Interface enumeration is read-only. Slave scans require an explicit POST
// and are serialized against the session's bus lifecycle.
void RegisterDiscoveryRoutes(httplib::Server& server, EncoderSession& session);

}  // namespace ec_glove::web
