#pragma once

#include <cstddef>
#include <string>

namespace network {

/**
 * @brief Make an HTTP request to the marketplace Gateway and return the
 *        response body as a string.
 *
 * Opens a TCP connection to the Gateway host (from Kconfig) on the STA
 * interface, sends an HTTP request with the given method, path, and
 * optional body, then reads and returns the full response body.
 *
 * @param method  HTTP method: "GET", "POST", "PATCH", "DELETE"
 * @param path    URL path on the Gateway, e.g. "/v1/skills" or
 *                "/v1/robots/MPX-DOG-01/skills"
 * @param body    Request body (empty for GET/DELETE)
 * @param ok      [out] set to true if the server returned 2xx
 * @param content_type [out, optional] the response's Content-Type ("" when it has none)
 * @return        Response body (binary-safe: a .mpxp artifact keeps its zero bytes; a chunked reply is
 *                decoded), or empty on failure
 */
/** Where a streamed reply goes (gateway_request with a sink): on_head once the status and headers are in (a 2xx
 * only; false refuses the body), then on_data for each piece of the body as it arrives (false stops the
 * download). Nothing of the body is held: an RL artifact of up to 2 MB passes through in network-sized pieces. */
struct GatewaySink {
    void *ctx;
    bool (*on_head)(void *ctx, int status, const char *content_type, long content_length);
    bool (*on_data)(void *ctx, const char *data, size_t len);
};

/* With a sink, the body streams to it and the return value is empty, or a refusal's body (up to 4 KB) when the
 * gateway did not answer 2xx (ok false). Without one, a reply over 256 KB is refused (ok false, empty). */
std::string gateway_request(const char *method,
                            const char *path,
                            const std::string &body,
                            bool &ok,
                            std::string *content_type = nullptr,
                            GatewaySink *sink = nullptr);

}  // namespace network
