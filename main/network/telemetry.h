#pragma once

/* Read-only robot telemetry over Wi-Fi.
 *
 *   ws://<robot>/v1/telemetry/stream   pushes one JSON object per frame,
 *                                       10 Hz by default
 *   GET /v1/robot/telemetry             the same JSON, once
 *
 * A client may send {"rate_hz":N} on the WebSocket (1..50, 0 pauses).
 * Nothing here moves the robot. Frame:
 *
 *   {"t_ms":123456,
 *    "imu":{"seq":812,"age_ms":4,"ax":0.01,"ay":-0.02,"az":0.99,
 *           "gx":0.1,"gy":-0.3,"gz":0.0},           (null before the first sample)
 *    "joints_deg":[12 numbers or null],              measured, servo 1..12, in the
 *                                                    frame set_servo_angle() takes
 *    "attitude":{"holding":false,"roll":0.0,"pitch":0.0,"yaw":0.0},
 *    "power":"holding","resting":false,"pi_in_control":false,
 *    "battery":{"valid":true,"volts":7.9,"percent":72}}   (volts/percent null if unknown)
 */

#include <cstddef>

#include "esp_err.h"
#include "esp_http_server.h"

namespace network::telemetry {

/** Handler for the /v1/telemetry/stream WebSocket (register with is_websocket). */
esp_err_t ws_handler(httpd_req_t *req);

/** GET /v1/robot/telemetry: one snapshot. */
esp_err_t snapshot_handler(httpd_req_t *req);

/** A session closed (call from the server's close_fn). */
void release_fd(int fd);

/** Write one snapshot into buf. @return its length, or -1 if it did not fit. */
int snapshot_json(char *buf, std::size_t len);

}  // namespace network::telemetry
