#pragma once

#include <cstddef>
#include <cstdint>

namespace network {

/**
 * @brief Copy the embedded PWA assets from firmware binary to LittleFS.
 *
 * This is called once on first boot to populate /fs/www/ with the
 * compiled Svelte frontend and its gzipped variants. Subsequent boots
 * skip the copy if the files already exist.
 *
 * @return true on success (or if already deployed).
 */
bool deploy_www_assets();

/**
 * @brief The firmware's own copy of one phone-app file.
 *
 * The HTTP server falls back to it when /fs/www has no copy (storage full or
 * damaged, so deploy_www_assets() failed): the app still loads, and the robot
 * can still be set up and used.
 *
 * @param name  path within www, e.g. "/index.css.gz"
 * @param len   receives the size in bytes
 * @return the bytes (in flash), or nullptr if the firmware has no such file.
 */
const uint8_t *find_embedded_asset(const char *name, std::size_t *len);

}  // namespace network
