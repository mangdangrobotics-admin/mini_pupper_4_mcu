#pragma once

/* Stall probe (diagnostics, CONFIG_APP_STALL_PROBE, off by default): logs
 * every freeze of core 0 longer than 4 ms and which task was running on it
 * meanwhile. See stall_probe.cc. */

namespace util {

/** Start the probe. Only built with CONFIG_APP_STALL_PROBE. */
bool stall_probe_start();

}  // namespace util
