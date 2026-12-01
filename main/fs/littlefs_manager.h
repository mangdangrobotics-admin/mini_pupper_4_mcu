#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace fs {

/**
 * @brief Initialize and mount the LittleFS partition.
 *
 * If the partition contains valid LittleFS data it is mounted directly;
 * otherwise it is formatted first then mounted.
 *
 * @return true on success, false on failure.
 */
bool init_littlefs();

/**
 * @brief Unmount and release LittleFS resources.
 */
void deinit_littlefs();

/** Space kept free for LittleFS itself (copy-on-write metadata, the directory blocks): a write that would leave
 * less is refused up front. */
constexpr std::size_t RESERVE_BYTES = 32 * 1024;

/** The reason write_file() gives for a full storage (an HTTP handler answers it with 507 Insufficient Storage). */
inline constexpr char WRITE_NO_ROOM[] = "storage full";

/** Whether a write_file() reason is WRITE_NO_ROOM (compare the text: a string's address may differ per file). */
inline bool is_no_room(const char *why) { return why && std::strcmp(why, WRITE_NO_ROOM) == 0; }

/**
 * @brief Write data to a file, creating or replacing it, safely.
 *
 * Written to "<path>.tmp", checked (every byte, the flush, the close), then
 * renamed over the file: a full or failing storage keeps the old file whole.
 * Refused up front when the storage would keep less than RESERVE_BYTES.
 *
 * @param path  Absolute path within the LittleFS mount (e.g. "/skill.wasm").
 * @param data  Pointer to the data buffer.
 * @param len   Number of bytes to write.
 * @param why   Optional: set to the reason on failure (WRITE_NO_ROOM when the storage is full).
 * @param check_room  Check the free space first (walks the file system, ~tens of ms). False for a bulk copy
 *              that checked once for all its files; a write that runs out still fails safely.
 * @return true on success.
 */
bool write_file(const char *path, const void *data, std::size_t len, const char **why = nullptr,
                bool check_room = true);

/** Free bytes on the storage partition (0 when unknown). Walks the file system: not for a real-time task. */
std::size_t free_bytes();

/** Whether @p bytes fit and still leave RESERVE_BYTES free (true when the size cannot be read). */
bool has_room(std::size_t bytes);

/**
 * @brief Read an entire file into memory.
 *
 * @param path  Absolute path within the LittleFS mount.
 * @return Vector of bytes, empty on failure.
 */
std::vector<uint8_t> read_file(const char *path);

/**
 * @brief Delete a file.
 *
 * @param path  Absolute path within the LittleFS mount.
 * @return true on success or if the file did not exist.
 */
bool delete_file(const char *path);

/**
 * @brief Check whether a file exists.
 */
bool file_exists(const char *path);

/**
 * @brief Return the size of a file in bytes, or 0 if it doesn't exist.
 */
std::size_t file_size(const char *path);

/**
 * @brief List all files under a given prefix path.
 *
 * Returns a vector of full paths (e.g. "/skill.wasm").
 */
std::vector<std::string> list_files(const char *dir_path);

/**
 * @brief Return total and used bytes on the LittleFS partition.
 */
bool stats(std::size_t &total_bytes, std::size_t &used_bytes);

}  // namespace fs
