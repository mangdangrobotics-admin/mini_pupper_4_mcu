#include "fs/littlefs_manager.h"

#include <cstdio>
#include <cstring>
#include <dirent.h>
#include <errno.h>
#include <unistd.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_littlefs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "littlefs";

static constexpr const char *PARTITION_LABEL = "storage";
static constexpr const char *MOUNT_POINT     = "/fs";

namespace fs {

bool init_littlefs()
{
	ESP_LOGI(TAG, "Mounting LittleFS on partition '%s' at '%s'", PARTITION_LABEL, MOUNT_POINT);

	esp_vfs_littlefs_conf_t conf = {};
	conf.base_path = MOUNT_POINT;
	conf.partition_label = PARTITION_LABEL;
	conf.format_if_mount_failed = true;
	conf.dont_mount = false;

	const esp_err_t ret = esp_vfs_littlefs_register(&conf);
	if (ret != ESP_OK) {
		ESP_LOGE(TAG, "Failed to mount LittleFS (err=%s)", esp_err_to_name(ret));
		return false;
	}

	// Log partition info
	size_t total = 0, used = 0;
	if (esp_littlefs_info(PARTITION_LABEL, &total, &used) == ESP_OK) {
		ESP_LOGI(TAG, "LittleFS mounted: total=%zukB, used=%zukB",
				 total / 1024, used / 1024);
	}

	return true;
}

void deinit_littlefs()
{
	const esp_err_t ret = esp_vfs_littlefs_unregister(PARTITION_LABEL);
	if (ret != ESP_OK) {
		ESP_LOGW(TAG, "Failed to unregister LittleFS (err=%s)", esp_err_to_name(ret));
	}
}

std::size_t free_bytes()
{
	std::size_t total = 0, used = 0;
	if (esp_littlefs_info(PARTITION_LABEL, &total, &used) != ESP_OK || used > total) return 0;
	return total - used;
}

bool has_room(std::size_t bytes)
{
	std::size_t total = 0, used = 0;
	if (esp_littlefs_info(PARTITION_LABEL, &total, &used) != ESP_OK) return true;   // unknown: let the write decide
	return used <= total && total - used >= bytes + RESERVE_BYTES;
}

/* Written to <path>.tmp, checked (every byte, the flush, the close), then renamed over <path>: a full or failing
 * storage leaves the old file as it was, never a cut one. The new file needs room next to the old one until the
 * rename. */
bool write_file(const char *path, const void *data, std::size_t len, const char **why, bool check_room)
{
	const char *dummy = nullptr;
	const char *&reason = why ? *why : dummy;
	reason = nullptr;
	char full_path[320];
	char tmp_path[328];
	std::snprintf(full_path, sizeof(full_path), "%s%s", MOUNT_POINT, path);
	std::snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", full_path);

	if (check_room && !has_room(len)) {
		ESP_LOGW(TAG, "Not writing '%s' (%zu bytes): storage full (%zu kB free)", full_path, len,
				 free_bytes() / 1024);
		reason = WRITE_NO_ROOM;
		return false;
	}

	FILE *f = fopen(tmp_path, "wb");
	if (!f) {
		ESP_LOGE(TAG, "Failed to open '%s' for writing (%s)", tmp_path, std::strerror(errno));
		reason = errno == ENOSPC ? WRITE_NO_ROOM : "cannot create the file";
		return false;
	}

	const size_t written = len ? fwrite(data, 1, len, f) : 0;
	int write_errno = errno;
	bool ok = written == len && fflush(f) == 0 && !ferror(f);
	if (!ok && write_errno == 0) write_errno = errno;
	if (fclose(f) != 0) {
		if (ok) write_errno = errno;
		ok = false;
	}
	if (!ok) {
		size_t total = 0, used = 0;
		(void)esp_littlefs_info(PARTITION_LABEL, &total, &used);
		ESP_LOGE(TAG, "Short write to '%s': %zu/%zu bytes (%s; storage %zu of %zu kB used); the old file is kept",
				 full_path, written, len, std::strerror(write_errno), used / 1024, total / 1024);
		unlink(tmp_path);
		reason = (write_errno == ENOSPC || total - used < RESERVE_BYTES) ? WRITE_NO_ROOM : "the write failed";
		return false;
	}
	if (rename(tmp_path, full_path) != 0) {
		ESP_LOGE(TAG, "Failed to replace '%s' (%s); the old file is kept", full_path, std::strerror(errno));
		unlink(tmp_path);
		reason = "cannot replace the file";
		return false;
	}

	ESP_LOGI(TAG, "Written %zu bytes to '%s'", len, full_path);
	return true;
}

std::vector<uint8_t> read_file(const char *path)
{
	char full_path[320];
	std::snprintf(full_path, sizeof(full_path), "%s%s", MOUNT_POINT, path);

	FILE *f = fopen(full_path, "rb");
	if (!f) {
		ESP_LOGW(TAG, "File '%s' not found", full_path);
		return {};
	}

	// Get file size
	fseek(f, 0, SEEK_END);
	const long file_len = ftell(f);
	fseek(f, 0, SEEK_SET);

	if (file_len <= 0) {
		fclose(f);
		return {};
	}

	std::vector<uint8_t> buf(static_cast<std::size_t>(file_len));
	const size_t read = fread(buf.data(), 1, buf.size(), f);
	fclose(f);

	if (read != static_cast<size_t>(file_len)) {
		ESP_LOGE(TAG, "Short read from '%s': %zu/%ld bytes", full_path, read, file_len);
		return {};
	}

	return buf;
}

bool delete_file(const char *path)
{
	char full_path[320];
	std::snprintf(full_path, sizeof(full_path), "%s%s", MOUNT_POINT, path);

	if (unlink(full_path) != 0) {
		if (errno == ENOENT) {
			return true;  // Already gone
		}
		ESP_LOGE(TAG, "Failed to delete '%s': errno=%d", full_path, errno);
		return false;
	}

	ESP_LOGI(TAG, "Deleted '%s'", full_path);
	return true;
}

bool file_exists(const char *path)
{
	char full_path[320];
	std::snprintf(full_path, sizeof(full_path), "%s%s", MOUNT_POINT, path);

	FILE *f = fopen(full_path, "rb");
	if (f) {
		fclose(f);
		return true;
	}
	return false;
}

std::size_t file_size(const char *path)
{
	char full_path[320];
	std::snprintf(full_path, sizeof(full_path), "%s%s", MOUNT_POINT, path);

	FILE *f = fopen(full_path, "rb");
	if (!f) {
		return 0;
	}
	fseek(f, 0, SEEK_END);
	const long len = ftell(f);
	fclose(f);
	return (len > 0) ? static_cast<std::size_t>(len) : 0;
}

std::vector<std::string> list_files(const char *dir_path)
{
	std::vector<std::string> result;
	char full_path[320];
	std::snprintf(full_path, sizeof(full_path), "%s%s", MOUNT_POINT, dir_path);

	DIR *dir = opendir(full_path);
	if (!dir) {
		ESP_LOGW(TAG, "Failed to open directory '%s'", full_path);
		return result;
	}

	struct dirent *entry;
	while ((entry = readdir(dir)) != nullptr) {
		if (entry->d_type == DT_REG) {
			char buf[320];
			std::snprintf(buf, sizeof(buf), "/%s", entry->d_name);
			result.emplace_back(buf);
		}
	}
	closedir(dir);

	return result;
}

bool stats(std::size_t &total_bytes, std::size_t &used_bytes)
{
	return (esp_littlefs_info(PARTITION_LABEL, &total_bytes, &used_bytes) == ESP_OK);
}

}  // namespace fs
