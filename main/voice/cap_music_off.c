/*
 * cap_music with music off (CONFIG_APP_MUSIC_ENABLE=n): the same API as cap_music.c, nothing built behind it.
 * The player (esp_audio_simple_player), its pipeline and the decoders are then not in the firmware (~300 KB, which
 * runs from PSRAM: ~300 KB more free PSRAM). A request for music answers ESP_ERR_NOT_SUPPORTED, "music is off in
 * this firmware"; the voice assistant is not offered music_play / music_stop (agent/robot_tools.cc).
 */
#include "cap_music.h"

#include <stdio.h>

void cap_music_init(void) {}

esp_err_t cap_music_play(const char *genre_or_url, char *what, size_t what_size)
{
    (void)genre_or_url;
    if (what && what_size) snprintf(what, what_size, "music is off in this firmware");
    return ESP_ERR_NOT_SUPPORTED;
}

void cap_music_stop(void) {}
bool cap_music_active(void) { return false; }
void cap_music_set_level(int percent) { (void)percent; }
int cap_music_level(void) { return 0; }

size_t cap_music_describe(char *out, size_t out_size)
{
    if (!out || !out_size) return 0;
    const int n = snprintf(out, out_size, "music: off in this firmware (CONFIG_APP_MUSIC_ENABLE)");
    return n < 0 ? 0 : ((size_t)n < out_size ? (size_t)n : out_size - 1);
}

bool cap_music_matches_station(const char *genre) { (void)genre; return false; }
int cap_music_station_count(void) { return 0; }
const char *cap_music_station_title(int index) { (void)index; return ""; }
const char *cap_music_station_keywords(int index) { (void)index; return ""; }
const char *cap_music_title(void) { return ""; }
