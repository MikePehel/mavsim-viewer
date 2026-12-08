#ifndef RECORDER_H
#define RECORDER_H

#include <stdbool.h>
#include <stddef.h>

#define RECORDER_OFFLINE_FPS 60   // frames per second of an offline render

// Video recording through the recorder plugin, a separate library loaded when it is present.
// Hawkeye itself carries no video code.

// true once the plugin is found and loaded
bool recorder_available(void);

bool recorder_active(void);

// starts or stops a recording of the window. Writes the file's path to path_out. Returns false on failure.
// Offline stamps the frames a sixtieth of a second apart and never drops one, for rendering a replay
// faster or slower than real time
bool recorder_toggle(bool offline, char *path_out, size_t path_cap);

bool recorder_offline(void);

// hands the finished frame to the plugin, call after all drawing that belongs in the video
void recorder_frame(void);

// finishes the file, safe to call when idle
void recorder_stop(void);

#endif
