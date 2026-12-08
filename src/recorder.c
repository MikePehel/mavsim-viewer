#include "recorder.h"
#include "asset_path.h"
#include "raylib.h"
#include "rlgl.h"
#include <stdio.h>

#if defined(__APPLE__)
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl3.h>
#include <dlfcn.h>

#define RECORDER_LIB "plugins/libhawkeye_recorder.dylib"

// the plugin's interface: start returns 0 and the output path, frame takes RGBA rows bottom first, as
// OpenGL returns them, and seconds since start
typedef int  (*rec_start_fn)(int w, int h, int offline, char *path_out, int path_cap);
typedef void (*rec_frame_fn)(const unsigned char *rgba, int w, int h, double t);
typedef void (*rec_stop_fn)(void);

static rec_start_fn s_start;
static rec_frame_fn s_frame;
static rec_stop_fn s_stop;
static bool s_tried, s_active, s_offline;
static long s_frames;
static int s_w, s_h;
static double s_t0;
// two pixel buffers, so a frame is copied off the graphics card in the background and collected a frame later
static GLuint s_pbo[2];
static double s_pbo_time[2];
static int s_pbo_next;
static bool s_pbo_full;

bool recorder_available(void) {
    if (!s_tried) {
        s_tried = true;
        char path[ASSET_MAX_PATH];
        asset_path(RECORDER_LIB, path, sizeof(path));
        void *lib = dlopen(path, RTLD_NOW | RTLD_LOCAL);
        if (lib) {
            s_start = (rec_start_fn)dlsym(lib, "hk_rec_start");
            s_frame = (rec_frame_fn)dlsym(lib, "hk_rec_frame");
            s_stop = (rec_stop_fn)dlsym(lib, "hk_rec_stop");
            printf("Recorder plugin: %s\n", path);
        }
    }
    return s_start && s_frame && s_stop;
}

bool recorder_active(void) { return s_active; }
bool recorder_offline(void) { return s_active && s_offline; }

// hands over the frame whose copy was started last
static void recorder_collect(int ready) {
    glBindBuffer(GL_PIXEL_PACK_BUFFER, s_pbo[ready]);
    const unsigned char *px = glMapBuffer(GL_PIXEL_PACK_BUFFER, GL_READ_ONLY);
    if (px) {
        s_frame(px, s_w, s_h, s_pbo_time[ready]);
        glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
    }
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
}

void recorder_stop(void) {
    if (!s_active) return;
    s_active = false;
    if (s_pbo_full) recorder_collect(1 - s_pbo_next);   // the last frame is still waiting
    s_stop();
    glDeleteBuffers(2, s_pbo);
}

bool recorder_toggle(bool offline, char *path_out, size_t path_cap) {
    static char last[ASSET_MAX_PATH];
    if (s_active) {
        recorder_stop();
        snprintf(path_out, path_cap, "%s", last);
        return true;
    }
    if (!recorder_available()) return false;
    s_w = GetRenderWidth(); s_h = GetRenderHeight();
    if (s_start(s_w, s_h, offline, last, (int)sizeof(last)) != 0) return false;
    s_offline = offline; s_frames = 0;
    glGenBuffers(2, s_pbo);
    for (int i = 0; i < 2; i++) {
        glBindBuffer(GL_PIXEL_PACK_BUFFER, s_pbo[i]);
        glBufferData(GL_PIXEL_PACK_BUFFER, (GLsizeiptr)s_w * s_h * 4, NULL, GL_STREAM_READ);
    }
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    s_pbo_next = 0; s_pbo_full = false;
    s_t0 = GetTime();
    s_active = true;
    snprintf(path_out, path_cap, "%s", last);
    return true;
}

void recorder_frame(void) {
    if (!s_active) return;
    // a resized window ends the recording, the file has one size
    if (GetRenderWidth() != s_w || GetRenderHeight() != s_h) { recorder_stop(); return; }
    rlDrawRenderBatchActive();
    // start copying this frame, then hand over the one started last frame
    glBindBuffer(GL_PIXEL_PACK_BUFFER, s_pbo[s_pbo_next]);
    glReadPixels(0, 0, s_w, s_h, GL_RGBA, GL_UNSIGNED_BYTE, 0);
    s_pbo_time[s_pbo_next] = s_offline ? (double)s_frames++ / RECORDER_OFFLINE_FPS : GetTime() - s_t0;
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    int ready = 1 - s_pbo_next;
    if (s_pbo_full) recorder_collect(ready);
    s_pbo_next = ready;
    s_pbo_full = true;
}

#else

bool recorder_available(void) { return false; }
bool recorder_active(void) { return false; }
bool recorder_offline(void) { return false; }
bool recorder_toggle(bool offline, char *path_out, size_t path_cap) {
    (void)offline; (void)path_out; (void)path_cap;
    return false;
}
void recorder_frame(void) {}
void recorder_stop(void) {}

#endif
