#include "game_loop.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#ifdef _WIN32
#include <windows.h>
static double get_time_seconds(void) {
    LARGE_INTEGER freq, counter;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&counter);
    return (double)counter.QuadPart / (double)freq.QuadPart;
}
void game_loop_sleep_ms(int ms) { Sleep((DWORD)ms); }
#else
#include <time.h>
static double get_time_seconds(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}
void game_loop_sleep_ms(int ms) {
    struct timespec ts = {ms/1000, (ms%1000)*1000000};
    nanosleep(&ts, NULL);
}
#endif

GameLoop* game_loop_create(void *world) {
    GameLoop *gl = (GameLoop*)calloc(1, sizeof(GameLoop));
    if (!gl) return NULL;
    gl->world           = world;
    gl->fixed_timestep  = 1.0f / 60.0f;
    gl->max_fixed_steps = 8;
    gl->time_scale      = 1.0f;
    gl->running         = true;
    gl->vsync_enabled   = true;
    gl->show_stats      = false;
    gl->game_time       = 0.0;
    gl->stats.frame_budget_ms = FRAME_BUDGET_60FPS;
    return gl;
}

void game_loop_destroy(GameLoop *gl) {
    free(gl);
}

void game_loop_set_callbacks(GameLoop *gl,
                             InitFn init, UpdateFn update,
                             FixedUpdateFn fixed, RenderFn render,
                             CleanupFn cleanup) {
    gl->init         = init;
    gl->update       = update;
    gl->fixed_update = fixed;
    gl->render       = render;
    gl->cleanup      = cleanup;
}

void game_loop_stop(GameLoop *gl) {
    gl->running = false;
}

void game_loop_pause(GameLoop *gl, bool paused) {
    (void)gl; (void)paused;
    /* pausing logic can be extended */
}

void frame_stats_reset(FrameStats *s) {
    s->frame_count     = 0;
    s->fps             = 0;
    s->avg_fps         = 0;
    s->min_fps         = 999.0f;
    s->max_fps         = 0;
    s->draw_calls      = 0;
    s->physics_steps   = 0;
    s->entity_count    = 0;
    s->update_ms       = 0;
    s->render_ms       = 0;
    s->physics_ms      = 0;
    s->accumulator     = 0;
    s->interpolation_alpha = 0;
}

void frame_stats_record(FrameStats *s, double dt) {
    s->frame_end_time = get_time_seconds();
    s->delta_time = s->frame_end_time - s->frame_start_time;
    if (s->delta_time < 0) s->delta_time = 0.016;

    double alpha = 0.1;
    s->smooth_delta = s->smooth_delta > 0
        ? s->smooth_delta * (1.0 - alpha) + s->delta_time * alpha
        : s->delta_time;

    s->frame_count++;
    if (s->smooth_delta > 0) {
        s->fps = (float)(1.0 / s->smooth_delta);
    }
    s->avg_fps = s->avg_fps * 0.95f + s->fps * 0.05f;
    if (s->fps < s->min_fps) s->min_fps = s->fps;
    if (s->fps > s->max_fps) s->max_fps = s->fps;

    s->frame_start_time = s->frame_end_time;
}

void frame_stats_print(const FrameStats *s) {
    printf("FPS: %.1f (avg: %.1f, min: %.1f, max: %.1f) dt: %.3f ms\n",
           s->fps, s->avg_fps, s->min_fps, s->max_fps,
           s->smooth_delta * 1000.0);
    printf("  draw:%d phys_steps:%d entities:%d update:%.2fms "
           "render:%.2fms phys:%.2fms\n",
           s->draw_calls, s->physics_steps, s->entity_count,
           s->update_ms, s->render_ms, s->physics_ms);
}

/* --- Fixed timestep tick --- */
void game_loop_fixed_tick(GameLoop *gl) {
    if (!gl->fixed_update) return;
    double phys_start = get_time_seconds();
    gl->stats.physics_steps++;

    gl->fixed_update(gl->fixed_timestep * gl->time_scale, gl->world);

    double phys_end = get_time_seconds();
    gl->stats.physics_ms = (phys_end - phys_start) * 1000.0;
}

/* --- Single variable tick --- */
void game_loop_tick(GameLoop *gl) {
    double now = get_time_seconds();
    double dt_raw = now - gl->stats.frame_start_time;
    if (gl->stats.frame_start_time <= 0) dt_raw = gl->fixed_timestep;
    if (dt_raw > 0.25) dt_raw = 0.25; /* cap for debugging/resume */
    double dt = dt_raw * (double)gl->time_scale;

    /* accumulate for fixed steps */
    gl->stats.accumulator += dt;
    int steps = 0;
    while (gl->stats.accumulator >= gl->fixed_timestep && steps < gl->max_fixed_steps) {
        game_loop_fixed_tick(gl);
        gl->stats.accumulator -= gl->fixed_timestep;
        gl->game_time += gl->fixed_timestep;
        steps++;
    }
    gl->stats.fixed_updates_per_frame = steps;
    gl->stats.interpolation_alpha =
        (float)(gl->stats.accumulator / gl->fixed_timestep);

    /* variable update */
    double up_start = get_time_seconds();
    if (gl->update)
        gl->update((float)dt, gl->world);
    double up_end = get_time_seconds();
    gl->stats.update_ms = (up_end - up_start) * 1000.0;

    /* render */
    double ren_start = get_time_seconds();
    if (gl->render)
        gl->render(gl->stats.interpolation_alpha, gl->world);
    double ren_end = get_time_seconds();
    gl->stats.render_ms = (ren_end - ren_start) * 1000.0;

    /* framebudget delay */
    double elapsed = (ren_end - now) * 1000.0;
    if (gl->vsync_enabled && elapsed < gl->stats.frame_budget_ms) {
        game_loop_sleep_ms((int)(gl->stats.frame_budget_ms - elapsed));
    }

    frame_stats_record(&gl->stats, dt);
    if (gl->show_stats && gl->stats.frame_count % 60 == 0)
        frame_stats_print(&gl->stats);
}

/* --- Main loop --- */
void game_loop_run(GameLoop *gl) {
    if (!gl) return;

    if (gl->init) gl->init(gl->world);

    frame_stats_reset(&gl->stats);
    gl->stats.frame_start_time = get_time_seconds();

    gl->running = true;
    while (gl->running) {
        game_loop_tick(gl);
    }

    if (gl->cleanup) gl->cleanup(gl->world);
}

double game_loop_get_time(void) {
    return get_time_seconds();
}
