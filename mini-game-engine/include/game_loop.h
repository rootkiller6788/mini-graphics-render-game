#ifndef MINI_GAME_LOOP_H
#define MINI_GAME_LOOP_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define FRAME_BUDGET_60FPS 16.666f   /* ms */
#define FRAME_BUDGET_30FPS 33.333f   /* ms */
#define MAX_DRAW_CALLS      4096

typedef struct FrameStats {
    double    frame_start_time;
    double    frame_end_time;
    double    delta_time;            /* seconds                      */
    double    smooth_delta;          /* exponentially smoothed dt    */
    uint64_t  frame_count;
    float     fps;
    float     avg_fps;
    float     min_fps;
    float     max_fps;

    int       draw_calls;
    int       physics_steps;
    int       entity_count;
    double    update_ms;
    double    render_ms;
    double    physics_ms;
    double    frame_budget_ms;

    double    accumulator;
    int       fixed_updates_per_frame;
    float     interpolation_alpha;
} FrameStats;

typedef void (*InitFn)(void *world);
typedef void (*UpdateFn)(float dt, void *world);
typedef void (*FixedUpdateFn)(float fixed_dt, void *world);
typedef void (*RenderFn)(float alpha, void *world);
typedef void (*CleanupFn)(void *world);

typedef struct GameLoop {
    void           *world;
    InitFn          init;
    UpdateFn        update;
    FixedUpdateFn   fixed_update;
    RenderFn        render;
    CleanupFn       cleanup;

    float           fixed_timestep;     /* e.g. 1/60 for physics   */
    int             max_fixed_steps;    /* cap physics catch-up    */
    float           time_scale;

    FrameStats      stats;
    bool            running;
    bool            vsync_enabled;
    bool            show_stats;

    double          game_time;
} GameLoop;

GameLoop* game_loop_create(void *world);
void      game_loop_destroy(GameLoop *gl);

void      game_loop_set_callbacks(GameLoop *gl,
                                  InitFn init, UpdateFn update,
                                  FixedUpdateFn fixed, RenderFn render,
                                  CleanupFn cleanup);

void      game_loop_run(GameLoop *gl);
void      game_loop_stop(GameLoop *gl);
void      game_loop_pause(GameLoop *gl, bool paused);

void      game_loop_tick(GameLoop *gl);
void      game_loop_fixed_tick(GameLoop *gl);

void      frame_stats_reset(FrameStats *s);
void      frame_stats_record(FrameStats *s, double dt);
void      frame_stats_print(const FrameStats *s);

double    game_loop_get_time(void);
void      game_loop_sleep_ms(int ms);

#endif
