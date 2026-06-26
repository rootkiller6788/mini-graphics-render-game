#ifndef DATA_JOIN_H
#define DATA_JOIN_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DJ_MAX_ELEMENTS 4096
#define DJ_MAX_KEYS     64

typedef enum {
    DJ_ENTER,
    DJ_UPDATE,
    DJ_EXIT
} dj_join_state;

typedef struct {
    void*    data;
    uint32_t key;
    int      index;
    int      old_index;
    dj_join_state state;
} dj_element;

typedef uint32_t (*dj_key_fn)(const void* data, int index);

typedef struct {
    dj_element elements[DJ_MAX_ELEMENTS];
    int        count;
    int        enter_count;
    int        update_count;
    int        exit_count;
    dj_key_fn  key_func;
    void*      data_array;
    int        data_count;
    int        data_stride;
} dj_selection;

dj_selection dj_join(void* data_array, int count, int stride, dj_key_fn key_fn);
void         dj_free_selection(dj_selection* sel);
int          dj_enter_count(const dj_selection* sel);
int          dj_update_count(const dj_selection* sel);
int          dj_exit_count(const dj_selection* sel);

typedef enum {
    DJ_SCALE_LINEAR,
    DJ_SCALE_LOG,
    DJ_SCALE_BAND,
    DJ_SCALE_ORDINAL,
    DJ_SCALE_TIME
} dj_scale_type;

typedef struct {
    const char* labels[DJ_MAX_KEYS];
    int         count;
} dj_ordinal_domain;

typedef struct {
    double values[DJ_MAX_ELEMENTS];
    int    count;
} dj_numeric_domain;

typedef struct {
    dj_scale_type      type;
    dj_numeric_domain  domain;
    dj_ordinal_domain  ordinal;
    double             range_start;
    double             range_end;
    double             padding;
    double             band_width;
    bool               clamp;
    bool               nice;
    double             log_base;
} dj_scale;

dj_scale dj_scale_linear(double dom_min, double dom_max, double rng_min, double rng_max);
dj_scale dj_scale_log(double dom_min, double dom_max, double rng_min, double rng_max);
dj_scale dj_scale_band(const char** labels, int count, double rng_min, double rng_max, double padding);
dj_scale dj_scale_ordinal(const char** labels, int count, double rng_min, double rng_max);
double   dj_scale_map(const dj_scale* s, double value);
double   dj_scale_map_ordinal(const dj_scale* s, const char* value);
double   dj_scale_invert(const dj_scale* s, double range_val);
double   dj_scale_bandwidth(const dj_scale* s);
double   dj_scale_band_start(const dj_scale* s, int index);
void     dj_scale_nice(dj_scale* s, int tick_count);
int      dj_scale_ticks(const dj_scale* s, double* out, int max_ticks);
int      dj_scale_tick_values(double min, double max, int max_ticks, double* out);
void     dj_gridlines(const dj_scale* sx, const dj_scale* sy, double* xs, int* nx, double* ys, int* ny, int max_ticks);

#ifdef __cplusplus
}
#endif
#endif
