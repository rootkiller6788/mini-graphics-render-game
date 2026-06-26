#include "data_join.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>

static int dj_cmp_key(const void* a, const void* b) {
    const dj_element* ea = (const dj_element*)a;
    const dj_element* eb = (const dj_element*)b;
    if (ea->key < eb->key) return -1;
    if (ea->key > eb->key) return 1;
    return 0;
}

dj_selection dj_join(void* data_array, int count, int stride, dj_key_fn key_fn) {
    dj_selection sel;
    memset(&sel, 0, sizeof(sel));
    sel.key_func = key_fn;
    sel.data_array = data_array;
    sel.data_count = count;
    sel.data_stride = stride;
    int i;
    for (i = 0; i < count && i < DJ_MAX_ELEMENTS; i++) {
        void* ptr = (char*)data_array + i * stride;
        sel.elements[i].data = ptr;
        sel.elements[i].key = key_fn(ptr, i);
        sel.elements[i].index = i;
        sel.elements[i].old_index = -1;
        sel.elements[i].state = DJ_ENTER;
        sel.count++;
        sel.enter_count++;
    }
    return sel;
}

void dj_free_selection(dj_selection* sel) {
    memset(sel, 0, sizeof(*sel));
}

int dj_enter_count(const dj_selection* sel) { return sel->enter_count; }
int dj_update_count(const dj_selection* sel) { return sel->update_count; }
int dj_exit_count(const dj_selection* sel) { return sel->exit_count; }

dj_scale dj_scale_linear(double dom_min, double dom_max, double rng_min, double rng_max) {
    dj_scale s;
    memset(&s, 0, sizeof(s));
    s.type = DJ_SCALE_LINEAR;
    s.domain.values[0] = dom_min;
    s.domain.values[1] = dom_max;
    s.domain.count = 2;
    s.range_start = rng_min;
    s.range_end = rng_max;
    s.clamp = false;
    s.nice = false;
    return s;
}

dj_scale dj_scale_log(double dom_min, double dom_max, double rng_min, double rng_max) {
    dj_scale s = dj_scale_linear(dom_min, dom_max, rng_min, rng_max);
    s.type = DJ_SCALE_LOG;
    s.log_base = 10.0;
    return s;
}

dj_scale dj_scale_band(const char** labels, int count, double rng_min, double rng_max, double padding) {
    dj_scale s;
    memset(&s, 0, sizeof(s));
    s.type = DJ_SCALE_BAND;
    s.range_start = rng_min;
    s.range_end = rng_max;
    s.padding = padding;
    int i;
    for (i = 0; i < count && i < DJ_MAX_KEYS; i++) {
        s.ordinal.labels[i] = labels[i];
    }
    s.ordinal.count = count;
    if (count > 0) {
        double total = rng_max - rng_min;
        s.band_width = total / (count + padding);
    }
    return s;
}

dj_scale dj_scale_ordinal(const char** labels, int count, double rng_min, double rng_max) {
    return dj_scale_band(labels, count, rng_min, rng_max, 0.5);
}

double dj_scale_map(const dj_scale* s, double value) {
    if (s->domain.values[1] == s->domain.values[0]) return s->range_start;
    double t = (value - s->domain.values[0]) / (s->domain.values[1] - s->domain.values[0]);
    if (s->type == DJ_SCALE_LOG && s->domain.values[0] > 0) {
        double log_min = log10(s->domain.values[0]);
        double log_max = log10(s->domain.values[1]);
        t = (log10(value) - log_min) / (log_max - log_min);
    }
    if (s->clamp) {
        if (t < 0.0) t = 0.0;
        if (t > 1.0) t = 1.0;
    }
    return s->range_start + t * (s->range_end - s->range_start);
}

double dj_scale_map_ordinal(const dj_scale* s, const char* value) {
    int i;
    for (i = 0; i < s->ordinal.count; i++) {
        if (strcmp(s->ordinal.labels[i], value) == 0) {
            return dj_scale_band_start(s, i);
        }
    }
    return s->range_start;
}

double dj_scale_invert(const dj_scale* s, double range_val) {
    double t = (range_val - s->range_start) / (s->range_end - s->range_start);
    return s->domain.values[0] + t * (s->domain.values[1] - s->domain.values[0]);
}

double dj_scale_bandwidth(const dj_scale* s) {
    return s->band_width * (1.0 - s->padding);
}

double dj_scale_band_start(const dj_scale* s, int index) {
    if (s->ordinal.count <= 0) return s->range_start;
    double step = (s->range_end - s->range_start) / s->ordinal.count;
    return s->range_start + index * step + s->padding * step * 0.5;
}

void dj_scale_nice(dj_scale* s, int tick_count) {
    if (s->type == DJ_SCALE_BAND || s->type == DJ_SCALE_ORDINAL) return;
    double range = s->domain.values[1] - s->domain.values[0];
    double p = pow(10.0, floor(log10(range)));
    double rough = range / p;
    double nice;
    if (rough <= 1.5) nice = 1.0;
    else if (rough <= 3.0) nice = 2.0;
    else if (rough <= 7.0) nice = 5.0;
    else nice = 10.0;
    nice *= p;
    s->domain.values[0] = floor(s->domain.values[0] / nice) * nice;
    s->domain.values[1] = ceil(s->domain.values[1] / nice) * nice;
}

int dj_scale_ticks(const dj_scale* s, double* out, int max_ticks) {
    return dj_scale_tick_values(s->domain.values[0], s->domain.values[1], max_ticks, out);
}

int dj_scale_tick_values(double min, double max, int max_ticks, double* out) {
    if (max_ticks <= 0) return 0;
    double range = max - min;
    if (range <= 0) { out[0] = min; return 1; }
    double step = range / max_ticks;
    double p = pow(10.0, floor(log10(step)));
    double rough = step / p;
    if (rough <= 1.5) step = p;
    else if (rough <= 3.0) step = 2.0 * p;
    else if (rough <= 7.0) step = 5.0 * p;
    else step = 10.0 * p;
    double start = floor(min / step) * step;
    int count = 0;
    double v;
    for (v = start; v <= max + step * 0.5 && count < max_ticks; v += step) {
        if (v >= min - step * 0.5) out[count++] = v;
    }
    return count;
}

void dj_gridlines(const dj_scale* sx, const dj_scale* sy,
                  double* xs, int* nx, double* ys, int* ny, int max_ticks) {
    *nx = dj_scale_ticks(sx, xs, max_ticks);
    *ny = dj_scale_ticks(sy, ys, max_ticks);
}
