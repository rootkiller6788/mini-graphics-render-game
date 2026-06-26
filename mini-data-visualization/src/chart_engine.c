#include "chart_engine.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdio.h>

static void ce_default_colors(uint32_t* out, int n) {
    static const uint32_t defaults[] = {
        0x4E79A7, 0xF28E2B, 0xE15759, 0x76B7B2, 0x59A14F,
        0xEDC948, 0xB07AA1, 0xFF9DA7, 0x9C755F, 0xBAB0AC,
        0x1F77B4, 0xFF7F0E, 0x2CA02C, 0xD62728, 0x9467BD,
        0x8C564B, 0xE377C2, 0x7F7F7F, 0xBCBD22, 0x17BECF
    };
    int i;
    for (i = 0; i < n && i < 20; i++) out[i] = defaults[i];
    for (; i < n; i++) {
        int h = (i * 137) % 360;
        double s = 0.6 + (i * 0.1);
        double l = 0.45 + ((i % 3) * 0.15);
        double c, x, m;
        double hh = h / 60.0;
        c = (1.0 - fabs(2.0 * l - 1.0)) * s;
        x = c * (1.0 - fabs(fmod(hh, 2.0) - 1.0));
        m = l - c * 0.5;
        double rr = 0, gg = 0, bb = 0;
        if      (hh < 1.0) { rr = c; gg = x; bb = 0; }
        else if (hh < 2.0) { rr = x; gg = c; bb = 0; }
        else if (hh < 3.0) { rr = 0; gg = c; bb = x; }
        else if (hh < 4.0) { rr = 0; gg = x; bb = c; }
        else if (hh < 5.0) { rr = x; gg = 0; bb = c; }
        else                { rr = c; gg = 0; bb = x; }
        int ri = (int)((rr + m) * 255.0);
        int gi = (int)((gg + m) * 255.0);
        int bi = (int)((bb + m) * 255.0);
        out[i] = (uint32_t)((ri << 16) | (gi << 8) | bi);
    }
}

void ce_init_chart(ce_chart* c, ce_chart_type type, int w, int h) {
    memset(c, 0, sizeof(*c));
    c->type = type;
    c->width = w;
    c->height = h;
    c->bar_mode = CE_BAR_GROUPED;
    c->pie_mode = CE_PIE_DEFAULT;
    c->margins.left = 60;
    c->margins.right = 20;
    c->margins.top = 60;
    c->margins.bottom = 50;
    c->axis_x.show = true;
    c->axis_x.ticks = 10;
    c->axis_y.show = true;
    c->axis_y.ticks = 10;
    c->title_block.show = false;
    c->legend.show = true;
    c->legend.x = -1;
    c->legend.y = -1;
    c->legend.columns = 1;
    c->bg_color = 0xFFFFFF;
    c->grid_color = 0xE0E0E0;
    c->text_color = 0x333333;
    c->bar_width_ratio = 0.8;
    c->bubble_min_r = 3.0;
    c->bubble_max_r = 20.0;
    c->font_scale = 1.0;
    c->series_count = 0;
    ce_default_colors(c->palette.palette, CE_MAX_COLORS);
    c->palette.count = CE_MAX_COLORS;
}

void ce_add_series(ce_chart* c, const char* name, const double* vals, int count) {
    if (c->series_count >= CE_MAX_SERIES) return;
    ce_data_series* s = &c->series[c->series_count++];
    strncpy(s->name, name, CE_MAX_NAME - 1);
    s->name[CE_MAX_NAME - 1] = '\0';
    s->count = count < CE_MAX_VALUES ? count : CE_MAX_VALUES;
    memcpy(s->values, vals, s->count * sizeof(double));
    s->has_sizes = false;
    memset(s->sizes, 0, sizeof(s->sizes));
}

void ce_add_series_sized(ce_chart* c, const char* name,
                         const double* vals, const double* sizes, int count) {
    if (c->series_count >= CE_MAX_SERIES) return;
    ce_data_series* s = &c->series[c->series_count++];
    strncpy(s->name, name, CE_MAX_NAME - 1);
    s->name[CE_MAX_NAME - 1] = '\0';
    int n = count < CE_MAX_VALUES ? count : CE_MAX_VALUES;
    s->count = n;
    memcpy(s->values, vals, n * sizeof(double));
    memcpy(s->sizes, sizes, n * sizeof(double));
    s->has_sizes = true;
}

void ce_set_palette(ce_chart* c, const uint32_t* colors, int count) {
    int n = count < CE_MAX_COLORS ? count : CE_MAX_COLORS;
    memcpy(c->palette.palette, colors, n * sizeof(uint32_t));
    c->palette.count = n;
}

void ce_set_axis_x_label(ce_chart* c, const char* label) {
    strncpy(c->axis_x.label, label, CE_MAX_TITLE - 1);
    c->axis_x.label[CE_MAX_TITLE - 1] = '\0';
    c->axis_x.show = true;
}

void ce_set_axis_y_label(ce_chart* c, const char* label) {
    strncpy(c->axis_y.label, label, CE_MAX_TITLE - 1);
    c->axis_y.label[CE_MAX_TITLE - 1] = '\0';
    c->axis_y.show = true;
}

void ce_set_title(ce_chart* c, const char* title) {
    strncpy(c->title_block.title, title, CE_MAX_TITLE - 1);
    c->title_block.title[CE_MAX_TITLE - 1] = '\0';
    c->title_block.show = true;
}

void ce_set_margins(ce_chart* c, double l, double r, double t, double b) {
    c->margins.left = l;
    c->margins.right = r;
    c->margins.top = t;
    c->margins.bottom = b;
}

void ce_compute_layout(ce_chart* c) {
    ce_auto_range(c);
    if (c->legend.x < 0) { c->legend.x = c->margins.left + 10; }
    if (c->legend.y < 0) { c->legend.y = 10; }
    c->title_block.x = c->width / 2;
    c->title_block.y = 25;
    c->title_block.font_size = 16;
}

void ce_axis_range_x(ce_chart* c, double min, double max) {
    c->axis_x.min = min;
    c->axis_x.max = max;
}

void ce_axis_range_y(ce_chart* c, double min, double max) {
    c->axis_y.min = min;
    c->axis_y.max = max;
}

void ce_auto_range(ce_chart* c) {
    if (c->series_count == 0) return;
    double xmin = 0, xmax = 0, ymin = 0, ymax = 0;
    int first = 1, i, j;
    for (i = 0; i < c->series_count; i++) {
        ce_data_series* s = &c->series[i];
        for (j = 0; j < s->count; j++) {
            double v = s->values[j];
            if (first) { xmin = j; xmax = j; ymin = v; ymax = v; first = 0; }
            else {
                if (j < xmin) xmin = j;
                if (j > xmax) xmax = j;
                if (v < ymin) ymin = v;
                if (v > ymax) ymax = v;
            }
        }
    }
    if (ymax > ymin) {
        double pad = (ymax - ymin) * 0.05;
        c->axis_y.min = ymin - pad;
        c->axis_y.max = ymax + pad;
    }
    c->axis_x.min = xmin;
    c->axis_x.max = xmax;
}

double ce_plot_x(const ce_chart* c, double data_x) {
    double ml = c->margins.left;
    double mr = c->margins.right;
    double pw = c->width - ml - mr;
    if (pw <= 0) return ml;
    double range = c->axis_x.max - c->axis_x.min;
    if (range <= 0) return ml;
    return ml + (data_x - c->axis_x.min) / range * pw;
}

double ce_plot_y(const ce_chart* c, double data_y) {
    double mt = c->margins.top;
    double mb = c->margins.bottom;
    double ph = c->height - mt - mb;
    if (ph <= 0) return mt;
    double range = c->axis_y.max - c->axis_y.min;
    if (range <= 0) return mt;
    return mt + ph - (data_y - c->axis_y.min) / range * ph;
}

static double ce_nice_ceil(double v) {
    double p = pow(10.0, floor(log10(v)));
    double r = ceil(v / p) * p;
    return r;
}

static double ce_nice_step(double range, int max_ticks) {
    double rough = range / max_ticks;
    double p = pow(10.0, floor(log10(rough)));
    double r = rough / p;
    if (r <= 1.5) return p;
    if (r <= 3.0) return 2.0 * p;
    if (r <= 7.0) return 5.0 * p;
    return 10.0 * p;
}

int ce_axis_ticks(ce_chart* c, double* out, int max, bool is_y) {
    double min = is_y ? c->axis_y.min : c->axis_x.min;
    double maxv = is_y ? c->axis_y.max : c->axis_x.max;
    double step = ce_nice_step(maxv - min, max);
    double start = floor(min / step) * step;
    int count = 0;
    double v;
    for (v = start; v <= maxv + step * 0.5 && count < max; v += step) {
        if (v >= min - step * 0.5) {
            out[count++] = v;
        }
    }
    return count;
}
