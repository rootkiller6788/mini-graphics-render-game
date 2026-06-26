#ifndef CHART_ENGINE_H
#define CHART_ENGINE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CE_MAX_SERIES   16
#define CE_MAX_VALUES   1024
#define CE_MAX_NAME     64
#define CE_MAX_TITLE    128
#define CE_MAX_COLORS   32

typedef enum {
    CE_CHART_BAR,
    CE_CHART_LINE,
    CE_CHART_PIE,
    CE_CHART_SCATTER
} ce_chart_type;

typedef enum {
    CE_BAR_GROUPED,
    CE_BAR_STACKED,
    CE_BAR_HORIZONTAL
} ce_bar_mode;

typedef enum {
    CE_PIE_DEFAULT,
    CE_PIE_DONUT,
    CE_PIE_LABELS
} ce_pie_mode;

typedef struct {
    double x, y;
} ce_point;

typedef struct {
    double value;
    double size;
} ce_bubble;

typedef struct {
    char   name[CE_MAX_NAME];
    double values[CE_MAX_VALUES];
    double sizes[CE_MAX_VALUES];
    int    count;
    bool   has_sizes;
} ce_data_series;

typedef struct {
    double left, right, top, bottom;
} ce_margins;

typedef struct {
    bool     show;
    double   min, max;
    char     label[CE_MAX_TITLE];
    int      ticks;
} ce_axis;

typedef struct {
    bool     show;
    int      x, y;
    int      width, height;
    char     title[CE_MAX_TITLE];
    int      font_size;
} ce_title_block;

typedef struct {
    bool     show;
    int      x, y;
    int      columns;
} ce_legend;

typedef struct {
    uint32_t palette[CE_MAX_COLORS];
    int      count;
} ce_color_palette;

typedef struct {
    ce_chart_type    type;
    ce_bar_mode      bar_mode;
    ce_pie_mode      pie_mode;
    bool             area_fill;
    bool             show_grid;
    int              width, height;
    ce_margins       margins;
    ce_axis          axis_x;
    ce_axis          axis_y;
    ce_title_block   title_block;
    ce_legend        legend;
    ce_data_series   series[CE_MAX_SERIES];
    int              series_count;
    ce_color_palette palette;
    uint32_t         bg_color;
    uint32_t         grid_color;
    uint32_t         text_color;
    double           bar_width_ratio;
    double           bubble_min_r;
    double           bubble_max_r;
    double           font_scale;
} ce_chart;

void ce_init_chart(ce_chart* c, ce_chart_type type, int w, int h);
void ce_add_series(ce_chart* c, const char* name, const double* vals, int count);
void ce_add_series_sized(ce_chart* c, const char* name, const double* vals, const double* sizes, int count);
void ce_set_palette(ce_chart* c, const uint32_t* colors, int count);
void ce_set_axis_x_label(ce_chart* c, const char* label);
void ce_set_axis_y_label(ce_chart* c, const char* label);
void ce_set_title(ce_chart* c, const char* title);
void ce_compute_layout(ce_chart* c);
void ce_set_margins(ce_chart* c, double l, double r, double t, double b);
double ce_plot_x(const ce_chart* c, double data_x);
double ce_plot_y(const ce_chart* c, double data_y);
void ce_axis_range_x(ce_chart* c, double min, double max);
void ce_axis_range_y(ce_chart* c, double min, double max);
void ce_auto_range(ce_chart* c);
int  ce_axis_ticks(ce_chart* c, double* out, int max, bool is_y);

#ifdef __cplusplus
}
#endif
#endif
